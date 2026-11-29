"""Chinese operator CLI. Offline by default; no production firmware changes."""
from __future__ import annotations

import argparse
import dataclasses
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import uuid

from .cli_contract import SUITES, CaseResult, Verdict
from .cli_safety import SafetyGate, load_profile

TOOL_VERSION = "1.0.0"


def _timeout(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("超时必须是有限正数")
    return value


def parser():
    root = argparse.ArgumentParser(description="管道机器人 CLI 测试：默认不允许运动，不自动 CLEAR，模拟不代表实物通过")
    root.add_argument("--list-cases", action="store_true", help="显示全量用例、风险与证据要求，不打开串口")
    root.add_argument("--version", action="version", version=TOOL_VERSION)
    subs = root.add_subparsers(dest="operation")
    subs.add_parser("ports", help="列出串口；不打开、不发送")
    simulation = subs.add_parser("sim", help="不连接硬件的完整、确定性模拟")
    simulation.add_argument("--suite", choices=SUITES, default="full")
    simulation.add_argument("--list-cases", action="store_true")
    simulation.add_argument("--output-dir", type=Path)
    for name in ("wizard", "run", "shell"):
        entry = subs.add_parser(name, help={"wizard":"中文逐步向导", "run":"执行所选测试阶段", "shell":"受限交互控制台，禁止任意原始帧"}[name])
        connection = entry.add_mutually_exclusive_group()
        connection.add_argument("--port", help="例如 COM5；打开前需要现场确认")
        connection.add_argument("--tcp", help="仅 socket://127.0.0.1:端口，用于本地虚拟链路")
        entry.add_argument("--baud", type=int, default=115200)
        entry.add_argument("--mode", choices=("bench", "motion"), default="bench")
        entry.add_argument("--profile", type=Path, help="必须填写安全配置；空模板不能运动")
        entry.add_argument("--suite", choices=SUITES, default="protocol" if name == "run" else "full")
        entry.add_argument("--list-cases", action="store_true")
        entry.add_argument("--output-dir", type=Path)
        entry.add_argument("--response-timeout", type=_timeout, default=2.0)
        entry.add_argument("--firmware-id", default="未核实", help="记录操作者核实的固件标识，不伪造设备自报")
    replay = subs.add_parser("replay", help="离线重放 JSONL；绝不连接端口或发送数据")
    replay.add_argument("log", type=Path)
    replay.add_argument("--output-dir", type=Path)
    return root


def list_cases(suite="full"):
    from .cli_scenarios import get_cases
    specs = get_cases(suite)
    for case in specs:
        print(f"{case.case_id} [{case.suite}/{case.stage}] {case.title}\n"
              f"  风险：{case.risk}\n  目的：{case.purpose}\n"
              f"  前置条件：{case.preconditions}\n  证据：{case.evidence}\n"
              f"  命令：{', '.join(f'0x{c:02X}' for c in case.commands)}")
    print(f"共 {len(specs)} 项；完整清单不会绕过现场授权或证据要求。")


def _prepare_output(path):
    base = path if path is not None else Path(__file__).resolve().parents[2] / "build" / "cli-runs"
    base = base.resolve()
    directory = base / (datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8])
    directory.mkdir(parents=True, exist_ok=False)
    # Verify durable file creation before opening a port or authorizing movement.
    import os
    probe = directory / ".write_probe"
    with probe.open("xb") as handle:
        handle.write(b"CLI log preflight\n"); handle.flush(); os.fsync(handle.fileno())
    probe.unlink()
    return directory


def main(argv=None):
    args = parser().parse_args(argv)
    if getattr(args, "list_cases", False):
        list_cases(getattr(args, "suite", "full")); return 0
    if args.operation is None:
        parser().print_help(); return 2
    if args.operation == "ports":
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
        except ImportError:
            print("仅列举真实串口需要 pyserial。请使用 Python 3.11：python -m pip install pyserial。模拟和日志回放无需安装。", file=sys.stderr)
            return 2
        for port in ports:
            print(f"{port.device}\t{port.description}")
        if not ports: print("未发现串口；没有打开任何端口。")
        return 0
    results, client, transport = [], None, None
    directory = None
    manifest = dict(tool_version=TOOL_VERSION, python_version=sys.version.split()[0],
                    started_at=datetime.now(timezone.utc).isoformat(), operation=args.operation,
                    mode=getattr(args,"mode","sim"), suite=getattr(args,"suite","offline"),
                    port=getattr(args,"port",None), tcp=getattr(args,"tcp",None),
                    firmware_id=getattr(args,"firmware_id","无实机证据"), profile_hash=None,
                    hardware_connected=False, physical_hil_passed=False)
    interrupted = False
    try:
        profile = None
        if getattr(args, "profile", None):
            profile, manifest["profile_hash"] = load_profile(args.profile)
            manifest["profile_device_id"] = profile["device_id"]
            manifest["required_evidence"] = profile["required_evidence"]
        gate = SafetyGate(profile, getattr(args, "mode", "bench"))
        directory = _prepare_output(getattr(args, "output_dir", None))
        if args.operation == "sim":
            from .cli_scenarios import get_cases, run_simulation
            specs = get_cases(args.suite)
            manifest["case_specs"] = [dataclasses.asdict(s) for s in specs]
            manifest["required_case_ids"] = [s.case_id for s in specs]
            results = run_simulation(args.suite, output_dir=directory)
        elif args.operation == "replay":
            from .cli_report import replay_log
            manifest["replay_source"] = str(args.log.resolve())
            if not args.log.is_file():
                raise FileNotFoundError(f"日志文件不存在：{args.log}")
            results = replay_log(args.log)
        else:
            if not args.port and not args.tcp:
                raise ValueError("实机会话必须指定 --port；本地模拟链接可指定 --tcp")
            if not 1 <= args.baud <= 4000000:
                raise ValueError("波特率必须为 1..4000000")
            if args.tcp and args.mode == "motion":
                raise ValueError("本地 TCP 属于软件模拟证据；不允许冒充现场运动授权")
            from .cli_ui import confirm, run_wizard, run_shell
            from .cli_client import ProtocolClient, SerialTransport, SocketTransport
            from .cli_scenarios import get_cases, run_hardware
            print("连接后将自动每100ms发送心跳，并发送 AUX_STOP/STOP_ALL 安全停止；这不是被动监听。")
            print("请固定/架空设备、清空活动范围并检查急停。关闭占用该串口的 App，不会代您结束进程。")
            print("必须核实 RTS/DTR 没有危险的复位/使能连接；软件不能保证打开时无控制线瞬变。")
            if profile: print(f"配置设备标识：{profile['device_id']}；负责人：{profile['operator']}；请核实现场一致。")
            if not confirm("确认现场安全、控制线接法与设备标识，即将连接并发送心跳及安全停止"):
                raise ValueError("操作者未确认连接；没有打开端口")
            if args.tcp:
                transport = SocketTransport(args.tcp)
                manifest["mode"] = "local_sim_link"
            else:
                try:
                    transport = SerialTransport(args.port, args.baud)
                except ImportError as exc:
                    raise ValueError("缺少 pyserial；python -m pip install pyserial。模拟/回放无需该依赖") from exc
                manifest["hardware_connected"] = True
            client = ProtocolClient(transport, directory, args.response_timeout, safety=gate)
            client.start()
            client.emergency_stop("会话连接基线安全停止")
            baseline_stop_ok = client.wait_stops(args.response_timeout + 0.2)
            manifest["baseline_stop_protocol_ok"] = baseline_stop_ok
            if not baseline_stop_ok:
                results.append(CaseResult("baseline_stop", "基线安全停止协议结果", "watchdog", Verdict.INCONCLUSIVE,
                                          "sim" if args.tcp else "protocol_hw", "未取得两路成功停止结果；请核实物理急停/未配置状态"))
                if args.mode == "motion":
                    raise ValueError("基线停止未确认，阻止运动阶段")
            if args.operation != "shell":
                specs = get_cases(args.suite)
                manifest["case_specs"] = [dataclasses.asdict(s) for s in specs]
                manifest["required_case_ids"] = [s.case_id for s in specs]
            if args.operation == "wizard":
                results.extend(run_wizard(client, suite=args.suite, mode=args.mode, safety=gate))
            elif args.operation == "shell":
                results.extend(run_shell(client, safety=gate))
            else:
                specs = get_cases(args.suite)
                manifest["case_specs"] = [dataclasses.asdict(s) for s in specs]
                results.extend(run_hardware(client, args.suite, args.mode, safety=gate, confirm=confirm))
            if args.tcp:
                for row in results:
                    if row.stage in ("protocol_hw", "driver_feedback"):
                        row.stage = "sim"
                        row.detail += "；本地 TCP 模拟，非实机证据"
    except KeyboardInterrupt:
        interrupted = True
        print("人工中止：撤销授权、尽力 AUX_STOP/STOP_ALL。若停车未确认，请立即使用物理急停。", file=sys.stderr)
        results.append(CaseResult("operator_interrupt", "人工中止", "protocol", Verdict.INCONCLUSIVE, "sim", "中止不是通过"))
    except Exception as exc:
        print(f"测试未完成：{exc}。未确认停车时请使用物理急停。", file=sys.stderr)
        results.append(CaseResult("session_error", "配置/环境/会话失败", "protocol", Verdict.BLOCKED, "sim", str(exc)))
    finally:
        if client is not None:
            try:
                manifest["client_healthy_before_close"] = client.healthy
                manifest["ordinary_unresolved_before_close"] = client.ordinary_unresolved
                if not client.healthy or client.ordinary_unresolved:
                    results.append(CaseResult("session_terminal", "会话健康/普通请求终结", "protocol", Verdict.INCONCLUSIVE,
                                              "sim" if getattr(args,"tcp",None) else "protocol_hw", "会话失效或仍有未终结请求，不能完整通过"))
                client.emergency_stop("主入口退出前安全停止")
                cleanup_ok = client.wait_stops(getattr(args,"response_timeout",2.0) + 0.2)
                manifest["cleanup_stop_protocol_ok"] = cleanup_ok
                results.append(CaseResult("cleanup_stop", "退出安全停止协议结果", "watchdog",
                                          Verdict.PASS if cleanup_ok else Verdict.INCONCLUSIVE,
                                          "sim" if getattr(args,"tcp",None) else "protocol_hw",
                                          "AUX_STOP/STOP_ALL成功终结，不代表机械停车" if cleanup_ok else "停止结果未确认，请使用物理急停"))
            except Exception as exc:
                print(f"安全停止失败：{exc}；请使用物理急停。", file=sys.stderr)
                results.append(CaseResult("shutdown_error", "安全清理失败", "watchdog", Verdict.BLOCKED,
                                          "sim" if getattr(args,"tcp",None) else "protocol_hw", str(exc)))
            finally:
                # A stop waiter/logging failure must never skip closing the port.
                try:
                    client.close()
                except Exception as exc:
                    print(f"关闭连接失败：{exc}；请使用物理急停。", file=sys.stderr)
                    results.append(CaseResult("close_error", "关闭连接失败", "watchdog", Verdict.BLOCKED,
                                              "sim" if getattr(args,"tcp",None) else "protocol_hw", str(exc)))
                # Closing is bounded; a background audit writer may fail to
                # drain. Successful protocol results cannot hide missing logs.
                logging_complete = getattr(client, "logging_complete", None)
                manifest["logging_complete_at_exit"] = logging_complete
                if logging_complete is False:
                    results.append(CaseResult("audit_incomplete", "退出日志未完整保存", "protocol", Verdict.INCONCLUSIVE,
                                              "sim" if getattr(args,"tcp",None) else "protocol_hw",
                                              "日志排空/同步未完成或失败，证据不完整；不能判定整阶段通过"))
                manifest["ordinary_unresolved_at_exit"] = client.ordinary_unresolved
                manifest["stop_evidence"] = [event for event in client.events
                    if event.get("kind", event.get("event")) in
                    ("stop_sent", "stop_response", "stop_wait_timeout", "stop_timeout", "stop_failed")]
        elif transport is not None:
            try:
                transport.close()
            except Exception as exc:
                results.append(CaseResult("close_error", "初始化失败后的连接关闭失败", "watchdog", Verdict.BLOCKED,
                                          "sim" if getattr(args,"tcp",None) else "protocol_hw", str(exc)))
    if directory is None:
        return 130 if interrupted else 2
    try:
        from .cli_report import write_report
        manifest["completed_at"] = datetime.now(timezone.utc).isoformat()
        manifest["interrupted"] = interrupted
        if profile is not None and args.operation not in ("sim", "replay"):
            for index, requirement in enumerate(profile["required_evidence"]):
                results.append(CaseResult(f"profile_evidence.{index}", f"配置要求的外部证据：{requirement}", "protocol",
                                          Verdict.MANUAL_REQUIRED, "physical_hil",
                                          "本次 CLI 未取得/核实独立现场验收附件；不能把协议响应或模拟代替此项"))
        # Freeze planned IDs, then add runtime safety/errors; do not silently drop
        # a missing case or ignore a BLOCKED cleanup row as an optional result.
        required = manifest.get("required_case_ids", [])
        manifest["required_case_ids"] = list(dict.fromkeys(required + [row.case_id for row in results]))
        report = write_report(directory, results, manifest)
        print(f"\n报告目录：{directory}\n结果：{json.dumps(report['summary']['counts'], ensure_ascii=False)}")
        print("模拟、实机协议、驱动器反馈、物理HIL独立判定；STOP OK不证明车体已停。")
        return 130 if interrupted else report["exit_code"]
    except Exception as exc:
        print(f"报告保存失败：{exc}；不能宣称测试通过。", file=sys.stderr)
        return 130 if interrupted else 2


if __name__ == "__main__":
    raise SystemExit(main())