"""Chinese operator UI; transport lifetime and final safety stop belong to main."""
from __future__ import annotations

import inspect
import json
import shlex
import struct
from pathlib import Path

from .cli_contract import (CaseResult, CaseSpec, SUITES, Verdict, decode_aux_status,
                           decode_diagnostic_blob, decode_status, response_result)
from . import pipe_robot_serial_harness_stage2 as wire

HELP = """安全交互命令（英文动词，中文说明）：
  help / ?                 显示帮助
  status [1|2|3|all]        查询轴状态；只显示有效反馈，无效字段为“未知”
  info [0|1|2|3]           查询设备信息（默认全设备）
  mode [1|2|3]             只查询模式；不允许直接修改模式
  aux [status|stop]        查询辅助状态 / 优先全局停止（同时停止电机）
  diag [get]               查询诊断；不自动 CLEAR
  diag clear STREAM_ID     两阶段清理确认（须已保存证据；不恢复历史运动）
  watchdog clear           显式确认后清看门狗锁存；不会自动使能或启动
  stop [1|2|3|all]         均请求优先全局安全停止；OK 不等于物理已停
  motion AXIS              逐轴、受 profile 约束的场景；无有效 profile 则阻塞
  quit / exit              返回主入口，由 finally 负责安全收尾
禁止 raw/send/hex/任意帧、广播运动、无限运动以及全局 --yes。
Ctrl+C 直接交给主入口：不得吞掉中断；现场异常立即使用物理急停。"""


def confirm(prompt: str) -> bool:
    """Accept only the exact Chinese token, never Enter, y, yes or whitespace."""
    try:
        return input(f"{prompt}\n请输入完整的“确认”继续（其他输入取消）：") == "确认"
    except EOFError:
        return False


def _scenarios():
    # Lazy import permits report/replay/UI tests before the scenario module loads.
    from . import cli_scenarios
    return cli_scenarios


def _show_case(spec: CaseSpec | str) -> bool:
    if isinstance(spec, str):
        print("\n目的：执行下面说明的测试；仅在现场条件满足时继续。")
        print("用户动作：阅读说明、保持急停可用，再逐项确认。")
        print("预期：仅以明确的测试证据判定，不以请求已发送判定 PASS。")
        print("失败处理：停止继续操作；必要时物理急停，保留日志，交主入口安全收尾。")
        return confirm(spec)
    print(f"\n【{spec.case_id}】{spec.title}（{spec.suite} / {spec.stage}，风险：{spec.risk}）")
    print(f"目的：{spec.purpose or spec.title}")
    print(f"用户动作 / 前置条件：{spec.preconditions or '确认现场无危险、日志可写、急停可用；不确定则取消。'}")
    print(f"预期 / 所需证据：{spec.evidence or '由场景核对响应及有效反馈；缺少证据不能判定 PASS。'}")
    print("失败处理：立即停止继续测试；STOP 是尽力而为，不是物理急停。异常时物理急停并保留证据。")
    return confirm("是否授权本项测试？（仅授权本项，不授权后续运动或 CLEAR）")


def run_wizard(client, suite='full', mode='bench', safety=None) -> list[CaseResult]:
    if suite not in SUITES:
        raise ValueError(f"未知测试套件：{suite}")
    if mode not in ('bench', 'motion'):
        raise ValueError("模式只能为 bench 或 motion")
    print(f"\nCLI 固件测试向导：套件 {suite}，模式 {mode}")
    print("主入口应已完成开口前安全确认；本向导不会打开或关闭串口。")
    print("bench 默认禁止使能/运动；默认不 CLEAR、不恢复历史运动或灯光。")
    print("100 ms 心跳 / 500 ms 租约；0x81 查询响应、0x82 周期状态、0x83 诊断分别路由。")
    if mode == 'motion' and (safety is None or not getattr(safety, 'profile', None)):
        return [CaseResult('wizard.profile', '受限运动配置', suite, Verdict.BLOCKED,
                           'physical_hil', '缺少有效 profile 和逐项现场授权，禁止运动')]
    # No KeyboardInterrupt handler: main's finally must see Ctrl+C.
    return list(_scenarios().run_hardware(client, suite=suite, mode=mode,
                                         safety=safety, confirm=_show_case))


def _axis(value: str, *, allow_all=False, allow_zero=False) -> int:
    if allow_all and value == 'all':
        return 0
    allowed = ('0', '1', '2', '3') if allow_zero else ('1', '2', '3')
    if value not in allowed:
        raise ValueError("轴号必须是 1、2、3" + (" 或 all" if allow_all else ""))
    return int(value)


def _stage(client) -> str:
    if getattr(client, 'stage', None) == 'sim' or getattr(client, 'is_simulation', False):
        return 'sim'
    # The in-memory simulator has no serial capability. Never label its evidence HIL.
    if type(getattr(client, 'transport', None)).__module__.endswith('.cli_simulator'):
        return 'sim'
    return 'protocol_hw'


def _query(client, name: str, axis=0, payload=b'') -> wire.Frame:
    # Intentionally private and restricted: shell input never becomes a command ID.
    allowed = {'GET_STATUS', 'GET_DEVICE_INFO', 'GET_MODE', 'GET_AUX_STATUS',
               'GET_REBOOT_DIAGNOSTIC', 'STOP', 'STOP_ALL', 'AUX_STOP',
               'CLEAR_WATCHDOG', 'CLEAR_REBOOT_DIAGNOSTIC'}
    if name not in allowed:
        raise PermissionError("交互界面禁止任意命令发送")
    command = wire.COMMANDS[name]
    response = client.request(command, axis=axis, payload=payload)
    if response.frame_type != wire.TYPE_RESPONSE or response.command != command or response.axis != axis:
        raise ValueError("普通响应路由不匹配；周期状态不能作为查询响应")
    return response


def _ok(response: wire.Frame) -> None:
    result = response_result(response)
    if result:
        raise ValueError(f"设备拒绝请求，结果码 0x{result:04X}（不是 PASS）")


def _print_decoded(decoded: dict) -> None:
    print(json.dumps({k: '未知 / 无有效反馈' if v is None else v for k, v in decoded.items()},
                     ensure_ascii=False, indent=2))


def _diagnostic(client) -> tuple[Verdict, str, dict]:
    response = _query(client, 'GET_REBOOT_DIAGNOSTIC', payload=b'\x02\x00')
    _ok(response)
    if len(response.payload) != 9:
        raise ValueError("诊断摘要长度错误")
    stream, fragments, events, flags = struct.unpack('<HHHB', response.payload[2:])
    evidence = dict(stream_id=stream, fragments=fragments, events=events, storage_flags=flags)
    if not stream:
        return Verdict.PASS, '空诊断查询响应合法；没有 blob/存储持久化/HIL 证据', evidence
    record = client.wait_diagnostic()
    if record is None:
        return Verdict.INCONCLUSIVE, '未得到完整诊断，不能验证 schema/CRC32；不 CLEAR', evidence
    # Automatic first-heartbeat diagnostics may still be queued. Never label an
    # older/different stream as evidence for the GET response just received.
    if not isinstance(record, dict) or record.get('stream_id') != stream:
        return Verdict.INCONCLUSIVE, '诊断记录与查询 stream_id 不匹配；不 CLEAR', {**evidence, 'record': record}
    blob = record.get('blob')
    if not isinstance(blob, bytes):
        path = record.get('path')
        if not isinstance(path, (str, Path)) or not path:
            return Verdict.INCONCLUSIVE, '缺少原始 blob；解码 JSON 不能独立证明 schema/CRC32', {**evidence, 'record': record}
        # A file failure must reach main's finally, not become a success/prompt.
        blob = Path(path).read_bytes()
        evidence['blob_path'] = str(path)
        evidence['persisted'] = record.get('persisted') is True
    decoded = decode_diagnostic_blob(blob)
    _print_decoded(decoded)
    return Verdict.PASS, '诊断完整 blob 的 schema/CRC32 已校验；不是物理或掉电持久化验收', {**evidence, 'decoded': decoded}


def _clear_result(response: wire.Frame, expected: int) -> None:
    # Frozen V1 clear lifecycle: REQUEST returns CLEAR_PENDING (not OK),
    # CONFIRM/CANCEL return OK. No trailing data is defined for these responses.
    if len(response.payload) != 2:
        raise ValueError("诊断清理响应长度错误；必须是精确的 u16 结果码")
    result = response_result(response)
    if result != expected:
        raise ValueError(f"诊断清理结果码错误：期望 0x{expected:04X}，收到 0x{result:04X}；不是 PASS")


def _clear_diagnostic(client, stream: int) -> tuple[Verdict, str]:
    if stream != 0:
        raise ValueError('两阶段诊断清理只允许 stream_id=0；非零传输 ID 不能用于全局清理')
    if not confirm("诊断清理第一阶段：stream_id=0。确认已保存原始 blob 和日志，申请全局清理？"):
        return Verdict.SKIP, '取消申请；未发送 CLEAR'
    first = _query(client, 'CLEAR_REBOOT_DIAGNOSTIC', payload=struct.pack('<HB', 0, wire.REQUEST_CLEAR))
    _clear_result(first, 0x0019)  # HOST_PROTOCOL_RESULT_CLEAR_PENDING
    print('设备返回 CLEAR_PENDING；尚未最终清理。REQUEST 后的新事件/公告可能保留。')
    if not confirm("诊断清理第二阶段：stream_id=0。此操作改变持久化清理状态，不能撤回；最终确认？"):
        cancel = _query(client, 'CLEAR_REBOOT_DIAGNOSTIC', payload=struct.pack('<HB', 0, wire.CANCEL_CLEAR))
        _clear_result(cancel, 0)
        return Verdict.SKIP, '取消最终确认；CANCEL_CLEAR 返回 OK，不发送 CONFIRM_CLEAR；未证明诊断已全空'
    second = _query(client, 'CLEAR_REBOOT_DIAGNOSTIC', payload=struct.pack('<HB', 0, wire.CONFIRM_CLEAR))
    _clear_result(second, 0)
    return Verdict.PASS, ('REQUEST_CLEAR 返回 CLEAR_PENDING，CONFIRM_CLEAR 返回 OK；仅验证两阶段响应。'
                          'REQUEST 后的新事件/公告可能保留，未证明诊断已全空；不是掉电持久化或物理状态证明')


def _motion(client, safety, axis: int) -> list[CaseResult]:
    if safety is None or not getattr(safety, 'profile', None) or getattr(safety, 'mode', None) != 'motion':
        return [CaseResult(f'shell.motion.{axis}', f'轴 {axis} 受限运动', 'motor', Verdict.BLOCKED,
                           'physical_hil', '必须由 main 选择 motion 模式、验证 profile；禁止直接使能/运动')]
    selected_profile = safety.profile['axes'][str(axis)]
    print(f"本次只允许轴 {axis}；配置限制：")
    _print_decoded(selected_profile)
    if not confirm(f"请确认轴 {axis} 已安全固定、行程无遮挡、急停可达；授权场景核验新鲜有效反馈后测试？"):
        return [CaseResult(f'shell.motion.{axis}', f'轴 {axis} 受限运动', 'motor', Verdict.SKIP,
                           'physical_hil', '未授权，未发送运动命令')]
    # Only an explicit axis-selection parameter is an authorization boundary.
    # A **kwargs sink, inferred case title or full motor suite is not sufficient.
    try:
        runner = _scenarios().run_hardware
        parameters = inspect.signature(runner).parameters
        if 'axes' in parameters and parameters['axes'].kind in (
                inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY):
            selected = {'axes': (axis,)}
        elif 'axis' in parameters and parameters['axis'].kind in (
                inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY):
            selected = {'axis': axis}
        else:
            return [CaseResult(f'shell.motion.{axis}', f'轴 {axis} 受限运动', 'motor', Verdict.BLOCKED,
                               'physical_hil', '场景接口未提供显式单轴选择，禁止退回全量 motor 测试')]
        # Scenarios own refresh_status, authorize_axis for each action, bounded
        # execution, final priority STOP and feedback/physical evidence verdicts.
        return list(runner(client, suite='motor', mode='motion', safety=safety,
                           confirm=_show_case, **selected))
    finally:
        safety.revoke(f'轴 {axis} 交互测试结束或中断；需要重新授权')


def run_shell(client, safety=None) -> list[CaseResult]:
    print("\nCLI 安全交互终端；输入 help 查看命令。默认不 CLEAR、不直接使能/运动。")
    print("STOP OK != 物理已停止；异常立即物理急停。Ctrl+C 交主入口 finally 收尾。")
    results: list[CaseResult] = []
    index = 0
    while True:
        try:
            line = input('机器人测试> ')
        except EOFError:
            return results
        try:
            words = shlex.split(line)
        except ValueError:
            print('命令引号不完整，请重试。')
            continue
        if not words:
            continue
        verb, args = words[0].lower(), words[1:]
        if verb in ('quit', 'exit') and not args:
            return results
        if verb in ('help', '?') and not args:
            print(HELP)
            continue
        index += 1
        case_id = f'shell.{index}.{verb}'
        title = f'交互命令：{line}'
        commands: list[int] = []
        evidence: dict = {}
        verdict, detail, suite, stage = Verdict.PASS, '仅验证协议响应，不代表物理验收', 'protocol', _stage(client)
        try:
            if verb == 'status' and len(args) <= 1:
                axis = _axis(args[0] if args else 'all', allow_all=True)
                commands = [wire.COMMANDS['GET_STATUS']]
                decoded_all = []
                for selected in ((1, 2, 3) if axis == 0 else (axis,)):
                    response = _query(client, 'GET_STATUS', selected)
                    _ok(response)
                    decoded = decode_status(response)
                    if safety is not None and hasattr(safety, 'refresh_status'):
                        safety.refresh_status(decoded)
                    _print_decoded(decoded)
                    decoded_all.append(decoded)
                evidence['statuses'] = decoded_all
            elif verb == 'info' and len(args) <= 1:
                axis = _axis(args[0] if args else '0', allow_zero=True)
                response = _query(client, 'GET_DEVICE_INFO', axis)
                _ok(response)
                if len(response.payload) < 3 or not 1 <= response.payload[2] <= 3 or len(response.payload) != 3 + 4 * response.payload[2]:
                    raise ValueError('设备信息长度/count 不符合契约')
                evidence = {'axis': axis, 'payload_hex': response.payload.hex()}
                commands = [wire.COMMANDS['GET_DEVICE_INFO']]
                _print_decoded(evidence)
            elif verb == 'mode' and len(args) <= 1:
                axis = _axis(args[0] if args else '1')
                response = _query(client, 'GET_MODE', axis)
                _ok(response)
                if len(response.payload) != 3 or response.payload[2] not in (0, 1, 4, 5):
                    raise ValueError('模式响应无效')
                evidence = {'axis': axis, 'mode': response.payload[2]}
                commands = [wire.COMMANDS['GET_MODE']]
                _print_decoded(evidence)
            elif verb == 'aux' and (not args or args == ['status']):
                decoded = decode_aux_status(_query(client, 'GET_AUX_STATUS'))
                if decoded['result']:
                    raise ValueError(f"辅助状态拒绝，结果码 0x{decoded['result']:04X}")
                evidence = decoded
                commands = [wire.COMMANDS['GET_AUX_STATUS']]
                _print_decoded(decoded)
                suite = 'aux'
            elif (verb == 'stop' and len(args) <= 1) or (verb == 'aux' and args == ['stop']):
                if safety is not None:
                    safety.revoke('操作员请求停止')
                if verb == 'stop':
                    _axis(args[0] if args else 'all', allow_all=True)
                # emergency_stop always enqueues AUX_STOP and STOP_ALL. Keep the
                # help and evidence truthful even for 'stop 1' / 'aux stop'.
                client.emergency_stop('操作员 STOP：全局停止，需要现场核验物理停止')
                commands = [wire.COMMANDS['AUX_STOP'], wire.COMMANDS['STOP_ALL']]
                evidence['stop_scope'] = 'global'
                verdict = Verdict.MANUAL_REQUIRED
                detail = '已请求优先全局 AUX_STOP/STOP_ALL；必须现场确认物理已停，不以软件 STOP/OK 判通过'
            elif verb == 'diag' and (not args or args == ['get']):
                verdict, detail, evidence = _diagnostic(client)
                commands = [wire.COMMANDS['GET_REBOOT_DIAGNOSTIC']]
                suite = 'diagnostic'
            elif verb == 'diag' and len(args) == 2 and args[0] == 'clear':
                stream = int(args[1], 0)
                if stream != 0:
                    raise ValueError('两阶段诊断清理只允许 stream_id=0；拒绝非零传输 ID')
                if safety is not None:
                    safety.revoke('诊断清理前撤销运动授权')
                verdict, detail = _clear_diagnostic(client, stream)
                commands = [wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC']] if verdict == Verdict.PASS else []
                suite = 'diagnostic'
            elif (verb == 'watchdog' and args == ['clear']) or (verb == 'clear-watchdog' and not args):
                if safety is not None:
                    safety.revoke('清看门狗之前撤销运动授权')
                if confirm('清看门狗锁存：确认机构已物理停止且无故障？清理不会恢复运动。'):
                    response = _query(client, 'CLEAR_WATCHDOG')
                    _ok(response)
                    commands = [wire.COMMANDS['CLEAR_WATCHDOG']]
                    detail = '仅清锁存响应成功；不会使能或重启运动'
                else:
                    verdict, detail = Verdict.SKIP, '未确认，未发送 CLEAR_WATCHDOG'
                suite = 'watchdog'
            elif verb == 'motion' and len(args) == 1:
                results.extend(_motion(client, safety, _axis(args[0])))
                continue
            else:
                verdict, detail = Verdict.BLOCKED, '命令不在安全白名单或参数非法；禁止 raw/send/任意帧与直接运动'
        except (ValueError, PermissionError) as exc:
            verdict, detail = Verdict.BLOCKED, str(exc)
        # I/O errors and KeyboardInterrupt deliberately escape: main stops in
        # finally. Never keep prompting after a broken serial/logging channel.
        evidence = {**evidence, 'commands': commands, 'operator_command': line}
        result = CaseResult(case_id, title, suite, verdict, stage, detail, evidence)
        results.append(result)
        print(f'[{verdict.value}] {detail}')
