"""UTF-8 Chinese reports and strictly offline wire-log verification.

This module never opens a transport, imports pyserial, or replays TX on a device.
File errors intentionally propagate to the entry point's safety/finally handler.
"""
from __future__ import annotations

import json
import math
import re
import struct
from collections import Counter
from dataclasses import asdict, is_dataclass
from pathlib import Path
from typing import Any

from .cli_contract import (CaseResult, Verdict, decode_aux_status,
                           decode_diagnostic_blob, decode_status)
from . import pipe_robot_serial_harness_stage2 as wire

STAGES = ("sim", "protocol_hw", "driver_feedback", "physical_hil", "firmware_ctest")
STAGE_LABELS = dict(zip(STAGES, ("模拟 / 离线协议", "实机协议链路", "驱动器有效反馈",
                               "物理 HIL / 人工观察", "固件原生 CTest")))
VERDICT_LABELS = {"PASS": "通过", "FAIL": "失败", "SKIP": "跳过",
                  "BLOCKED": "阻塞", "MANUAL_REQUIRED": "需要人工验证",
                  "INCONCLUSIVE": "证据不足"}
EXIT_CODES = {"PASS": 0, "FAIL": 1, "SKIP": 2, "BLOCKED": 2,
              "MANUAL_REQUIRED": 2, "INCONCLUSIVE": 2, "INTERRUPTED": 130}

# Frozen Core/BSP/Host/host_protocol.h result enum values.  STOP_ALL's
# two-byte response is a special request-level terminal, not an arbitrary
# failure response.
_HOST_RESULT_WATCHDOG_LATCHED = 0x0011
_HOST_RESULT_COMMAND_CANCELLED = 0x0012


def _jsonable(value: Any) -> Any:
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, bytes):
        return {"hex": value.hex()}
    if isinstance(value, Verdict):
        return value.value
    if is_dataclass(value) and not isinstance(value, type):
        return _jsonable(asdict(value))
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_jsonable(v) for v in value]
    return value


def _ids(manifest: dict, names: tuple[str, ...]) -> list[str] | None:
    for name in names:
        if name not in manifest:
            continue
        values = manifest[name]
        if not isinstance(values, (list, tuple)):
            raise ValueError(f"{name} 必须为用例列表")
        ids = []
        for value in values:
            if isinstance(value, str):
                case_id = value
            elif isinstance(value, dict):
                if value.get("required", True) is False and name.startswith("required"):
                    continue
                case_id = value.get("case_id")
            else:
                case_id = getattr(value, "case_id", None)
            if not isinstance(case_id, str) or not case_id:
                raise ValueError(f"{name} 包含无效用例 ID")
            ids.append(case_id)
        return list(dict.fromkeys(ids))
    return None


def _summary(rows: list[dict], manifest: dict) -> dict:
    selected = _ids(manifest, ("selected_case_ids", "selected_cases"))
    required = _ids(manifest, ("required_case_ids", "required_cases"))
    considered = rows if selected is None else [r for r in rows if r["case_id"] in selected]
    if required is None:
        required = selected if selected is not None else list(dict.fromkeys(r["case_id"] for r in rows))
    by_id: dict[str, list[dict]] = {}
    for row in considered:
        by_id.setdefault(row["case_id"], []).append(row)
    missing = [case_id for case_id in required if case_id not in by_id]
    duplicates = [case_id for case_id, group in by_id.items() if len(group) != 1]
    unknown = [r["case_id"] for r in considered
               if r["stage"] not in STAGES or r["verdict"] not in VERDICT_LABELS]
    unpassed = [case_id for case_id in required
                if case_id in by_id and any(r["verdict"] != "PASS" for r in by_id[case_id])]
    # An optional failing case is still a failure. Only required non-PASS cases
    # prevent success; an explicitly optional SKIP is never counted as PASS.
    failed = any(r["verdict"] == "FAIL" for r in considered)
    exit_code = 1 if failed else (2 if not required or missing or duplicates or unknown or unpassed else 0)
    return {"exit_code": exit_code, "counts": dict(Counter(r["verdict"] for r in considered)),
            "selected_count": len(considered), "required_case_ids": required,
            "missing_required": missing, "duplicate_case_ids": duplicates,
            "unpassed_required": unpassed, "invalid_case_ids": unknown,
            "all_required_passed": exit_code == 0}


def _command_number(value: Any) -> int | None:
    if isinstance(value, str) and value in wire.COMMANDS:
        return wire.COMMANDS[value]
    try:
        number = int(value, 0) if isinstance(value, str) else int(value)
    except (ValueError, TypeError):
        return None
    return number if number in wire.COMMANDS.values() and not isinstance(value, bool) else None


def _coverage(rows: list[dict], manifest: dict) -> dict:
    specs = manifest.get("case_specs", [])
    spec_commands = {s["case_id"]: s.get("commands", []) for s in specs
                     if isinstance(s, dict) and "case_id" in s}
    id_counts = Counter(r["case_id"] for r in rows)
    stages = {}
    for stage in STAGES:
        stage_rows = [r for r in rows if r["stage"] == stage]
        commands = []
        for name, number in wire.COMMANDS.items():
            matching = []
            for row in stage_rows:
                evidence = row.get("evidence", {})
                # Executed facts override scenario intent, including an empty
                # executed list. Never promote a hardware-stage plan to coverage.
                if "executed_commands" in evidence:
                    values = evidence["executed_commands"]
                elif "commands" in evidence:
                    values = evidence["commands"]  # UI/replay actual-query evidence
                else:
                    values = spec_commands.get(row["case_id"], []) if stage == "sim" else []
                if not isinstance(values, (list, tuple)):
                    values = [values]
                actual = {_command_number(v) for v in values}
                # B records full-write execution separately from validated
                # responses. A PASS row cannot cover a sent-but-unasserted
                # command. Explicit empty assertions mean no proven coverage.
                if row["verdict"] == "PASS" and "asserted_commands" in evidence:
                    asserted = evidence["asserted_commands"]
                    if not isinstance(asserted, (list, tuple)):
                        asserted = [asserted]
                    actual &= {_command_number(v) for v in asserted}
                if number in actual:
                    matching.append(row)
            # Conflicting or repeated case IDs cannot provide clean coverage.
            passed = [r["case_id"] for r in matching
                      if r["verdict"] == "PASS" and id_counts[r["case_id"]] == 1]
            unverified = [r["case_id"] for r in matching if r["verdict"] != "PASS"]
            commands.append({"command": f"0x{number:02X}", "name": name,
                             "covered": bool(passed) and not unverified,
                             "pass_cases": passed, "non_pass_cases": unverified})
        stages[stage] = {"label": STAGE_LABELS[stage], "counts": dict(Counter(r["verdict"] for r in stage_rows)),
                         "commands": commands,
                         "covered_commands": sum(c["covered"] for c in commands),
                         "total_commands": len(commands)}
    return {"schema_version": 1, "stages": stages,
            "note": "分层独立计数；executed_commands 优先；若有 asserted_commands，仅已执行且已断言的命令计 PASS 覆盖。实机层不能用计划命令补覆盖。SKIP/BLOCKED/人工待验/证据不足不是 PASS。模拟/离线不等于实机或 HIL。"}


def _markdown_cell(value: Any) -> str:
    return str(value).replace("\r", " ").replace("\n", "<br>").replace("|", "\\|")


def write_report(output_dir: Path, results, manifest: dict) -> dict:
    """Write report.json, report.md and coverage.json; return paths and summary.

    ``required_case_ids`` / ``selected_case_ids`` and ``case_specs`` may be
    supplied by main. Empty/missing required results never yield a vacuous PASS.
    Main owns process exit and may override the computed code with 130.
    """
    output_dir = Path(output_dir)
    safe_manifest = _jsonable(dict(manifest))
    rows = [_jsonable(r) for r in results]
    if any(not isinstance(r, dict) or not {"case_id", "title", "suite", "stage", "verdict"} <= r.keys()
           for r in rows):
        raise ValueError("结果不符合 CaseResult 契约")
    summary = _summary(rows, safe_manifest)
    coverage = _coverage(rows, safe_manifest)
    document = {"schema_version": 1, "manifest": safe_manifest, "summary": summary,
                "exit_codes": EXIT_CODES, "results": rows, "coverage": coverage,
                "interruption_policy": "主入口中断退出码覆盖为 130；仍须执行 finally 安全停止。"}
    # Serialize everything before touching files; never claim success on I/O errors.
    json_text = json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    coverage_text = json.dumps(coverage, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    lines = ["# CLI 固件测试报告", "", f"- 建议退出码：**{summary['exit_code']}**",
             "- 0：所选必需用例全部 PASS；1：FAIL；2：阻塞/跳过/人工待验/证据不足；130：主入口处理中断。",
             "- STOP 返回 OK 只代表协议请求完成，不代表物理已停止。",
             "- 默认不 CLEAR；不从日志恢复运动、灯光或历史状态。", "",
             "## 执行清单", "", "```json", json.dumps(safe_manifest, ensure_ascii=False, indent=2), "```", "",
             "## 用例结果", "", "| 用例 | 套件 | 证据层级 | 结论 | 详情 |", "|---|---|---|---|---|"]
    for row in rows:
        lines.append("| " + " | ".join(_markdown_cell(x) for x in
                     (f"{row['case_id']}：{row['title']}", row['suite'], STAGE_LABELS.get(row['stage'], row['stage']),
                      VERDICT_LABELS.get(row['verdict'], row['verdict']), row.get('detail', ''))) + " |")
    lines += ["", "## 必需用例完整性", "", f"- 缺失：{', '.join(summary['missing_required']) or '无'}",
              f"- 未通过：{', '.join(summary['unpassed_required']) or '无'}",
              f"- 重复 ID：{', '.join(summary['duplicate_case_ids']) or '无'}", "",
              "## 分层覆盖（禁止跨层替代）", "", "| 层级 | PASS | FAIL | 其他 | 命令覆盖 |", "|---|---:|---:|---:|---:|"]
    for stage in STAGES:
        item = coverage['stages'][stage]
        counts = item['counts']
        other = sum(v for k, v in counts.items() if k not in ('PASS', 'FAIL'))
        lines.append(f"| {item['label']} | {counts.get('PASS', 0)} | {counts.get('FAIL', 0)} | {other} | {item['covered_commands']}/{item['total_commands']} |")
    lines += ["", coverage['note'], "", "## 原始证据", ""]
    for row in rows:
        lines += [f"### {_markdown_cell(row['case_id'])}", "", "```json",
                  json.dumps(row.get('evidence', {}), ensure_ascii=False, indent=2, allow_nan=False), "```", ""]
    output_dir.mkdir(parents=True, exist_ok=True)
    paths = {"report_json": output_dir / "report.json", "report_markdown": output_dir / "report.md",
             "coverage_json": output_dir / "coverage.json"}
    for key, text in (("report_json", json_text), ("report_markdown", "\n".join(lines) + "\n"),
                      ("coverage_json", coverage_text)):
        paths[key].write_text(text, encoding="utf-8", newline="\n")
    return {"exit_code": summary["exit_code"], "summary": summary, "coverage": coverage,
            **{key: str(path) for key, path in paths.items()}}


def _result(case_id: str, title: str, verdict: Verdict, detail: str, **evidence) -> CaseResult:
    return CaseResult(case_id, title, "protocol", verdict, "sim", detail,
                      {"offline": True, **evidence})


def _records(text: str) -> tuple[list[dict], dict]:
    if not text.strip():
        return [], {}
    stripped = text.lstrip()
    if stripped.startswith("["):
        records = json.loads(text)
        manifest = {}
    else:
        try:
            document = json.loads(text)
        except json.JSONDecodeError:
            records = [json.loads(line) for line in text.splitlines() if line.strip()]
            manifest = {}
        else:
            if isinstance(document, dict) and "records" in document:
                records, manifest = document["records"], document.get("manifest", {})
            else:
                records, manifest = [document], {}
    if not isinstance(records, list) or any(not isinstance(r, dict) for r in records) or not isinstance(manifest, dict):
        raise ValueError("日志必须为 JSONL 对象、对象数组或含 records 的对象")
    return records, manifest


def _stamp(record: dict) -> float | None:
    for key, multiplier in (("monotonic_ms", 1), ("timestamp_ms", 1), ("time_ms", 1),
                            ("t_ms", 1), ("monotonic", 1000), ("timestamp", 1000)):
        if key in record:
            value = record[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError("日志时间戳必须为有限非负数")
            return value * multiplier
    return None



def _event(record: dict) -> str:
    # An intent can never become a transmission through a direction alias.
    audit_events = {value.lower() for field in ("kind", "event", "direction")
                    if isinstance(value := record.get(field), str) and
                    value.lower() in ("tx_attempt", "tx_raw", "tx_cancelled", "tx_failed")}
    if len(audit_events) > 1:
        raise ValueError("发送审计事件标签矛盾")
    if audit_events:
        return audit_events.pop()
    value = record.get("direction", record.get("event", record.get("kind", "")))
    if not isinstance(value, str):
        raise ValueError("日志事件类型错误")
    value = value.lower()
    return {"send": "tx", "receive": "rx", "recv": "rx", "frame_tx": "tx",
            "frame_rx": "rx", "rx_raw": "rx"}.get(value, value)


def _raw_bytes(record: dict) -> bytes:
    raw_hex = record.get("raw_hex", record.get("data_hex", record.get("hex", record.get("raw"))))
    if not isinstance(raw_hex, str) or not raw_hex.strip() or not re.fullmatch(r"[0-9a-fA-F\s]+", raw_hex):
        raise ValueError("帧字节必须为非空十六进制字符串")
    return bytes.fromhex(raw_hex)


def _transmission_key(record: dict, *, with_bytes: bool = True) -> tuple[int, int, int]:
    if not with_bytes:
        values = tuple(record[name] for name in ("sequence", "command", "axis"))
        if any(type(value) is not int for value in values):
            raise ValueError("发送结果必须包含整数 sequence/command/axis")
        return values
    parser = wire.StreamingParser()
    frames = parser.feed(_raw_bytes(record))
    if len(frames) != 1 or parser.buffer or parser.invalid_frames or parser.discarded_bytes:
        raise ValueError("原生发送记录必须是一个完整有效帧")
    frame = frames[0]
    wire.validate_frame(frame)
    if frame.frame_type != wire.TYPE_REQUEST:
        raise ValueError("原生发送记录不是请求帧")
    for field in ("sequence", "command", "axis"):
        if field in record and (type(record[field]) is not int or record[field] != getattr(frame, field)):
            raise ValueError("发送元数据与帧字节不一致")
    return frame.sequence, frame.command, frame.axis


def _committed_records(records: list[dict], results: list[CaseResult]) -> list[tuple[int, dict]]:
    """Pair full-write commits before routing RX; never replay send intentions.

    The client's RX thread can log a response before post-write tx_raw. Move
    each verified full-write record to its tx_attempt position/timestamp, not
    to an invented or response-derived time. Legacy byte-only logs remain
    observations; a log using the attempt schema must pair every commit.
    """
    use_attempts = any(isinstance(value := record.get(field), str) and
                       value.lower() in ("tx_attempt", "tx_cancelled", "tx_failed")
                       for record in records for field in ("kind", "event", "direction"))
    attempts: dict[tuple[int, int, int], tuple[int, dict]] = {}
    outcomes: set[tuple[int, int, int]] = set()
    replacements: dict[int, dict] = {}
    skipped: set[int] = set()
    previous_stamp = None
    for line, record in enumerate(records, 1):
        try:
            stamp = _stamp(record)
            if stamp is not None:
                if previous_stamp is not None and stamp < previous_stamp:
                    raise ValueError("日志时间戳倒退；无法可信判断先后/迟到")
                previous_stamp = stamp
            event = _event(record)
            if event == "tx_attempt":
                skipped.add(line)
                key = _transmission_key(record)
                if key in attempts:
                    raise ValueError("发送意图键重复；无法关联提交")
                attempts[key] = (line, record)
            elif event == "tx_raw" and use_attempts:
                skipped.add(line)
                key = _transmission_key(record)
                if key not in attempts or key in outcomes:
                    raise ValueError("成功发送无唯一匹配 tx_attempt，或结果重复/矛盾")
                attempt_line, attempt = attempts[key]
                if _raw_bytes(record) != _raw_bytes(attempt):
                    raise ValueError("成功发送字节与 tx_attempt 不同")
                attempt_timeout, commit_timeout = _timeout_ms(attempt, {}), _timeout_ms(record, {})
                if attempt_timeout is not None and commit_timeout is not None and attempt_timeout != commit_timeout:
                    raise ValueError("发送意图与提交的请求时限矛盾")
                outcomes.add(key)
                merged = {**record, **attempt, "kind": "tx_raw", "direction": "tx"}
                for field in ("timestamp", "monotonic", "monotonic_ms", "timestamp_ms", "time_ms", "t_ms"):
                    merged.pop(field, None)
                if _stamp(attempt) is not None:
                    merged["monotonic_ms"] = _stamp(attempt)
                merged["_commit_line"] = line
                replacements[attempt_line] = merged
            elif event in ("tx_cancelled", "tx_failed"):
                skipped.add(line)
                key = _transmission_key(record, with_bytes=False)
                if key not in attempts or key in outcomes:
                    raise ValueError("取消/失败无唯一发送意图，或结果矛盾")
                outcomes.add(key)
                verdict = Verdict.BLOCKED if event == "tx_cancelled" else Verdict.FAIL
                results.append(_result(f"replay.{event}.{line}", "未提交发送", verdict,
                                       "发送已取消；意图不算已发送" if event == "tx_cancelled" else
                                       "写入失败/短写，传输不确定；不将意图视为成功发送",
                                       line=line, key=key, committed=False))
        except (ValueError, TypeError, KeyError, struct.error) as exc:
            skipped.add(line)
            results.append(_result(f"replay.transmission_invalid.{line}", "发送审计/时序", Verdict.FAIL,
                                   str(exc), line=line))
    for key, (line, _) in attempts.items():
        if key not in outcomes:
            results.append(_result(f"replay.uncommitted.{line}", "缺少发送提交", Verdict.INCONCLUSIVE,
                                   "仅 tx_attempt，没有成功全量写入证据；不能算已发送", line=line,
                                   key=key, committed=False))
    return [(line, replacements[line] if line in replacements else record)
            for line, record in enumerate(records, 1) if line in replacements or line not in skipped]


def _timeout_ms(record: dict, manifest: dict) -> float | None:
    # Canonical TX timeout_ms / manifest request_timeout_ms. Accept the early
    # response_timeout_ms spelling, but never assume the CLI's runtime default.
    for source in (record, manifest):
        values = [source[key] for key in ("timeout_ms", "request_timeout_ms", "response_timeout_ms") if key in source]
        if not values:
            continue
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError("请求时限必须为有限正数毫秒")
        if any(v != values[0] for v in values[1:]):
            raise ValueError("请求时限字段/别名矛盾")
        return values[0]
    return None


def _validate_response(frame: wire.Frame) -> None:
    wire.validate_frame(frame)
    if frame.command not in wire.COMMANDS.values():
        raise ValueError("未知响应命令")
    if frame.axis not in wire.command_contract(frame.command)[0]:
        raise ValueError("响应轴路由错误")
    result = struct.unpack_from("<H", frame.payload)[0]
    if frame.command == wire.COMMANDS["STOP_ALL"]:
        from .cli_contract import decode_stop_all
        decode_stop_all(frame)
    elif frame.command == wire.COMMANDS["GET_STATUS"]:
        decode_status(frame)
    elif frame.command == wire.COMMANDS["GET_AUX_STATUS"]:
        decode_aux_status(frame)
    elif result:
        if len(frame.payload) != 2:
            raise ValueError("失败响应必须只有结果码")
    elif frame.command == wire.COMMANDS["GET_DEVICE_INFO"]:
        from .cli_contract import decode_device_info
        decode_device_info(frame)
    elif frame.command in (wire.COMMANDS["GET_MODE"], wire.COMMANDS["SET_MODE"]):
        if len(frame.payload) != 3 or frame.payload[2] not in (0, 1, 4, 5):
            raise ValueError("模式响应错误")
    elif frame.command == wire.COMMANDS["GET_REBOOT_DIAGNOSTIC"]:
        if len(frame.payload) != 9:
            raise ValueError("诊断摘要长度错误")
    elif len(frame.payload) != 2:
        raise ValueError("普通响应长度错误")


def replay_log(path: Path, output_dir: Path | None = None) -> list[CaseResult]:
    """Validate recorded bytes only, with separate TX/RX parsers and routing.

    Supports legacy byte observations and native tx_attempt/full-write tx_raw
    records. Pair commits in a first pass before routing early RX. TX timeout_ms
    or manifest request_timeout_ms (response_timeout_ms alias) is required to
    prove timing; no default timeout, serial import or wire retransmission.
    """
    path = Path(path)
    results: list[CaseResult] = []
    try:
        records, manifest = _records(path.read_text(encoding="utf-8-sig"))
    except (ValueError, UnicodeError, OSError) as exc:
        results.append(_result("replay.input", "离线日志读取", Verdict.FAIL, str(exc), source=str(path)))
        records, manifest = [], {}
    parsers = {direction: wire.StreamingParser() for direction in ("tx", "rx")}
    pending: dict[tuple[int, int, int], dict] = {}
    expired: set[tuple[int, int, int]] = set()
    receivers: dict[int, wire.DiagnosticReassembler] = {}
    fragments: dict[tuple[int, int], bytes] = {}
    totals: dict[int, int] = {}
    frame_count = 0
    timed_responses = 0
    untimed_responses = 0
    metadata_events = {"manifest", "session", "open", "close", "heartbeat", "status", "diagnostic",
                       "response", "case", "case_result", "safety", "note", "shutdown", "stop", "summary",
                       "started", "closed", "tx_frame", "rx_frame", "response_matched",
                       "stop_sent", "stop_response",
                       "diagnostic_complete", "diagnostic_persisted", "diagnostic_persistence_stale", "tx_silence"}
    for line, record in _committed_records(records, results):
        try:
            stamp = _stamp(record)
            event = _event(record)
            if event == "tx_raw":
                event = "tx"
            if event == "manifest":
                manifest.update(record.get("manifest", {}))
            if event in ("timeout", "request_timeout"):
                key = (int(record["sequence"]), int(record["command"]), int(record["axis"]))
                old = pending.pop(key, None)
                expired.add(key)
                results.append(_result(f"replay.timeout.{line}", "请求超时", Verdict.FAIL,
                                       "超时不能被迟到响应改写为通过", line=line, key=key, matched=old is not None))
                continue
            if event in ("error", "io_error", "log_error", "parser_error", "parser_invalid", "invalid_frame", "fault", "response_unmatched",
                         "stop_timeout", "stop_wait_timeout", "stop_failed"):
                raise ValueError(f"日志记录错误：{record.get('detail', record.get('error', event))}")
            if event not in parsers:
                if event in metadata_events and not any(k in record for k in ("raw_hex", "hex", "raw")):
                    continue
                raise ValueError(f"未知日志事件：{event!r}")
            raw = _raw_bytes(record)
            parser = parsers[event]
            invalid, discarded = parser.invalid_frames, parser.discarded_bytes
            frames = parser.feed(raw)
            if parser.invalid_frames != invalid or parser.discarded_bytes != discarded:
                results.append(_result(f"replay.wire.{line}", "帧 CRC/长度/同步", Verdict.FAIL,
                                       "日志含坏帧或丢弃字节；重同步不等于通过", line=line, direction=event))
            for frame in frames:
                frame_count += 1
                wire.validate_frame(frame)
                key = (frame.sequence, frame.command, frame.axis)
                evidence = {"line": line, "direction": event, "sequence": frame.sequence,
                            "commands": [frame.command], "axis": frame.axis}
                if "_commit_line" in record:
                    evidence.update(commit_line=record["_commit_line"], committed=True)
                if event == "tx":
                    if frame.frame_type != wire.TYPE_REQUEST:
                        raise ValueError("TX 不是请求帧")
                    if not wire.expected_response(frame.command):
                        continue
                    if key in pending or key in expired:
                        raise ValueError("请求键重复/复用超时键，响应关联不明确")
                    timeout = _timeout_ms(record, manifest)
                    # REQUEST_CLEAR on global stream 0 legitimately returns
                    # CLEAR_PENDING, not generic OK. Derive the frozen lifecycle
                    # expectation from the actual sent payload, never RX bytes.
                    clear_contract_result = None
                    if frame.command == wire.COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"] and len(frame.payload) == 3:
                        clear_stream, clear_action = struct.unpack("<HB", frame.payload)
                        if clear_stream == 0:
                            clear_contract_result = {
                                wire.REQUEST_CLEAR: 0x0019,
                                wire.CONFIRM_CLEAR: 0x0000,
                                wire.CANCEL_CLEAR: 0x0000,
                            }.get(clear_action)
                    # An explicit scenario expectation is an assertion.  The
                    # frozen diagnostic lifecycle also supplies a request-derived
                    # contract expectation.  Every other request with no
                    # expectation is protocol-only: never manufacture OK from RX.
                    if "expected_result" in record:
                        expected = record["expected_result"]
                        expectation_source = "explicit"
                        if type(expected) is not int or not 0 <= expected <= 0xFFFF:
                            raise ValueError("expected_result 必须为 u16")
                    elif clear_contract_result is not None:
                        expected = clear_contract_result
                        expectation_source = "protocol_contract"
                    else:
                        expected = None
                        expectation_source = "none"
                    pending[key] = {"stamp": stamp, "timeout": timeout, "expected": expected,
                                    "expectation_source": expectation_source,
                                    "tx_line": line, "commit_line": record.get("_commit_line")}
                elif frame.frame_type == wire.TYPE_STATUS:
                    # Unsolicited 0x82 NEVER consumes a pending 0x81 query.
                    decoded = decode_status(frame)
                    results.append(_result(f"replay.status.{line}.{frame_count}", "周期状态独立路由", Verdict.PASS,
                                           "仅验证协议字段和有效位；不验证物理反馈", **evidence, decoded=decoded))
                elif frame.frame_type == wire.TYPE_DIAGNOSTIC:
                    _, _, stream, index, count, _, _ = struct.unpack("<BBHHHBB", frame.payload[:10])
                    if stream in totals and totals[stream] != count:
                        raise ValueError("诊断分片总数改变")
                    totals[stream] = count
                    fragment_key = (stream, index)
                    data = frame.payload[10:]
                    if fragment_key in fragments and fragments[fragment_key] != data:
                        raise ValueError("重复诊断分片内容改变")
                    fragments[fragment_key] = data
                    receiver = receivers.setdefault(stream, wire.DiagnosticReassembler())
                    ack = receiver.accept(frame)  # calculated only, never transmitted
                    if ack.kind == wire.ACK_COMPLETE and not any(r.case_id == f"replay.blob.{stream}" for r in results):
                        decoded = decode_diagnostic_blob(receiver.payload())
                        results.append(_result(f"replay.blob.{stream}", "诊断 schema / CRC32", Verdict.PASS,
                                               "完整离线重组并校验 trailer/schema/CRC32", **evidence, decoded=decoded))
                elif frame.frame_type == wire.TYPE_RESPONSE:
                    _validate_response(frame)
                    request = pending.pop(key, None)
                    if request is None:
                        raise ValueError("迟到响应" if key in expired else "响应无匹配请求（sequence/command/axis 错误或重复）")
                    actual = struct.unpack_from("<H", frame.payload)[0]
                    expected = request["expected"]
                    if expected is not None and actual != expected:
                        raise ValueError(f"结果码错误：期望 {expected}，收到 {actual}")
                    timed = stamp is not None and request["stamp"] is not None and request["timeout"] is not None
                    if timed:
                        if stamp < request["stamp"]:
                            raise ValueError("响应时间早于发送意图；不能证明关联")
                        if stamp - request["stamp"] > request["timeout"]:
                            expired.add(key)
                            raise ValueError("响应超过记录的请求截止时间；迟到不是 PASS")
                        timed_responses += 1
                    else:
                        untimed_responses += 1
                    response_evidence = dict(evidence, timing_verified=timed, result=actual,
                                             tx_line=request["tx_line"],
                                             commit_line=request["commit_line"],
                                             expectation_source=request["expectation_source"],
                                             business_result_asserted=expected is not None)
                    if expected is not None:
                        response_evidence["expected_result"] = expected
                    detail = ("0x81 按 sequence/command/axis 匹配并满足显式结果预期"
                              if expected is not None else
                              "0x81 按 sequence/command/axis 匹配；仅验证冻结报文合同，未断言业务结果")
                    results.append(_result(f"replay.response.{line}.{frame_count}", "普通响应关联", Verdict.PASS,
                                           detail, **response_evidence))
                else:
                    raise ValueError("RX 不允许请求帧")
        except (ValueError, TypeError, KeyError, struct.error, TimeoutError) as exc:
            results.append(_result(f"replay.invalid.{line}", "离线记录验证", Verdict.FAIL, str(exc), line=line))
    for direction, parser in parsers.items():
        if parser.buffer:
            results.append(_result(f"replay.truncated.{direction}", "截断帧", Verdict.FAIL,
                                   "日志结束仍有不完整帧", direction=direction, remaining_hex=bytes(parser.buffer).hex()))
    for key in pending:
        results.append(_result(f"replay.missing.{key[0]}.{key[1]}.{key[2]}", "缺失普通响应", Verdict.INCONCLUSIVE,
                               "只有请求/周期状态，不能证明查询成功", key=key))
    for stream, receiver in receivers.items():
        if not receiver.complete:
            results.append(_result(f"replay.incomplete.{stream}", "诊断缺片", Verdict.INCONCLUSIVE,
                                   "没有完整诊断 blob，无法验证 schema/CRC32", stream_id=stream))
    if not frame_count and not results:
        results.append(_result("replay.empty", "离线日志", Verdict.INCONCLUSIVE, "没有可验证的帧；空日志不是 PASS"))
    if frame_count and results and not any(r.case_id.startswith(('replay.response.', 'replay.blob.')) for r in results):
        results.append(_result("replay.observation_only", "仅单向观察证据", Verdict.INCONCLUSIVE,
                               "只有周期状态/单向发送等观察，不能证明查询完成或完整诊断"))
    if untimed_responses:
        results.append(_result("replay.timing", "响应时限证据", Verdict.INCONCLUSIVE,
                               "缺少单调时间或 timeout_ms，不能排除迟到", untimed_responses=untimed_responses,
                               timed_responses=timed_responses))
    if not results:
        results.append(_result("replay.no_response", "无响应命令观察", Verdict.INCONCLUSIVE,
                               "仅有心跳发送；无法证明租约/观察时段内无响应"))
    if output_dir is not None:
        write_report(output_dir, results, {"operation": "replay", "source": str(path), "offline": True,
                                         "hardware_opened": False})
    return results
