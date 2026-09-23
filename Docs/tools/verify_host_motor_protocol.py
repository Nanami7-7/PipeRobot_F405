from pathlib import Path
import os
import re

import pdfplumber
from pypdf import PdfReader

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "Docs" / "上位机电机控制通信协议_V1.0.md"
DEFAULT_PDF = ROOT / "output" / "pdf" / "上位机电机控制通信协议规范_V1.0.pdf"
PDF = Path(os.environ.get("HOST_MOTOR_PROTOCOL_OUTPUT", DEFAULT_PDF)).resolve()
FRAME_LINE = re.compile(r"^(上位机 -> 设备端|设备端 -> 上位机):\s*((?:[0-9A-Fa-f]{2}\s*)+)$")
COMMANDS = {0x01, 0x10, 0x11, 0x20, 0x21, 0x22, 0x30, 0x31, 0x40}


def crc16_modbus(data: bytes) -> int:
    value = 0xFFFF
    for octet in data:
        value ^= octet
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def fail(message):
    raise AssertionError(message)


def validate_request_shape(frame):
    packet = frame["packet"]
    command, axis, length = packet[6], packet[7], frame["payload_len"]
    if command not in COMMANDS:
        fail(f"line {frame['line']}: unknown command 0x{command:02X}")
    expected = {
        0x01: (0, 0),       # GET_DEVICE_INFO: axis 0 means all devices
        0x10: (1, 0),       # ENABLE
        0x11: (1, 0),       # DISABLE
        0x20: (1, 8),       # MOVE_RELATIVE: signed i64
        0x21: (1, 8),       # MOVE_ABSOLUTE: signed i64
        0x22: (1, 4),       # SET_VELOCITY: signed i32
        0x30: (1, 0),       # STOP_AXIS
        0x31: (0, 0),       # STOP_ALL
        0x40: (1, 0),       # GET_STATUS
    }
    axis_kind, expected_len = expected[command]
    if length != expected_len:
        fail(f"line {frame['line']}: command 0x{command:02X} payload length must be {expected_len}")
    if (axis_kind == 0 and axis != 0) or (axis_kind == 1 and axis not in (1, 2, 3)):
        fail(f"line {frame['line']}: invalid axis {axis} for command 0x{command:02X}")


def main():
    text = SOURCE.read_text(encoding="utf-8-sig")
    if not text.startswith("# 上位机电机控制通信协议规范"):
        fail("unexpected Markdown title")
    required_sections = [
        "## 1. 上位机连接与交互约定", "## 2. 帧格式与校验",
        "## 3. 轴号、设备能力与原生单位", "## 4. 通用响应与结果码",
        "## 5. 功能命令规范", "## 6. 状态字段与有效性",
        "## 7. 交互示例与故障恢复",
    ]
    for heading in required_sections:
        if heading not in text:
            fail(f"missing source section: {heading}")
    if any(term in text for term in ("台架验证清单", "MCU 命令层", "驱动分层设计", "PC 端打包代码")):
        fail("source contains out-of-scope implementation material")

    frames = []
    for line_no, line in enumerate(text.splitlines(), 1):
        match = FRAME_LINE.fullmatch(line.strip())
        if not match:
            continue
        direction, raw = match.groups()
        packet = bytes.fromhex(raw)
        if len(packet) < 12:
            fail(f"line {line_no}: frame shorter than minimum")
        if packet[:2] != b"\xA5\x5A":
            fail(f"line {line_no}: invalid sync bytes")
        payload_len = int.from_bytes(packet[8:10], "little")
        if payload_len > 64:
            fail(f"line {line_no}: payload exceeds 64 bytes")
        if len(packet) != 12 + payload_len:
            fail(f"line {line_no}: declared length does not match frame bytes")
        if crc16_modbus(packet[2:-2]) != int.from_bytes(packet[-2:], "little"):
            fail(f"line {line_no}: CRC mismatch")
        if packet[2] != 1:
            fail(f"line {line_no}: unsupported protocol version in example")
        expected_type = 1 if direction == "上位机 -> 设备端" else 0x81
        if packet[3] != expected_type:
            fail(f"line {line_no}: type does not match direction")
        frames.append({
            "line": line_no, "direction": direction, "packet": packet,
            "seq": int.from_bytes(packet[4:6], "little"),
            "command": packet[6], "axis": packet[7], "payload_len": payload_len,
        })

    requests, responses = {}, {}
    for frame in frames:
        key = (frame["seq"], frame["command"], frame["axis"])
        target = requests if frame["direction"] == "上位机 -> 设备端" else responses
        target.setdefault(key, []).append(frame)
        if target is requests:
            validate_request_shape(frame)
    if not frames:
        fail("no complete hexadecimal command examples found")
    if any(len(v) != 1 for v in requests.values()) or any(len(v) != 1 for v in responses.values()):
        fail("duplicate request/response correlation tuple in examples")
    for key in responses:
        if key not in requests:
            fail(f"response without request: {key}")
    intentionally_lost = {(0x100F, 0x20, 1)}
    unmatched = set(requests) - set(responses)
    if unmatched != intentionally_lost:
        fail(f"unexpected request/response mismatch: {unmatched}")
    for key, resp_list in responses.items():
        req = requests[key][0]["packet"]
        resp = resp_list[0]["packet"]
        if req[4:8] != resp[4:8]:
            fail(f"sequence/command/axis echo mismatch for {key}")
        if resp[3] != 0x81:
            fail(f"response type is not 0x81 for {key}")

    if not COMMANDS.issubset({f["command"] for f in frames}):
        fail(f"missing command examples: {COMMANDS - {f['command'] for f in frames}}")
    response_packets = [f["packet"] for f in frames if f["direction"] == "设备端 -> 上位机"]
    if not any(p[6] == 0x01 and p[7] == 0 and p[8:10] == b"!\x00" for p in response_packets):
        fail("GET_DEVICE_INFO all-axis response must have payload length 33")
    if not any(p[6] == 0x40 and p[8:10] == b"(\x00" for p in response_packets):
        fail("GET_STATUS response must have payload length 40")
    partial = [p for p in response_packets if p[6] == 0x31]
    if not partial or partial[0][10:18] != bytes.fromhex("0D 00 00 00 00 00 07 00"):
        fail("STOP_ALL partial-result example is inconsistent")
    if not any(p[6] == 0x21 and p[7] == 1 and p[10:12] == bytes.fromhex("08 00") for p in response_packets):
        fail("zero absolute-position RANGE example is missing")
    if not any(p[6] == 0x30 and p[7] == 3 and p[10:12] == bytes.fromhex("07 00") for p in response_packets):
        fail("axis-3 NOT_SUPPORTED stop example is missing")
    if not any(f["packet"][6] == 0x20 and f["packet"][10:18] == bytes.fromhex("00 7D 00 00 00 00 00 00") for group in requests.values() for f in group):
        fail("signed i64 relative-position little-endian example is missing")
    if not any(f["packet"][6] == 0x21 and f["packet"][10:18] == bytes.fromhex("A0 86 01 00 00 00 00 00") for group in requests.values() for f in group):
        fail("signed i64 absolute-position little-endian example is missing")

    required_phrases = [
        "115200 8N1", "19200 8N1", "不是硬件急停",
        "自动重发可能造成同一位移执行两次", "待实机确认",
        "TARGET_REACHED", "CRC-16/MODBUS", "上位机 -> 设备端",
    ]
    for phrase in required_phrases:
        if phrase not in text:
            fail(f"missing required safety/transport phrase: {phrase}")
    for char in "\u2010\u2011\u2012\u2013\u2014\u2015\u2212\ufffd":
        if char in text:
            fail(f"non-ASCII dash or replacement glyph found: U+{ord(char):04X}")

    if not PDF.exists():
        fail("PDF output missing")
    reader = PdfReader(str(PDF))
    if len(reader.pages) < 3:
        fail(f"PDF has too few pages for cover, contents, and seven sections: {len(reader.pages)}")
    extracted = "\n".join(page.extract_text() or "" for page in reader.pages)
    if "\ufffd" in extracted:
        fail("PDF text extraction contains replacement glyph")
    for phrase in ("帧格式与校验", "功能命令规范", "GET_DEVICE_INFO", "STOP_ALL", "状态字段与有效性", "上位机使用规范"):
        if phrase not in extracted:
            fail(f"PDF text missing required phrase: {phrase}")
    for phrase in ("台架验证清单", "MCU 命令层", "motor_base /", "固件分层设计"):
        if phrase in extracted:
            fail(f"PDF contains out-of-scope implementation material: {phrase}")
    with pdfplumber.open(str(PDF)) as pdf:
        if len(pdf.pages) != len(reader.pages):
            fail("pdfplumber/pypdf page counts differ")
        sparse = [i + 1 for i, page in enumerate(pdf.pages) if i > 1 and len((page.extract_text() or "").strip()) < 60]
        if sparse:
            fail(f"unexpectedly sparse body pages: {sparse}")

    print(f"Validated {len(frames)} complete example frames: {len(requests)} requests, {len(responses)} responses.")
    print("CRC, frame lengths, little-endian fields, command payload contracts, correlation echoes and safety examples: PASS")
    print(f"PDF pages: {len(reader.pages)}; extracted chars: {len(extracted)}; required sections and scope: PASS")
    print("UTF-8 source and ASCII dash / replacement-glyph checks: PASS")


if __name__ == "__main__":
    main()
