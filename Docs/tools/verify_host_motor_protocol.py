from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "Docs" / "上位机电机控制通信协议_V1.0.md"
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
    expected_lengths = {
        0x01: 0,       # GET_DEVICE_INFO: one axis or axis 0 for all devices
        0x10: 0,       # ENABLE
        0x11: 0,       # DISABLE
        0x20: 8,       # MOVE_RELATIVE: signed i64
        0x21: 8,       # MOVE_ABSOLUTE: signed i64
        0x22: 4,       # SET_VELOCITY: signed i32
        0x30: 0,       # STOP_AXIS
        0x31: 0,       # STOP_ALL
        0x40: 0,       # GET_STATUS
    }
    if command not in expected_lengths:
        fail(f"line {frame['line']}: unknown command 0x{command:02X}")
    if length != expected_lengths[command]:
        fail(f"line {frame['line']}: command 0x{command:02X} payload length must be {expected_lengths[command]}")
    valid_axes = {0, 1, 2, 3} if command == 0x01 else ({0} if command == 0x31 else {1, 2, 3})
    if axis not in valid_axes:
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
    if "{{FRAME_DIAGRAM}}" in text or re.search(r"<br\s*/?>", text, re.IGNORECASE):
        fail("source contains an unresolved placeholder or HTML-only layout markup")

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
        if direction == "设备端 -> 上位机" and payload_len < 2:
            fail(f"line {line_no}: response omits result:u16")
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
    if any(len(items) != 1 for items in requests.values()) or any(len(items) != 1 for items in responses.values()):
        fail("duplicate request/response correlation tuple in examples")
    for key in responses:
        if key not in requests:
            fail(f"response without request: {key}")
    intentionally_unanswered = {(0x100F, 0x20, 1)}
    unmatched = set(requests) - set(responses)
    if unmatched != intentionally_unanswered:
        fail(f"unexpected request/response mismatch: {unmatched}")
    for key, response_list in responses.items():
        request = requests[key][0]["packet"]
        response = response_list[0]["packet"]
        if request[4:8] != response[4:8]:
            fail(f"sequence/command/axis echo mismatch for {key}")

    if not COMMANDS.issubset({frame["command"] for frame in frames}):
        fail(f"missing command examples: {COMMANDS - {frame['command'] for frame in frames}}")
    response_packets = [frame["packet"] for frame in frames if frame["direction"] == "设备端 -> 上位机"]
    if not any(packet[6] == 0x01 and packet[7] == 0 and packet[8:10] == b"!\x00" for packet in response_packets):
        fail("GET_DEVICE_INFO all-axis response must have payload length 33")
    if not any(packet[6] == 0x40 and packet[8:10] == b"(\x00" for packet in response_packets):
        fail("GET_STATUS payload must be 40 bytes: result:u16 plus a 38-byte status block")
    partial = [packet for packet in response_packets if packet[6] == 0x31]
    if not partial or partial[0][10:18] != bytes.fromhex("0D 00 00 00 00 00 07 00"):
        fail("STOP_ALL partial-result example is inconsistent")
    if not any(packet[6] == 0x21 and packet[7] == 1 and packet[10:12] == bytes.fromhex("08 00") for packet in response_packets):
        fail("zero absolute-position RANGE example is missing")
    if not any(packet[6] == 0x30 and packet[7] == 3 and packet[10:12] == bytes.fromhex("07 00") for packet in response_packets):
        fail("axis-3 NOT_SUPPORTED stop example is missing")
    request_packets = [frame["packet"] for group in requests.values() for frame in group]
    if not any(packet[6] == 0x20 and packet[10:18] == bytes.fromhex("00 7D 00 00 00 00 00 00") for packet in request_packets):
        fail("signed i64 relative-position little-endian example is missing")
    if not any(packet[6] == 0x21 and packet[10:18] == bytes.fromhex("A0 86 01 00 00 00 00 00") for packet in request_packets):
        fail("signed i64 absolute-position little-endian example is missing")

    required_phrases = [
        "115200 8N1", "19200 8N1", "不是硬件急停",
        "自动重发可能造成同一位移执行两次", "待实机确认",
        "TARGET_REACHED", "CRC-16/MODBUS", "上位机 -> 设备端",
        "result:u16 LE", "状态块首字节开始计算，不包含",
    ]
    for phrase in required_phrases:
        if phrase not in text:
            fail(f"missing required protocol/safety phrase: {phrase}")
    for char in "\u2010\u2011\u2012\u2013\u2014\u2015\u2212\ufffd":
        if char in text:
            fail(f"non-ASCII dash or replacement glyph found: U+{ord(char):04X}")

    print(f"Validated {len(frames)} complete example frames: {len(requests)} requests, {len(responses)} responses.")
    print("CRC, frame lengths, little-endian fields, command payload contracts, response matching and safety examples: PASS")
    print("Markdown structure, response lengths, scope and UTF-8 text checks: PASS")


if __name__ == "__main__":
    main()
