"""校验《上位机设计.md》中的上位机电机协议示例。

脚本只验证文档定义的主机帧格式、CRC、字段长度、命令约束以及示例
请求/响应关系，不实现 MCU 或上位机通信程序。文档是协议唯一来源；
本脚本只做一致性检查，不能替代固件和实机验证。
"""

from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "Docs" / "上位机设计.md"

RESULT_COMMAND_CANCELLED = 0x0012

COMMANDS = {
    0x01: "GET_DEVICE_INFO",
    0x02: "HEARTBEAT",
    0x03: "CLEAR_WATCHDOG",
    0x10: "ENABLE",
    0x11: "DISABLE",
    0x20: "MOVE_RELATIVE",
    0x21: "MOVE_ABSOLUTE",
    0x22: "SET_VELOCITY",
    0x30: "STOP",
    0x31: "STOP_ALL",
    0x40: "GET_STATUS",
    0x50: "GET_MODE",
    0x51: "SET_MODE",
    0x75: "SET_DC_OUTPUT",
    0x76: "SET_VEHICLE",
    0x77: "STOP_VEHICLE",
    0x78: "GET_VEHICLE_STATUS",
    0x79: "CLEAR_VEHICLE_FAULT",
}

REQUEST_LENGTHS = {
    0x01: 0,
    0x02: 0,
    0x03: 0,
    0x10: 0,
    0x11: 0,
    0x20: 8,
    0x21: 8,
    0x22: 4,
    0x30: 0,
    0x31: 0,
    0x40: 0,
    0x50: 0,
    0x51: 1,
    0x75: 3, 0x76: 3, 0x77: 0, 0x78: 0, 0x79: 0,
}

# 文档中的真实示例行全部使用两位十六进制字节；占位字段不会被识别。
HEX_BYTE = re.compile(r"(?<![0-9A-Fa-f])([0-9A-Fa-f]{2})(?![0-9A-Fa-f])")
FRAME_MARKER = re.compile(r"A5\s+5A", re.IGNORECASE)


def fail(message: str) -> None:
    raise AssertionError(message)


def crc16_modbus(data: bytes) -> int:
    """计算 CRC-16/MODBUS，返回发送前的 16 位数值。"""
    value = 0xFFFF
    for octet in data:
        value ^= octet
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def u16(data: bytes) -> int:
    return int.from_bytes(data, "little", signed=False)




def i64(data: bytes) -> int:
    return int.from_bytes(data, "little", signed=True)


def extract_frame_from_line(line: str, line_no: int):
    """从文档一行中提取一帧真实字节。

    说明性的 ``A5 5A`` 行可能没有足够的真实字节，因此会被忽略。
    对于真实帧，严格按长度字段截取，并拒绝长度字段之后仍残留的
    十六进制字节，避免示例悄悄包含多余数据。
    """
    marker = FRAME_MARKER.search(line)
    if marker is None:
        return None

    tail = line[marker.end():]
    values = [int(match.group(1), 16) for match in HEX_BYTE.finditer(tail)]
    # version/type/sequence/command/axis/payload_length + CRC 至少 10 字节。
    if len(values) < 10:
        return None

    payload_length = values[6] | (values[7] << 8)
    expected_tail_length = 8 + payload_length + 2
    if len(values) < expected_tail_length:
        return None
    if len(values) > expected_tail_length:
        fail(
            f"line {line_no}: frame contains extra hexadecimal bytes after "
            f"the declared frame length"
        )

    packet = bytes([0xA5, 0x5A, *values])
    return {
        "line": line_no,
        "packet": packet,
        "payload_len": payload_length,
        "type": packet[3],
        "seq": u16(packet[4:6]),
        "command": packet[6],
        "axis": packet[7],
    }


def validate_packet(frame) -> None:
    packet = frame["packet"]
    line_no = frame["line"]
    payload_length = frame["payload_len"]

    if len(packet) < 12:
        fail(f"line {line_no}: frame shorter than minimum")
    if packet[:2] != b"\xA5\x5A":
        fail(f"line {line_no}: invalid frame header")
    if packet[2] != 0x01:
        fail(f"line {line_no}: protocol version must be 0x01")
    if payload_length > 64:
        fail(f"line {line_no}: payload exceeds 64 bytes")
    if len(packet) != 12 + payload_length:
        fail(f"line {line_no}: declared length does not match frame bytes")
    if crc16_modbus(packet[2:-2]) != u16(packet[-2:]):
        fail(f"line {line_no}: CRC-16/MODBUS mismatch")
    if frame["type"] not in (0x01, 0x81, 0x82):
        fail(f"line {line_no}: unsupported frame type 0x{frame['type']:02X}")
    if frame["command"] not in COMMANDS:
        fail(
            f"line {line_no}: command 0x{frame['command']:02X} is not in V1"
        )


def validate_axis(frame) -> None:
    command = frame["command"]
    axis = frame["axis"]
    line_no = frame["line"]

    if command in (0x02, 0x03, 0x31, 0x76, 0x77, 0x78, 0x79):
        if axis != 0:
            fail(f"line {line_no}: command 0x{command:02X} requires axis 0")
    elif command == 0x75:
        if axis != 4:
            fail(f"line {line_no}: SET_DC_OUTPUT requires axis 4")
    elif command == 0x01:
        if axis > 4:
            fail(f"line {line_no}: GET_DEVICE_INFO axis must be 0..4")
    elif command in (0x10, 0x11, 0x22, 0x30):
        if axis not in (1, 2, 3, 4):
            fail(f"line {line_no}: command 0x{command:02X} requires axis 1..4")
    elif command in (0x20, 0x21, 0x40):
        if axis not in (1, 2, 3):
            fail(f"line {line_no}: command 0x{command:02X} requires axis 1..3")
    elif command in (0x50, 0x51):
        # 轴 3 允许进入协议，以便设备明确返回 NOT_SUPPORTED；不会访问 0x6007。
        allowed = (1, 2, 3)
        if axis not in allowed:
            fail(f"line {line_no}: command 0x{command:02X} requires a PMC006B6 axis")


def validate_request_shape(frame) -> None:
    if frame["type"] != 0x01:
        return

    command = frame["command"]
    payload = frame["packet"][10:-2]
    line_no = frame["line"]
    expected = REQUEST_LENGTHS[command]
    if len(payload) != expected:
        fail(
            f"line {line_no}: {COMMANDS[command]} request payload must be "
            f"{expected} bytes, got {len(payload)}"
        )
    validate_axis(frame)

    if command in (0x75, 0x76):
        modes = (1, 2, 3) if command == 0x75 else (1, 2)
        duty = u16(payload[1:3])
        if payload[0] not in modes or duty > 1000 or (payload[0] == 3 and duty):
            fail(f"line {line_no}: invalid PWM mode/duty")
    if command == 0x02 and payload:
        fail(f"line {line_no}: HEARTBEAT payload must be empty")
    if command in (0x20, 0x21) and len(payload) != 8:
        fail(f"line {line_no}: position command must carry one i64 LE")
    if command == 0x22 and len(payload) != 4:
        fail(f"line {line_no}: SET_VELOCITY must carry one i32 LE")
    if command == 0x51 and payload[0] not in (0x00, 0x01, 0x04, 0x05):
        fail(f"line {line_no}: SET_MODE contains an invalid mode value")


def validate_response_shape(frame) -> None:
    if frame["type"] == 0x01:
        return

    command = frame["command"]
    payload = frame["packet"][10:-2]
    line_no = frame["line"]

    # 周期状态上报按轴号和 payload 长度分流；不能先套用普通请求的轴约束。
    if frame["type"] == 0x82:
        if command != 0x40 or frame["axis"] not in (1, 2, 3, 4):
            fail(f"line {line_no}: type=82 is only a per-axis status report for axis 1..4")
        if frame["axis"] in (1, 2, 3):
            if len(payload) != 40:
                fail(f"line {line_no}: axes 1..3 type=82 status payload must be 40 bytes")
            return
        if len(payload) != 28:
            fail(f"line {line_no}: axis-4 type=82 status payload must be 28 bytes")
        mode, duty = payload[24], u16(payload[25:27])
        if payload[27] or mode > 3 or duty > 1000 or (mode in (0, 3) and duty):
            fail(f"line {line_no}: invalid axis-4 PWM output")
        if u16(payload[:2]) != 0 and any(payload[2:]):
            fail(f"line {line_no}: failed axis-4 status must clear all fields")
        valid_fields = u16(payload[2:4])
        state_flags = u16(payload[6:8])
        if valid_fields & ~0x000D:
            fail(f"line {line_no}: axis-4 status has reserved valid_fields bits set")
        if state_flags & ~0x001F:
            fail(f"line {line_no}: axis-4 status has reserved state_flags bits set")
        if payload[8:16] != bytes(8):
            fail(f"line {line_no}: axis-4 reserved_0 must be zero; it is not actual RPM")
        if u16(payload[:2]) != 0 and (valid_fields != 0 or u16(payload[4:6]) != 0):
            fail(f"line {line_no}: failed axis-4 status must clear valid_fields/state_valid")
        return

    validate_axis(frame)

    # type=81：所有响应至少带 result:u16 LE。
    if len(payload) < 2:
        fail(f"line {line_no}: command response must contain result:u16 LE")

    result = u16(payload[:2])
    if command == 0x01:
        if result == 0:
            if len(payload) < 3:
                fail(f"line {line_no}: successful device-info response lacks count")
            count = payload[2]
            if len(payload) != 3 + count * 4:
                fail(
                    f"line {line_no}: device-info record length does not match count"
                )
        elif len(payload) != 2:
            fail(f"line {line_no}: failed device-info response must contain result only")
    elif command == 0x31:
        if result == RESULT_COMMAND_CANCELLED:
            if len(payload) != 2:
                fail(f"line {line_no}: cancelled STOP_ALL response must contain result only")
        elif len(payload) not in (10, 12):
            fail(
                f"line {line_no}: executed STOP_ALL response must contain "
                "12-byte results (overall + axes 1..4 + vehicle)"
            )
    elif command == 0x78:
        if result == 0:
            if len(payload) != 9 or payload[2] not in (1, 2) or u16(payload[3:5]) > 1000 or u16(payload[5:7]) > 1000 or payload[7] > 3 or payload[8] & ~3:
                fail(f"line {line_no}: invalid vehicle status")
        elif len(payload) != 2:
            fail(f"line {line_no}: failed vehicle status contains result only")
    elif command == 0x40:
        if result == 0:
            if len(payload) != 40:
                fail(f"line {line_no}: successful GET_STATUS response payload must be 40 bytes")
        elif len(payload) != 2:
            fail(f"line {line_no}: failed or cancelled GET_STATUS response must contain result only")
    elif command in (0x50, 0x51):
        if result == 0:
            if len(payload) != 3:
                fail(f"line {line_no}: successful {COMMANDS[command]} response must contain result and mode")
            if payload[2] not in (0x00, 0x01, 0x04, 0x05):
                fail(f"line {line_no}: {COMMANDS[command]} returned an invalid mode value")
        elif len(payload) != 2:
            fail(f"line {line_no}: failed {COMMANDS[command]} response must contain result only")
    elif len(payload) != 2:
        fail(
            f"line {line_no}: {COMMANDS[command]} response must contain result only"
        )


def parse_frames(text: str):
    frames = []
    for line_no, line in enumerate(text.splitlines(), 1):
        frame = extract_frame_from_line(line, line_no)
        if frame is not None:
            validate_packet(frame)
            if frame["type"] == 0x01:
                validate_request_shape(frame)
            else:
                validate_response_shape(frame)
            frames.append(frame)
    return frames


def find_frame(frames, *, frame_type=None, command=None, axis=None, payload=None):
    for frame in frames:
        if frame_type is not None and frame["type"] != frame_type:
            continue
        if command is not None and frame["command"] != command:
            continue
        if axis is not None and frame["axis"] != axis:
            continue
        if payload is not None and frame["packet"][10:-2] != payload:
            continue
        return frame
    return None


def require_frame(frames, description: str, **kwargs):
    frame = find_frame(frames, **kwargs)
    if frame is None:
        fail(f"missing required example: {description}")
    return frame


def validate_cancellation_result_code(frames) -> None:
    # COMMAND_CANCELLED 是稳定的协议码；如果文档出现该结果，必须使用 0x0012。
    for frame in frames:
        if frame["type"] != 0x81:
            continue
        payload = frame["packet"][10:-2]
        if len(payload) >= 2 and u16(payload[:2]) == RESULT_COMMAND_CANCELLED:
            if frame["command"] not in (0x20, 0x21, 0x22, 0x30, 0x31, 0x50, 0x51, 0x75, 0x76, 0x77, 0x78, 0x79):
                fail(
                    f"line {frame['line']}: COMMAND_CANCELLED used for an unsupported command"
                )


def validate_pairs(frames) -> None:
    requests = {}
    responses = {}
    status_reports = []

    for frame in frames:
        key = (frame["seq"], frame["command"], frame["axis"])
        if frame["type"] == 0x01:
            if key in requests:
                fail(f"duplicate request key {key} (line {frame['line']})")
            requests[key] = frame
        elif frame["type"] == 0x81:
            if key in responses:
                fail(f"duplicate response key {key} (line {frame['line']})")
            responses[key] = frame
        else:
            status_reports.append(frame)

    heartbeat_keys = {
        key for key, frame in requests.items() if frame["command"] == 0x02
    }
    unanswered = set(requests) - set(responses)
    if unanswered != heartbeat_keys:
        fail(
            "every request except HEARTBEAT must have a documented response; "
            f"unmatched={sorted(unanswered)} heartbeat={sorted(heartbeat_keys)}"
        )

    for key, response in responses.items():
        request = requests.get(key)
        if request is None:
            fail(f"response has no matching request key {key}")
        if response["command"] != request["command"] or response["axis"] != request["axis"]:
            fail(f"response command/axis does not echo request at line {response['line']}")

    if not status_reports:
        fail("missing type=82 periodic status report")


def validate_status_payload_examples(frames) -> None:
    # Axes 1..3 use the 40-byte status layout; axis 4 uses the 28-byte no-RPM active layout.
    # 失败/取消的普通 GET_STATUS 响应只有 result:u16，不带状态字段。
    status_frames = [
        frame for frame in frames if frame["command"] == 0x40 and frame["type"] in (0x81, 0x82)
    ]
    if not status_frames:
        fail("missing status response/report examples")
    for frame in status_frames:
        payload = frame["packet"][10:-2]
        if frame["type"] == 0x81 and u16(payload[:2]) != 0:
            if len(payload) != 2:
                fail(f"line {frame['line']}: failed GET_STATUS must contain result only")
            continue
        if frame["type"] == 0x82 and frame["axis"] == 4:
            if len(payload) != 28 or payload[8:16] != bytes(8):
                fail(f"line {frame['line']}: axis-4 status must be 28 bytes with zero reserved_0")
            if u16(payload[2:4]) & ~0x000D or u16(payload[6:8]) & ~0x001F:
                fail(f"line {frame['line']}: axis-4 status reserved bits are set")
            continue
        if len(payload) != 40:
            fail(f"line {frame['line']}: successful status payload is not 40 bytes")
        if len(payload[8:12]) != 4 or len(payload[12:20]) != 8:
            fail(f"line {frame['line']}: status field offsets are inconsistent")

    watchdog = require_frame(
        frames,
        "watchdog-latched status report",
        frame_type=0x82,
        command=0x40,
        payload=bytes.fromhex(
            "00 00 00 00 3F 00 20 00"
            "00 00 00 00"
            "00 00 00 00 00 00 00 00"
            "00 00 00 00 00 00 00 00"
            "00 00 00 00"
            "00 00 00 00"
            "00 00 00 00"
        ),
    )
    payload = watchdog["packet"][10:-2]
    if not (u16(payload[4:6]) & (1 << 5)):
        fail("watchdog status example must mark state_valid bit5")
    if not (u16(payload[6:8]) & (1 << 5)):
        fail("watchdog status example must set state_flags bit5")


def validate_semantic_examples(frames) -> None:
    request_frames = [frame for frame in frames if frame["type"] == 0x01]
    response_frames = [frame for frame in frames if frame["type"] == 0x81]

    require_frame(
        response_frames,
        "successful all-axis GET_DEVICE_INFO response",
        command=0x01,
        axis=0,
        payload=bytes.fromhex(
            "00 00 04"
            "01 01 01 01"
            "02 01 01 01"
            "03 02 02 02"
            "04 03 00 03"
        ),
    )
    require_frame(response_frames, "successful GET_STATUS response", command=0x40, payload=None)
    require_frame(
        response_frames,
        "four-axis STOP_ALL all-success response",
        command=0x31,
        payload=bytes(12),
    )
    require_frame(
        response_frames,
        "STOP_ALL partial-result response",
        command=0x31,
        payload=bytes.fromhex("0D 00 00 00 00 00 0A 00 00 00 00 00"),
    )
    require_frame(
        response_frames,
        "axis-1 zero absolute-position RANGE response",
        command=0x21,
        axis=1,
        payload=bytes.fromhex("08 00"),
    )
    require_frame(
        response_frames,
        "axis-3 best-effort STOP response",
        command=0x30,
        axis=3,
        payload=bytes.fromhex("00 00"),
    )
    require_frame(
        response_frames,
        "WATCHDOG_NOT_READY response",
        command=0x03,
        payload=bytes.fromhex("10 00"),
    )
    require_frame(
        response_frames,
        "CLEAR_WATCHDOG success response",
        command=0x03,
        payload=bytes.fromhex("00 00"),
    )

    negative_relative = None
    for frame in request_frames:
        if frame["command"] == 0x20 and i64(frame["packet"][10:-2]) < 0:
            negative_relative = frame
            break
    if negative_relative is None:
        fail("missing a signed negative MOVE_RELATIVE example")
    if not any(frame["command"] == 0x20 and frame["axis"] == 1 for frame in request_frames):
        fail("missing axis-1 MOVE_RELATIVE example")
    require_frame(
        request_frames,
        "axis-3 absolute position zero request",
        command=0x21,
        axis=3,
        payload=bytes(8),
    )
    require_frame(
        request_frames,
        "axis-3 integer r/min SET_VELOCITY example",
        command=0x22,
        axis=3,
        payload=bytes.fromhex("B0 04 00 00"),
    )
    for command, axis, payload in (
        (0x75, 4, bytes.fromhex("01 F4 01")),
        (0x76, 0, bytes.fromhex("01 2C 01")),
        (0x77, 0, b""), (0x78, 0, b""), (0x79, 0, b""),
    ):
        require_frame(request_frames, f"PWM/vehicle command {command:02X}",
                      command=command, axis=axis, payload=payload)
        require_frame(response_frames, f"PWM/vehicle response {command:02X}",
                      command=command, axis=axis, payload=None)
    require_frame(frames, "axis-4 28-byte PWM status report", frame_type=0x82,
                  command=0x40, axis=4,
                  payload=bytes.fromhex("00 00 04 00 1F 00 03 00 00 00 00 00 00 00 00 00 C0 5D 00 00 00 00 00 00 01 F4 01 00"))
    require_frame(
        request_frames,
        "HEARTBEAT request",
        command=0x02,
        axis=0,
        payload=b"",
    )
    require_frame(
        request_frames,
        "GET_MODE request",
        command=0x50,
        axis=1,
        payload=b"",
    )
    require_frame(
        response_frames,
        "successful GET_MODE response",
        command=0x50,
        axis=1,
        payload=bytes.fromhex("00 00 00"),
    )
    require_frame(
        request_frames,
        "SET_MODE request",
        command=0x51,
        axis=1,
        payload=bytes.fromhex("04"),
    )
    require_frame(
        response_frames,
        "successful SET_MODE response",
        command=0x51,
        axis=1,
        payload=bytes.fromhex("00 00 04"),
    )
    require_frame(
        response_frames,
        "axis-3 SET_MODE NOT_SUPPORTED response",
        command=0x51,
        axis=3,
        payload=bytes.fromhex("07 00"),
    )


def validate_document_scope(text: str) -> None:
    if "\uFFFD" in text:
        fail("document contains the Unicode replacement character U+FFFD")
    if "SET_DIRECTION" in text or "SET_STATUS_PUSH" in text:
        fail("document contains an obsolete command definition")
    if re.search(r"\b0x23\b|\b0x41\b", text):
        fail("document contains an obsolete command number")
    if "只允许发送非负移动量" in text or "运行中修改方向返回" in text:
        fail("document contains obsolete non-negative/direction semantics")

    required_phrases = (
        "115200 bit/s",
        "8N1",
        "19200 8N1",
        "CRC-16/MODBUS",
        "type=82",
        "默认每 **500 ms**",
        "不是硬件急停",
        "相对运动尤其不能重发",
        "\u53cd\u9988\u6709\u6548\u6027\u5fc5\u987b\u4ee5\u72b6\u6001\u5e27",
        "TARGET_REACHED",
        "写目标速度 `0`",
        "统一使用有符号数",
        "不定义独立方向命令",
        "GET_MODE",
        "SET_MODE",
        "0x6007",
        "effective_mode",
    )
    for phrase in required_phrases:
        if phrase not in text:
            fail(f"missing required protocol/safety phrase: {phrase}")


def main() -> None:
    try:
        text = SOURCE.read_text(encoding="utf-8")
    except UnicodeDecodeError as exc:
        fail(f"document is not valid UTF-8: {exc}")

    if not SOURCE.is_file():
        fail(f"missing protocol source: {SOURCE}")
    validate_document_scope(text)

    frames = parse_frames(text)
    if len(frames) < 30:
        fail(f"too few complete example frames found: {len(frames)}")

    validate_pairs(frames)
    validate_cancellation_result_code(frames)
    validate_status_payload_examples(frames)
    validate_semantic_examples(frames)

    request_count = sum(frame["type"] == 0x01 for frame in frames)
    response_count = sum(frame["type"] == 0x81 for frame in frames)
    status_count = sum(frame["type"] == 0x82 for frame in frames)
    print(
        f"Validated {len(frames)} complete frames: "
        f"{request_count} requests, {response_count} responses, "
        f"{status_count} status reports."
    )
    print("CRC, lengths, byte order, command contracts and request/response pairs: PASS")
    print("Signed movement, 500 ms status push, watchdog and STOP semantics: PASS")
    print("Markdown scope, UTF-8 and obsolete-definition checks: PASS")


if __name__ == "__main__":
    main()
