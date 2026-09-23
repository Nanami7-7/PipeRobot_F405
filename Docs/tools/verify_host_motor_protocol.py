from pathlib import Path
import re
import struct
import sys

from pypdf import PdfReader
import pdfplumber

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "Docs" / "上位机电机控制通信协议_V1.0.md"
PDF = ROOT / "output" / "pdf" / "上位机电机控制通信协议规范_V1.0.pdf"
FRAME_LINE = re.compile(r"^(PC -> MCU|MCU -> PC):\s*((?:[0-9A-Fa-f]{2}\s*)+)$")


def crc16_modbus(data: bytes) -> int:
    value = 0xFFFF
    for octet in data:
        value ^= octet
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def fail(message):
    raise AssertionError(message)


def main():
    text = SOURCE.read_text(encoding="utf-8-sig")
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
        expected_type = 1 if direction == "PC -> MCU" else 0x81
        if packet[3] != expected_type:
            fail(f"line {line_no}: type does not match direction")
        frames.append({
            "line": line_no, "direction": direction, "packet": packet,
            "seq": int.from_bytes(packet[4:6], "little"),
            "command": packet[6], "axis": packet[7], "payload_len": payload_len,
        })

    requests = {}
    responses = {}
    for frame in frames:
        key = (frame["seq"], frame["command"], frame["axis"])
        target = requests if frame["direction"] == "PC -> MCU" else responses
        target.setdefault(key, []).append(frame)
    if any(len(v) != 1 for v in requests.values()) or any(len(v) != 1 for v in responses.values()):
        fail("duplicate request/response correlation tuple in examples")
    for key, resp_list in responses.items():
        if key not in requests:
            fail(f"response without request: {key}")
    intentionally_lost = {(0x100F, 0x20, 1)}
    unmatched = set(requests) - set(responses)
    if unmatched != intentionally_lost:
        fail(f"unexpected request/response mismatch: {unmatched}")
    for key, resp_list in responses.items():
        req = requests[key][0]["packet"]
        resp = resp_list[0]["packet"]
        if (req[4:8] != resp[4:8]):
            fail(f"response echo mismatch for {key}")

    command_set = {item["command"] for item in frames}
    required_commands = {0x01, 0x10, 0x11, 0x20, 0x21, 0x22, 0x30, 0x31, 0x40}
    if not required_commands.issubset(command_set):
        fail(f"missing command examples: {required_commands - command_set}")
    response_packets = [f["packet"] for f in frames if f["direction"] == "MCU -> PC"]
    if not any(p[6] == 0x01 and p[7] == 0 and p[8:10] == b"!\x00" for p in response_packets):
        fail("GET_DEVICE_INFO all-axis response must have payload length 33")
    if not any(p[6] == 0x40 and p[8:10] == b"(\x00" for p in response_packets):
        fail("GET_STATUS response must have payload length 40")
    partial = [p for p in response_packets if p[6] == 0x31]
    if not partial or partial[0][10:18] != bytes.fromhex("0D 00 00 00 00 00 07 00"):
        fail("STOP_ALL partial result example is inconsistent")
    if not any(p[6] == 0x21 and p[7] == 1 and p[10:12] == bytes.fromhex("08 00") for p in response_packets):
        fail("zero absolute-position RANGE example missing")
    if not any(p[6] == 0x30 and p[7] == 3 and p[10:12] == bytes.fromhex("07 00") for p in response_packets):
        fail("axis-3 NOT_SUPPORTED stop example missing")

    required_phrases = ["115200 8N1", "19200, 8N1", "不是硬件急停", "自动重发可能造成同一位移执行两次", "待实机确认", "TARGET_REACHED", "CRC-16/MODBUS"]
    for phrase in required_phrases:
        if phrase not in text:
            fail(f"missing required safety/transport phrase: {phrase}")
    for char in "\u2010\u2011\u2012\u2013\u2014\u2015\u2212\ufffd":
        if char in text:
            fail(f"non-ASCII dash or replacement glyph found: U+{ord(char):04X}")

    if not PDF.exists():
        fail("PDF output missing")
    reader = PdfReader(str(PDF))
    if len(reader.pages) < 12:
        fail(f"PDF unexpectedly short: {len(reader.pages)} pages")
    extracted = "\n".join(page.extract_text() or "" for page in reader.pages)
    if "\ufffd" in extracted:
        fail("PDF text extraction contains replacement glyph")
    for phrase in ("帧格式与校验", "功能命令规范", "GET_DEVICE_INFO", "STOP_ALL", "状态字段与有效性", "台架验证清单"):
        if phrase not in extracted:
            fail(f"PDF text missing: {phrase}")
    with pdfplumber.open(str(PDF)) as pdf:
        if len(pdf.pages) != len(reader.pages):
            fail("pdfplumber/pypdf page counts differ")
        short_pages = [i + 1 for i, page in enumerate(pdf.pages) if len((page.extract_text() or "").strip()) < 60]
        if short_pages:
            fail(f"suspiciously sparse PDF pages: {short_pages}")

    print(f"Validated {len(frames)} complete example frames: {len(requests)} requests, {len(responses)} responses.")
    print(f"CRC-16/MODBUS, frame lengths, endian fields, request/response echoes and selected semantics: PASS")
    print(f"PDF pages: {len(reader.pages)}; extracted chars: {len(extracted)}; required sections: PASS")
    print(f"Source encoding and ASCII dash / replacement-glyph checks: PASS")


if __name__ == "__main__":
    main()