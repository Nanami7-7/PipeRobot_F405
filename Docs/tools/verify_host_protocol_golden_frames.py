from __future__ import annotations

import re
import sys
import zlib
from pathlib import Path

DOC = Path(__file__).resolve().parents[1] / "上位机协议" / "主机控制与诊断协议.md"
HEADER = Path(__file__).resolve().parents[2] / "Core" / "BSP" / "Host" / "host_protocol.h"
FRAME_RE = re.compile(r"A5 5A(?:\s+[0-9A-Fa-f]{2})+")
CODE_BLOCK_RE = re.compile(r"```(?:text|hex)?\s*\n(.*?)```", re.DOTALL | re.IGNORECASE)


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def extract_frames(text: str) -> list[tuple[int, bytes, str]]:
    frames: list[tuple[int, bytes, str]] = []
    for block in CODE_BLOCK_RE.finditer(text):
        for match in FRAME_RE.finditer(block.group(1)):
            raw = match.group(0)
            frames.append((block.start(1) + match.start(), bytes.fromhex(raw), raw))
    return frames


def main() -> int:
    text = DOC.read_text(encoding="utf-8")
    frames = extract_frames(text)
    errors: list[str] = []
    if not frames:
        errors.append("no golden frames found in fenced protocol examples")

    for index, (offset, frame, raw) in enumerate(frames, 1):
        label = f"frame {index} at document offset {offset}: {raw}"
        if len(frame) < 12:
            errors.append(f"{label}: shorter than fixed frame overhead")
            continue
        if frame[:2] != bytes((0xA5, 0x5A)):
            errors.append(f"{label}: invalid sync header")
        payload_length = int.from_bytes(frame[8:10], "little")
        expected_length = 12 + payload_length
        if len(frame) != expected_length:
            errors.append(
                f"{label}: payload length={payload_length} requires "
                f"{expected_length} bytes, got {len(frame)}"
            )
            continue
        expected_crc = crc16_modbus(frame[2:-2])
        actual_crc = int.from_bytes(frame[-2:], "little")
        if actual_crc != expected_crc:
            errors.append(
                f"{label}: CRC mismatch, expected {expected_crc:04X} "
                f"(little-endian {expected_crc & 0xFF:02X} "
                f"{expected_crc >> 8:02X}), got {actual_crc:04X}"
            )


    diagnostic_frames = []
    diagnostic_groups: dict[tuple[int, int, int], dict[int, bytes]] = {}
    get_requests = []
    clear_transfer_requests = []
    for _, frame, raw in frames:
        frame_type = frame[3]
        command = frame[6]
        payload_length = int.from_bytes(frame[8:10], "little")
        payload = frame[10:10 + payload_length]
        label = f"semantic frame: {raw}"
        if frame_type == 0x83:
            diagnostic_frames.append(frame)
            if command != 0 or frame[7] != 0:
                errors.append(f"{label}: diagnostic frame must use command=0 and axis=0")
            if len(payload) < 10:
                errors.append(f"{label}: diagnostic payload shorter than 10-byte fragment header")
                continue
            diag_version, flags = payload[0], payload[1]
            stream_id = int.from_bytes(payload[2:4], "little")
            fragment_index = int.from_bytes(payload[4:6], "little")
            fragment_count = int.from_bytes(payload[6:8], "little")
            record_kind, data_length = payload[8], payload[9]
            if diag_version != 1:
                errors.append(f"{label}: diag_version must be 1")
            if flags & ~0x0B:
                errors.append(f"{label}: reserved diagnostic flags are set: 0x{flags:02X}")
            if stream_id == 0:
                errors.append(f"{label}: stream_id must be non-zero")
            if fragment_count == 0 or fragment_index >= fragment_count:
                errors.append(f"{label}: invalid fragment index/count")
            if record_kind != 0x02:
                errors.append(f"{label}: record_kind must be 0x02")
            if data_length > 54:
                errors.append(f"{label}: data_length exceeds 54")
            if len(payload) != 10 + data_length:
                errors.append(f"{label}: payload length does not equal 10 + data_length")
            if bool(flags & 0x01) != (fragment_index == 0):
                errors.append(f"{label}: FIRST flag does not match fragment_index")
            if bool(flags & 0x02) != (fragment_index + 1 == fragment_count):
                errors.append(f"{label}: LAST flag does not match fragment_count")

            # Reassemble complete Schema 2 records instead of validating only
            # a single fragment. This keeps the golden-frame check independent
            # of the transport fragmentation boundary.
            if (
                diag_version == 1
                and stream_id != 0
                and fragment_count > 0
                and fragment_index < fragment_count
                and record_kind == 0x02
                and data_length <= 54
                and len(payload) == 10 + data_length
            ):
                key = (stream_id, fragment_count, record_kind)
                diagnostic_groups.setdefault(key, {})[fragment_index] = payload[10:10 + data_length]
        elif frame_type == 0x01 and command == 0x80:
            get_requests.append(frame)
            if payload != bytes((0x02, 0x00)):
                errors.append(f"{label}: GET must use record_kind=0x02 and scope=0x00")
        elif frame_type == 0x01 and command == 0x82 and len(payload) == 3 and payload[2] == 0:
            clear_transfer_requests.append(frame)
            if int.from_bytes(payload[:2], "little") == 0:
                errors.append(f"{label}: CLEAR_TRANSFER stream_id must be non-zero")

    for (stream_id, fragment_count, record_kind), parts in diagnostic_groups.items():
        group_label = f"diagnostic stream {stream_id}"
        expected_indices = set(range(fragment_count))
        if set(parts) != expected_indices:
            errors.append(f"{group_label}: fragments are not complete and contiguous")
            continue
        data = b"".join(parts[index] for index in range(fragment_count))
        if len(data) < 154:
            errors.append(f"{group_label}: Schema 2 data is shorter than 154 bytes")
            continue
        if data[4] != 4:
            errors.append(f"{group_label}: Schema 2 axis_count must be 4")
        axis4 = data[104:128]
        if len(axis4) != 24:
            errors.append(f"{group_label}: axis-4 history snapshot must occupy 104..127")
        else:
            valid_fields = int.from_bytes(axis4[0:4], "little")
            if valid_fields & ~0x0F:
                errors.append(f"{group_label}: axis-4 history has reserved valid_fields bits set")
            # The fixed 24-byte history layout contains no actual-RPM field;
            # offsets 12..15 are voltage_mV, not a reserved RPM slot.
        motion_count = data[140]
        if motion_count > 2:
            errors.append(f"{group_label}: motion_count exceeds 2")
            continue
        event_count_offset = 141 + 36 * motion_count
        if event_count_offset >= len(data):
            errors.append(f"{group_label}: event_count offset is outside Schema 2 data")
            continue
        event_count = data[event_count_offset]
        if event_count > 8:
            errors.append(f"{group_label}: event_count exceeds 8")
            continue
        expected_length = 154 + 36 * motion_count + 20 * event_count
        if len(data) != expected_length:
            errors.append(
                f"{group_label}: expected Schema 2 length {expected_length}, got {len(data)}"
            )
            continue
        trailer = data[-12:]
        magic = int.from_bytes(trailer[0:4], "little")
        schema = int.from_bytes(trailer[4:6], "little")
        total_length = int.from_bytes(trailer[6:8], "little")
        expected_crc = zlib.crc32(data[:-12]) & 0xFFFFFFFF
        actual_crc = int.from_bytes(trailer[8:12], "little")
        if magic != 0x44494147 or schema != 2:
            errors.append(f"{group_label}: invalid Schema 2 trailer magic/schema")
        if total_length != len(data):
            errors.append(f"{group_label}: Schema 2 trailer total_length mismatch")
        if actual_crc != expected_crc:
            errors.append(f"{group_label}: Schema 2 CRC-32/IEEE mismatch")
    if not diagnostic_frames:
        errors.append("missing type=0x83 diagnostic golden frame")
    if not get_requests:
        errors.append("missing GET_REBOOT_DIAGNOSTIC request golden frame")
    if not clear_transfer_requests:
        errors.append("missing CLEAR_TRANSFER request golden frame")

    # Keep the safety-sensitive result-code example tied to the frozen header.
    if "HOST_PROTOCOL_RESULT_NOT_CONFIGURED = 0x0014" not in HEADER.read_text(encoding="utf-8"):
        errors.append("host_protocol.h no longer declares NOT_CONFIGURED as 0x0014")
    if not any(
        len(frame) >= 14
        and frame[6] == 0x73
        and frame[3] == 0x81
        and frame[10:12] == bytes((0x14, 0x00))
        for _, frame, _ in frames
    ):
        errors.append("missing corrected CAMERA_LIGHT_SET NOT_CONFIGURED golden response")

    if errors:
        print("host protocol golden frames: FAIL")
        for error in errors:
            print(f"- {error}")
        return 1
    print(f"host protocol golden frames: PASS ({len(frames)} frames, CRC-16/MODBUS)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
