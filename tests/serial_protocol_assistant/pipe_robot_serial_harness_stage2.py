"""Independent V1 serial-protocol harness for PipeRobot host frames.

This module deliberately does not import the firmware C implementation.  It is
an executable copy of the wire contract used to cross-check a host-tool/app
implementation: A5 5A, version, type, sequence, command, axis, u16 LE
payload length, payload, and CRC16/MODBUS over version through payload.
"""
from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Iterable, List, Optional, Tuple

HEADER = b"\xA5\x5A"
VERSION = 0x01
MAX_PAYLOAD = 64
FIXED_OVERHEAD = 12
MAX_FRAME = FIXED_OVERHEAD + MAX_PAYLOAD

TYPE_REQUEST = 0x01
TYPE_RESPONSE = 0x81
TYPE_STATUS = 0x82
TYPE_DIAGNOSTIC = 0x83

COMMANDS = {
    "GET_DEVICE_INFO": 0x01,
    "HEARTBEAT": 0x02,
    "CLEAR_WATCHDOG": 0x03,
    "ENABLE": 0x10,
    "DISABLE": 0x11,
    "MOVE_RELATIVE": 0x20,
    "MOVE_ABSOLUTE": 0x21,
    "SET_VELOCITY": 0x22,
    "STOP": 0x30,
    "STOP_ALL": 0x31,
    "GET_STATUS": 0x40,
    "GET_MODE": 0x50,
    "SET_MODE": 0x51,
    "AUX_FORWARD": 0x70,
    "AUX_REVERSE": 0x71,
    "AUX_STOP": 0x72,
    "CAMERA_LIGHT_SET": 0x73,
    "GET_AUX_STATUS": 0x74,
    "SET_DC_OUTPUT": 0x75,
    "SET_VEHICLE": 0x76,
    "STOP_VEHICLE": 0x77,
    "GET_VEHICLE_STATUS": 0x78,
    "CLEAR_VEHICLE_FAULT": 0x79,
    "GET_REBOOT_DIAGNOSTIC": 0x80,
    "ACK_REBOOT_DIAGNOSTIC": 0x81,
    "CLEAR_REBOOT_DIAGNOSTIC": 0x82,
}

ACK_NEXT = 0x00
ACK_NACK = 0x01
ACK_COMPLETE = 0x02
ACK_ABORT = 0x03
ALL_FRAGMENTS = 0xFFFF
DIAG_VERSION = 0x01
DIAG_COMMAND = 0x00
DIAG_HEADER_LENGTH = 10
DIAG_DATA_MAX = MAX_PAYLOAD - DIAG_HEADER_LENGTH
DIAG_FLAG_FIRST = 0x01
DIAG_FLAG_LAST = 0x02
DIAG_FLAG_FROM_STORAGE = 0x08
DIAG_RECORD_EVENT = 0x02
ACK_TIMEOUT_MS = 1000
MAX_RETRANSMISSIONS = 3

CLEAR_TRANSFER = 0x00
REQUEST_CLEAR = 0x01
CONFIRM_CLEAR = 0x02
CANCEL_CLEAR = 0x03


class ProtocolError(ValueError):
    """Wire or contract validation error."""


@dataclass(frozen=True)
class Frame:
    frame_type: int
    sequence: int
    command: int
    axis: int
    payload: bytes = b""
    version: int = VERSION

    @property
    def payload_length(self) -> int:
        return len(self.payload)


def crc16_modbus(data: bytes) -> int:
    """CRC-16/MODBUS, reflected polynomial 0xA001, initial value 0xFFFF."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else crc >> 1
    return crc & 0xFFFF


def encode_frame(frame: Frame) -> bytes:
    if frame.version != VERSION:
        raise ProtocolError("unsupported version")
    if not 0 <= frame.sequence <= 0xFFFF:
        raise ProtocolError("sequence out of range")
    if not 0 <= frame.frame_type <= 0xFF or not 0 <= frame.command <= 0xFF:
        raise ProtocolError("header byte out of range")
    if not 0 <= frame.axis <= 0xFF:
        raise ProtocolError("axis out of range")
    if len(frame.payload) > MAX_PAYLOAD:
        raise ProtocolError("payload too large")
    body = struct.pack(
        "<BBHBBH", frame.version, frame.frame_type, frame.sequence,
        frame.command, frame.axis, len(frame.payload)
    ) + frame.payload
    return HEADER + body + struct.pack("<H", crc16_modbus(body))


def decode_frame(raw: bytes) -> Frame:
    if len(raw) < FIXED_OVERHEAD:
        raise ProtocolError("incomplete frame")
    if raw[:2] != HEADER:
        raise ProtocolError("invalid header")
    version, frame_type, sequence, command, axis, payload_length = struct.unpack(
        "<BBHBBH", raw[2:10]
    )
    expected = FIXED_OVERHEAD + payload_length
    if payload_length > MAX_PAYLOAD or expected > MAX_FRAME:
        raise ProtocolError("invalid length")
    if len(raw) != expected:
        raise ProtocolError("invalid or incomplete length")
    expected_crc = struct.unpack("<H", raw[-2:])[0]
    actual_crc = crc16_modbus(raw[2:-2])
    if expected_crc != actual_crc:
        raise ProtocolError("crc mismatch")
    if version != VERSION:
        raise ProtocolError("unsupported version")
    return Frame(frame_type, sequence, command, axis, raw[10:-2], version)


def command_contract(command: int) -> Tuple[Tuple[int, ...], int]:
    """Return legal axis values and exact request payload size."""
    c = COMMANDS
    if command == c["GET_DEVICE_INFO"]:
        return (0, 1, 2, 3, 4), 0
    if command in (c["HEARTBEAT"], c["CLEAR_WATCHDOG"], c["STOP_ALL"]):
        return (0,), 0
    if command in (c["ENABLE"], c["DISABLE"], c["STOP"], c["SET_VELOCITY"]):
        return (1, 2, 3, 4), 4 if command == c["SET_VELOCITY"] else 0
    if command == c["SET_VEHICLE"]:
        return (0,), 3
    if command in (c["STOP_VEHICLE"], c["GET_VEHICLE_STATUS"], c["CLEAR_VEHICLE_FAULT"]):
        return (0,), 0
    if command == c["SET_DC_OUTPUT"]:
        return (4,), 3
    if command in (
        c["ENABLE"], c["DISABLE"], c["STOP"], c["GET_STATUS"], c["GET_MODE"],
        c["MOVE_RELATIVE"], c["MOVE_ABSOLUTE"], c["SET_VELOCITY"], c["SET_MODE"],
    ):
        size = 0
        if command in (c["MOVE_RELATIVE"], c["MOVE_ABSOLUTE"]):
            size = 8
        elif command == c["SET_VELOCITY"]:
            size = 4
        elif command == c["SET_MODE"]:
            size = 1
        return (1, 2, 3), size
    if command in (
        c["AUX_FORWARD"], c["AUX_REVERSE"], c["AUX_STOP"], c["GET_AUX_STATUS"]
    ):
        return (0,), 0
    if command == c["CAMERA_LIGHT_SET"]:
        return (0,), 1
    if command == c["GET_REBOOT_DIAGNOSTIC"]:
        return (0,), 2
    if command == c["ACK_REBOOT_DIAGNOSTIC"]:
        return (0,), 5
    if command == c["CLEAR_REBOOT_DIAGNOSTIC"]:
        return (0,), 3
    raise ProtocolError("unknown command")


def validate_request(frame: Frame) -> None:
    if frame.frame_type != TYPE_REQUEST:
        raise ProtocolError("not a request")
    legal_axes, payload_size = command_contract(frame.command)
    if frame.axis not in legal_axes:
        raise ProtocolError("invalid axis")
    if len(frame.payload) != payload_size:
        raise ProtocolError("invalid payload length")


def validate_diagnostic(frame: Frame) -> None:
    if frame.frame_type != TYPE_DIAGNOSTIC:
        raise ProtocolError("not diagnostic")
    if frame.command != DIAG_COMMAND or frame.axis != 0:
        raise ProtocolError("invalid diagnostic routing")
    if len(frame.payload) < DIAG_HEADER_LENGTH:
        raise ProtocolError("diagnostic header truncated")
    version, flags, stream_id, index, count, kind, data_len = struct.unpack(
        "<BBHHHBB", frame.payload[:DIAG_HEADER_LENGTH]
    )
    if version != DIAG_VERSION or not stream_id or not count or index >= count:
        raise ProtocolError("invalid diagnostic identity")
    if flags & ~(DIAG_FLAG_FIRST | DIAG_FLAG_LAST | DIAG_FLAG_FROM_STORAGE):
        raise ProtocolError("invalid diagnostic flags")
    if kind != DIAG_RECORD_EVENT or data_len > DIAG_DATA_MAX:
        raise ProtocolError("invalid diagnostic body")
    if len(frame.payload) != DIAG_HEADER_LENGTH + data_len:
        raise ProtocolError("diagnostic data length mismatch")
    if bool(flags & DIAG_FLAG_FIRST) != (index == 0):
        raise ProtocolError("invalid first flag")
    if bool(flags & DIAG_FLAG_LAST) != (index + 1 == count):
        raise ProtocolError("invalid last flag")


def validate_frame(frame: Frame) -> None:
    if frame.frame_type == TYPE_REQUEST:
        validate_request(frame)
    elif frame.frame_type == TYPE_DIAGNOSTIC:
        validate_diagnostic(frame)
    elif frame.frame_type == TYPE_STATUS:
        if frame.command != COMMANDS["GET_STATUS"] or frame.axis not in (1, 2, 3, 4):
            raise ProtocolError("invalid status routing")
        if len(frame.payload) != (24 if frame.axis == 4 else 40):
            raise ProtocolError("invalid status length")
        if frame.axis == 4:
            result, valid, state, flags, _, reserved, _, _ = struct.unpack("<HHHHIIII", frame.payload)
            if valid & ~0x0D or state & ~0x1F or flags & ~0x1F or reserved or (result and (valid or state)):
                raise ProtocolError("invalid axis-4 status validity/reserved fields")
    elif frame.frame_type == TYPE_RESPONSE:
        if frame.command == COMMANDS["HEARTBEAT"]:
            raise ProtocolError("heartbeat has no ordinary response")
        if len(frame.payload) < 2:
            raise ProtocolError("response result missing")
    else:
        raise ProtocolError("unknown frame type")


def expected_response(command: int) -> bool:
    return command != COMMANDS["HEARTBEAT"]


def pack_i64(value: int) -> bytes:
    if not -(1 << 63) <= value <= (1 << 63) - 1:
        raise ProtocolError("signed int64 out of range")
    return struct.pack("<q", value)


def unpack_i64(payload: bytes) -> int:
    if len(payload) != 8:
        raise ProtocolError("int64 requires exactly 8 bytes")
    return struct.unpack("<q", payload)[0]


class StreamingParser:
    """Incremental parser that resynchronizes after garbage and bad frames."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.invalid_frames = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes) -> List[Frame]:
        self.buffer.extend(data)
        decoded: List[Frame] = []
        while True:
            if not self.buffer:
                break
            header_at = self.buffer.find(HEADER)
            if header_at < 0:
                # Retain a trailing A5 because it may be the first header byte.
                keep = 1 if self.buffer[-1:] == HEADER[:1] else 0
                self.discarded_bytes += len(self.buffer) - keep
                del self.buffer[: len(self.buffer) - keep]
                break
            if header_at:
                self.discarded_bytes += header_at
                del self.buffer[:header_at]
            if len(self.buffer) < 10:
                break
            payload_length = struct.unpack("<H", self.buffer[8:10])[0]
            frame_length = FIXED_OVERHEAD + payload_length
            if payload_length > MAX_PAYLOAD:
                self.invalid_frames += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < frame_length:
                break
            candidate = bytes(self.buffer[:frame_length])
            try:
                frame = decode_frame(candidate)
            except ProtocolError:
                self.invalid_frames += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            del self.buffer[:frame_length]
            decoded.append(frame)
        return decoded


@dataclass(frozen=True)
class DiagnosticAck:
    stream_id: int
    kind: int
    fragment_index: int


def make_diagnostic_frame(stream_id: int, index: int, count: int,
                          data: bytes, sequence: int = 1,
                          from_storage: bool = True) -> Frame:
    if not (1 <= stream_id <= 0xFFFF and 0 <= index < count <= 0xFFFF):
        raise ProtocolError("invalid diagnostic indices")
    if len(data) > DIAG_DATA_MAX:
        raise ProtocolError("diagnostic fragment too large")
    flags = (DIAG_FLAG_FIRST if index == 0 else 0) | (
        DIAG_FLAG_LAST if index + 1 == count else 0
    )
    if from_storage:
        flags |= DIAG_FLAG_FROM_STORAGE
    payload = struct.pack(
        "<BBHHHBB", DIAG_VERSION, flags, stream_id, index, count,
        DIAG_RECORD_EVENT, len(data)
    ) + data
    frame = Frame(TYPE_DIAGNOSTIC, sequence, DIAG_COMMAND, 0, payload)
    validate_diagnostic(frame)
    return frame


class DiagnosticReassembler:
    """Receiver side: validates order and emits cumulative diagnostic ACKs."""

    def __init__(self) -> None:
        self.stream_id: Optional[int] = None
        self.total: Optional[int] = None
        self.expected_index = 0
        self.fragments = {}
        self.complete = False
        self.clear_pending = False

    def accept(self, frame: Frame) -> DiagnosticAck:
        validate_diagnostic(frame)
        _, _, stream_id, index, count, _, data_len = struct.unpack(
            "<BBHHHBB", frame.payload[:DIAG_HEADER_LENGTH]
        )
        data = frame.payload[DIAG_HEADER_LENGTH:]
        if data_len != len(data):
            return DiagnosticAck(stream_id, ACK_NACK, self.expected_index)
        if self.stream_id is None:
            self.stream_id, self.total = stream_id, count
        if stream_id != self.stream_id or count != self.total:
            return DiagnosticAck(self.stream_id or stream_id, ACK_NACK, self.expected_index)
        if index != self.expected_index:
            if index < self.expected_index:
                return DiagnosticAck(stream_id, ACK_NEXT, self.expected_index)
            return DiagnosticAck(stream_id, ACK_NACK, self.expected_index)
        self.fragments[index] = data
        self.expected_index += 1
        if self.expected_index == self.total:
            self.complete = True
            return DiagnosticAck(stream_id, ACK_COMPLETE, ALL_FRAGMENTS)
        return DiagnosticAck(stream_id, ACK_NEXT, self.expected_index)

    def payload(self) -> bytes:
        if not self.complete:
            raise ProtocolError("diagnostic stream incomplete")
        return b"".join(self.fragments[i] for i in range(self.total or 0))

    def clear_transfer(self, stream_id: int) -> None:
        if not self.stream_id or stream_id != self.stream_id:
            raise ProtocolError("wrong stream for transfer clear")
        self.stream_id = None
        self.total = None
        self.expected_index = 0
        self.fragments.clear()
        self.complete = False

    def request_clear(self) -> None:
        if not self.complete:
            raise ProtocolError("cannot request clear before complete")
        self.clear_pending = True

    def confirm_clear(self) -> None:
        if not self.clear_pending:
            raise ProtocolError("clear not pending")
        self.clear_pending = False
        self.clear_transfer(self.stream_id or 0)

    def cancel_clear(self) -> None:
        self.clear_pending = False


class DiagnosticTransferSender:
    """Sender-side timeout/retransmission state machine for 0x83 fragments."""

    def __init__(self, stream_id: int, data: bytes, sequence_start: int = 1) -> None:
        if not 1 <= stream_id <= 0xFFFF:
            raise ProtocolError("invalid stream id")
        self.stream_id = stream_id
        self.data = data
        self.fragments = [data[i:i + DIAG_DATA_MAX]
                          for i in range(0, len(data), DIAG_DATA_MAX)] or [b""]
        self.total = len(self.fragments)
        self.index = 0
        self.sequence = sequence_start & 0xFFFF
        self.last_sent_ms: Optional[int] = None
        self.retransmissions = 0
        self._retry_counts = {}
        self.state = "WAITING_ACK"

    def current_frame(self, now_ms: int) -> Frame:
        if self.state != "WAITING_ACK":
            raise ProtocolError("stream is not active")
        frame = make_diagnostic_frame(
            self.stream_id, self.index, self.total, self.fragments[self.index],
            self.sequence
        )
        self.sequence = (self.sequence + 1) & 0xFFFF
        self.last_sent_ms = now_ms
        return frame

    def _resend(self, now_ms: int) -> Frame:
        retries = self._retry_counts.get(self.index, 0)
        if retries >= MAX_RETRANSMISSIONS:
            self.state = "ABORTED"
            raise TimeoutError("per-fragment retransmission limit reached")
        retries += 1
        self._retry_counts[self.index] = retries
        self.retransmissions = retries
        return self.current_frame(now_ms)

    def ack(self, ack: DiagnosticAck, now_ms: int) -> Optional[Frame]:
        if ack.stream_id != self.stream_id:
            raise ProtocolError("wrong stream ACK")
        if ack.kind == ACK_ABORT:
            self.state = "ABORTED"
            return None
        if self.state != "WAITING_ACK":
            return None
        if ack.kind == ACK_COMPLETE:
            if ack.fragment_index != ALL_FRAGMENTS or self.index != self.total - 1:
                raise ProtocolError("invalid COMPLETE")
            self.state = "COMPLETE"
            return None
        if ack.kind == ACK_NACK:
            if not 0 <= ack.fragment_index < self.total:
                raise ProtocolError("invalid NACK index")
            self.index = ack.fragment_index
            self.retransmissions = self._retry_counts.get(self.index, 0)
            return self._resend(now_ms)
        if ack.kind != ACK_NEXT:
            raise ProtocolError("unknown ACK kind")
        if not 0 <= ack.fragment_index <= self.total:
            raise ProtocolError("invalid NEXT index")
        if ack.fragment_index < self.index:
            return None
        if ack.fragment_index == self.index:
            return self._resend(now_ms)
        if ack.fragment_index != self.index + 1:
            raise ProtocolError("non-cumulative NEXT")
        self.index = ack.fragment_index
        self.retransmissions = self._retry_counts.get(self.index, 0)
        if self.index == self.total:
            # The receiver should send ACK_COMPLETE after the final fragment;
            # keep the index at the last fragment until that arrives.
            self.index = self.total - 1
            return None
        return self.current_frame(now_ms)

    def tick(self, now_ms: int) -> Optional[Frame]:
        if self.state != "WAITING_ACK" or self.last_sent_ms is None:
            return None
        if now_ms - self.last_sent_ms < ACK_TIMEOUT_MS:
            return None
        return self._resend(now_ms)


def make_clear_request(stream_id: int, action: int, sequence: int = 1) -> Frame:
    """Build one of the three-byte CLEAR_REBOOT_DIAGNOSTIC requests."""
    if not 0 <= stream_id <= 0xFFFF or not 0 <= action <= 0xFF:
        raise ProtocolError("clear field out of range")
    return make_request(COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"], 0,
                        struct.pack("<HB", stream_id, action), sequence)


def make_request(command: int, axis: int = 0, payload: bytes = b"",
                 sequence: int = 1) -> Frame:
    frame = Frame(TYPE_REQUEST, sequence, command, axis, payload)
    validate_request(frame)
    return frame


def ack_frame(stream_id: int, kind: int, fragment_index: int,
              sequence: int = 1) -> Frame:
    if not 0 <= stream_id <= 0xFFFF or not 0 <= fragment_index <= 0xFFFF:
        raise ProtocolError("ack field out of range")
    return make_request(
        COMMANDS["ACK_REBOOT_DIAGNOSTIC"], 0,
        struct.pack("<HBH", stream_id, kind, fragment_index), sequence
    )


__all__ = [name for name in globals() if not name.startswith("_")]
