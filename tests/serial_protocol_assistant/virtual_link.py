"""Standard-library TCP virtual device for Serial Protocol Assistant tests.

The server exposes a raw TCP endpoint that pyserial can open as
``socket://127.0.0.1:<port>``.  It is deliberately a test double: it uses the
independent Python frame codec and the three physical-axis motor simulator;
axis 4 is modeled explicitly as an unconfigured DC-motor contract.  The purpose is to exercise the same bytes through a real stream
transport before hardware-in-the-loop testing.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import socket
import struct
import threading
import zlib
from typing import Iterable, List, Optional

try:
    from .motor_simulator import Command as MotorCommand
    from .motor_simulator import MotorResponse, MotorSimulator, Result
    from .pipe_robot_serial_harness_stage2 import (
        ACK_ABORT,
        ACK_COMPLETE,
        ACK_NACK,
        ACK_NEXT,
        COMMANDS,
        DIAG_DATA_MAX,
        DIAG_RECORD_EVENT,
        DiagnosticAck,
        DiagnosticTransferSender,
        Frame,
        ProtocolError,
        StreamingParser,
        TYPE_DIAGNOSTIC,
        TYPE_REQUEST,
        TYPE_RESPONSE,
        TYPE_STATUS,
        ack_frame,
        decode_frame,
        encode_frame,
        make_diagnostic_frame,
        validate_frame,
        validate_request,
    )
except ImportError:  # Allow ``python virtual_link.py`` and top-level unittest discovery.
    from motor_simulator import Command as MotorCommand
    from motor_simulator import MotorResponse, MotorSimulator, Result
    from pipe_robot_serial_harness_stage2 import (
        ACK_ABORT,
        ACK_COMPLETE,
        ACK_NACK,
        ACK_NEXT,
        COMMANDS,
        DIAG_DATA_MAX,
        DIAG_RECORD_EVENT,
        DiagnosticAck,
        DiagnosticTransferSender,
        Frame,
        ProtocolError,
        StreamingParser,
        TYPE_DIAGNOSTIC,
        TYPE_REQUEST,
        TYPE_RESPONSE,
        TYPE_STATUS,
        ack_frame,
        decode_frame,
        encode_frame,
        make_diagnostic_frame,
        validate_frame,
        validate_request,
    )

# The values are the public V1 wire meanings, not private firmware symbols.
RESULT_OK = int(Result.OK)
RESULT_MULTI_AXIS_NOT_ALL_OK = int(Result.MULTI_AXIS_NOT_ALL_OK)
# Public V1 result: the board-level DC output is intentionally not mapped yet.
RESULT_NOT_CONFIGURED = 0x0014
DEVICE_RECORDS = {
    1: bytes.fromhex("01010101"),
    2: bytes.fromhex("02010101"),
    3: bytes.fromhex("03020202"),
    4: bytes.fromhex("04030003"),
}
DIAG_STORAGE_READY = 1
DIAG_STORAGE_EMPTY = 0
AUX_STATE_STOP = 0
AUX_STATE_FORWARD = 1
AUX_STATE_REVERSE = 2


@dataclass(frozen=True)
class VirtualEndpoint:
    host: str
    port: int

    @property
    def url(self) -> str:
        return f"socket://{self.host}:{self.port}"


class VirtualPipeRobot:
    """Deterministic device-side request handler for the V1 protocol."""

    @staticmethod
    def _default_diagnostic_blob() -> bytes:
        """Build the smallest valid Schema 2 blob emitted by the firmware."""
        body = struct.pack("<IBBBB", 1, 4, 0, 0, 0)
        for _axis in range(3):
            body += struct.pack("<IIIqiii", 31, 0, 0, 0, 0, 0, 0)
        body += struct.pack("<IIIIII", 0, 0, 0, 0, 0, 0xFFFFFFFF)
        body += struct.pack("<III", 0, 0, 0)
        body += b"\x00\x00"
        return body + struct.pack(
            "<IHHI", 0x44494147, 2, len(body) + 12, zlib.crc32(body) & 0xFFFFFFFF
        )

    def __init__(self, diagnostic_data: bytes | None = None) -> None:
        self.motors = MotorSimulator()
        self.aux_motion = AUX_STATE_STOP
        self.camera_light = False
        self.watchdog_cleared = False
        self.diagnostic_cleared = False
        self._diagnostic_data = (
            diagnostic_data
            if diagnostic_data is not None
            else self._default_diagnostic_blob()
        )
        self._diagnostic_sender: Optional[DiagnosticTransferSender] = None
        self._diagnostic_stream_id = 0
        self._sequence = 0x7000

    def _next_sequence(self) -> int:
        self._sequence = (self._sequence + 1) & 0xFFFF
        return self._sequence

    @staticmethod
    def _response(request: Frame, payload: bytes = b"\x00\x00") -> Frame:
        # Response routing mirrors the request, including single-axis commands.
        return Frame(TYPE_RESPONSE, request.sequence, request.command, request.axis, payload)

    def axis4_status_frame(self, sequence: Optional[int] = None) -> Frame:
        """Return the periodic axis-4 status contract without faking hardware data."""
        seq = self._next_sequence() if sequence is None else (sequence & 0xFFFF)
        payload = struct.pack(
            "<HHHHIIII", RESULT_NOT_CONFIGURED, 0, 0, 0, 0, 0, 0, 0
        )
        return Frame(TYPE_STATUS, seq, COMMANDS["GET_STATUS"], 4, payload)

    def _motor_status_payload(self, response: MotorResponse) -> bytes:
        status = response.status
        if status is None:
            return struct.pack("<H", int(response.result))
        data_valid = 0x000F  # position, encoder position, velocity, current
        state_valid = 0x0007  # enabled, running, busy
        state_flags = 0
        if status.enabled:
            state_flags |= 0x0001
        if status.moving:
            state_flags |= 0x0002
        payload = struct.pack(
            "<HHHHIqqiii",
            int(response.result), data_valid, state_valid, state_flags,
            status.alarm, status.position, status.position,
            status.velocity, status.current, 0,
        )
        assert len(payload) == 40
        return payload

    def _aux_status_payload(self) -> bytes:
        # result + state/request/output/config/flags + dead-time + last-error.
        return struct.pack(
            "<H9BIi",
            RESULT_OK,
            self.aux_motion,
            self.aux_motion,
            1 if self.aux_motion == AUX_STATE_FORWARD else 0,
            1 if self.aux_motion == AUX_STATE_REVERSE else 0,
            1 if self.camera_light else 0,
            1, 1, 1,  # GPIOs configured in the virtual device
            1,         # initialized flag
            0,         # dead-time remaining
            0,         # last error
        )

    def _motor_frames(self, request: Frame) -> List[Frame]:
        command = request.command
        if request.axis == 4:
            # Axis 4 is a formal DC logical axis, but this test double deliberately
            # has no guessed GPIO/PWM mapping.  Never claim a control was applied.
            if command in (
                COMMANDS["ENABLE"], COMMANDS["DISABLE"],
                COMMANDS["SET_VELOCITY"], COMMANDS["STOP"],
            ):
                return [self._response(request, struct.pack("<H", RESULT_NOT_CONFIGURED))]

        values = {
            COMMANDS["ENABLE"]: MotorCommand.ENABLE,
            COMMANDS["DISABLE"]: MotorCommand.DISABLE,
            COMMANDS["MOVE_RELATIVE"]: MotorCommand.MOVE_RELATIVE,
            COMMANDS["MOVE_ABSOLUTE"]: MotorCommand.MOVE_ABSOLUTE,
            COMMANDS["SET_VELOCITY"]: MotorCommand.SET_VELOCITY,
            COMMANDS["STOP"]: MotorCommand.STOP,
            COMMANDS["STOP_ALL"]: MotorCommand.STOP_ALL,
            COMMANDS["GET_STATUS"]: MotorCommand.GET_STATUS,
            COMMANDS["GET_MODE"]: MotorCommand.GET_MODE,
            COMMANDS["SET_MODE"]: MotorCommand.SET_MODE,
        }
        motor_command = values[command]
        value = None
        if command in (COMMANDS["MOVE_RELATIVE"], COMMANDS["MOVE_ABSOLUTE"]):
            value = struct.unpack("<q", request.payload)[0]
        elif command == COMMANDS["SET_VELOCITY"]:
            value = struct.unpack("<i", request.payload)[0]
        elif command == COMMANDS["SET_MODE"]:
            value = request.payload[0]

        self.motors.submit(motor_command, axis=request.axis, value=value)
        delivered = self.motors.run_until_idle()
        if command == COMMANDS["STOP_ALL"]:
            axis_results = [int(Result.INVALID_AXIS)] * 3 + [RESULT_NOT_CONFIGURED]
            for item in delivered:
                if item.completion is not None:
                    axis = item.completion.axis
                    if 1 <= axis <= 3:
                        axis_results[axis - 1] = int(item.completion.motor_result)
            overall = RESULT_OK if all(result == RESULT_OK for result in axis_results) else RESULT_MULTI_AXIS_NOT_ALL_OK
            return [self._response(request, struct.pack("<5H", overall, *axis_results))]

        if not delivered:
            return [self._response(request)]
        item = delivered[-1]
        if command == COMMANDS["GET_STATUS"]:
            return [self._response(request, self._motor_status_payload(item))]
        if command in (COMMANDS["GET_MODE"], COMMANDS["SET_MODE"]):
            payload = struct.pack("<H", int(item.result))
            if item.result == Result.OK and item.mode is not None:
                payload += bytes((item.mode & 0xFF,))
            return [self._response(request, payload)]
        return [self._response(request, struct.pack("<H", int(item.result)))]

    def _diagnostic_frames(self, request: Frame) -> List[Frame]:
        command = request.command
        if command == COMMANDS["GET_REBOOT_DIAGNOSTIC"]:
            if request.payload != bytes((DIAG_RECORD_EVENT, 0)):
                return [self._response(request, struct.pack("<H", int(Result.INVALID_PARAMETER)))]
            self._diagnostic_stream_id = 17
            self._diagnostic_sender = DiagnosticTransferSender(
                self._diagnostic_stream_id, self._diagnostic_data,
                sequence_start=self._next_sequence(),
            )
            first = self._diagnostic_sender.current_frame(0)
            payload = struct.pack(
                "<HHHHB", RESULT_OK, self._diagnostic_stream_id,
                self._diagnostic_sender.total, len(self._diagnostic_data),
                DIAG_STORAGE_READY,
            )
            return [self._response(request, payload), first]

        if command == COMMANDS["ACK_REBOOT_DIAGNOSTIC"]:
            stream_id, kind, index = struct.unpack("<HBH", request.payload)
            extra: List[Frame] = []
            if self._diagnostic_sender is not None and stream_id == self._diagnostic_stream_id:
                next_frame = self._diagnostic_sender.ack(
                    DiagnosticAck(stream_id, kind, index), 0
                )
                if next_frame is not None:
                    extra.append(next_frame)
            return [self._response(request)] + extra

        stream_id, action = struct.unpack("<HB", request.payload)
        if stream_id != self._diagnostic_stream_id:
            return [self._response(request, struct.pack("<H", int(Result.INVALID_PARAMETER)))]
        if action == 2:  # CONFIRM_CLEAR
            self.diagnostic_cleared = True
            self._diagnostic_sender = None
        elif action == 3:  # CANCEL_CLEAR
            self.diagnostic_cleared = False
        elif action == 0 and self._diagnostic_sender is not None:
            self._diagnostic_sender.state = "ABORTED"
        return [self._response(request)]

    def process(self, request: Frame) -> List[Frame]:
        validate_request(request)
        command = request.command
        if command == COMMANDS["HEARTBEAT"]:
            return []
        if command == COMMANDS["GET_DEVICE_INFO"]:
            selected = tuple(DEVICE_RECORDS) if request.axis == 0 else (request.axis,)
            records = b"".join(DEVICE_RECORDS[axis] for axis in selected)
            return [self._response(request, struct.pack("<HB", RESULT_OK, len(selected)) + records)]
        if command == COMMANDS["CLEAR_WATCHDOG"]:
            self.watchdog_cleared = True
            return [self._response(request)]
        if command == COMMANDS["AUX_FORWARD"]:
            self.aux_motion = AUX_STATE_FORWARD
            return [self._response(request)]
        if command == COMMANDS["AUX_REVERSE"]:
            self.aux_motion = AUX_STATE_REVERSE
            return [self._response(request)]
        if command == COMMANDS["AUX_STOP"]:
            self.aux_motion = AUX_STATE_STOP
            return [self._response(request)]
        if command == COMMANDS["CAMERA_LIGHT_SET"]:
            self.camera_light = bool(request.payload[0])
            return [self._response(request)]
        if command == COMMANDS["GET_AUX_STATUS"]:
            return [self._response(request, self._aux_status_payload())]
        if command in (
            COMMANDS["ENABLE"], COMMANDS["DISABLE"], COMMANDS["MOVE_RELATIVE"],
            COMMANDS["MOVE_ABSOLUTE"], COMMANDS["SET_VELOCITY"], COMMANDS["STOP"],
            COMMANDS["STOP_ALL"], COMMANDS["GET_STATUS"], COMMANDS["GET_MODE"],
            COMMANDS["SET_MODE"],
        ):
            return self._motor_frames(request)
        if command in (
            COMMANDS["GET_REBOOT_DIAGNOSTIC"], COMMANDS["ACK_REBOOT_DIAGNOSTIC"],
            COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"],
        ):
            return self._diagnostic_frames(request)
        raise ProtocolError(f"unsupported command 0x{command:02X}")


class VirtualTcpDevice:
    """One-client raw TCP server suitable for pyserial ``socket://`` URLs."""

    def __init__(self, device: VirtualPipeRobot | None = None,
                 host: str = "127.0.0.1", port: int = 0) -> None:
        self.device = device or VirtualPipeRobot()
        self.host = host
        self.port = port
        self._server: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self.error: Optional[BaseException] = None

    @property
    def endpoint(self) -> VirtualEndpoint:
        if self._server is None:
            raise RuntimeError("server is not started")
        return VirtualEndpoint(self.host, int(self._server.getsockname()[1]))

    def start(self) -> "VirtualTcpDevice":
        if self._thread is not None:
            return self
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((self.host, self.port))
        self._server.listen(1)
        self._server.settimeout(0.2)
        self._thread = threading.Thread(target=self._serve, name="pipe-robot-virtual-device", daemon=True)
        self._thread.start()
        if not self._ready.wait(2.0):
            raise RuntimeError("virtual TCP device did not start")
        return self

    def _serve(self) -> None:
        self._ready.set()
        try:
            while not self._stop.is_set():
                try:
                    conn, _ = self._server.accept() if self._server is not None else (None, None)
                except socket.timeout:
                    continue
                if conn is None:
                    continue
                with conn:
                    conn.settimeout(0.2)
                    parser = StreamingParser()
                    while not self._stop.is_set():
                        try:
                            data = conn.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        for request in parser.feed(data):
                            for response in self.device.process(request):
                                conn.sendall(encode_frame(response))
        except BaseException as exc:  # surfaced to the test thread on close
            if not self._stop.is_set():
                self.error = exc

    def close(self) -> None:
        self._stop.set()
        if self._server is not None:
            try:
                self._server.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
        self._server = None

    def __enter__(self) -> "VirtualTcpDevice":
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
        if self.error is not None and exc is None:
            raise self.error


def _run_server() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=19090)
    args = parser.parse_args()
    server = VirtualTcpDevice(host=args.host, port=args.port).start()
    print(server.endpoint.url, flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    _run_server()
