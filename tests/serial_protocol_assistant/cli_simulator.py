"""In-process CLI scenario device: portable behavioral model, NOT firmware.

No sockets, serial ports, real-time sleeps, MCU scheduler, flash driver or GPIO.
Positions complete immediately; native motor dynamics and MCU queue ordering are
explicitly outside this model. Auxiliary travel scenarios retain a legacy relay
fixture; current vehicle control uses commands 0x76–0x79. Wire structures are assembled here independently
of the shared CLI decoders. ``advance(ms)`` always means elapsed milliseconds.
"""
from __future__ import annotations

import copy
import json
import struct
import threading
import zlib
from collections import deque
from dataclasses import dataclass

from .pipe_robot_serial_harness_stage2 import (
    Frame, StreamingParser, TYPE_REQUEST, TYPE_RESPONSE, TYPE_STATUS,
    TYPE_DIAGNOSTIC, encode_frame,
)

# Independent request-shape table, not derived from the encoder/CLI contract.
REQUEST_SHAPES = {
    0x01: ((0, 1, 2, 3, 4), 0), 0x02: ((0,), 0), 0x03: ((0,), 0),
    0x10: ((1, 2, 3, 4), 0), 0x11: ((1, 2, 3, 4), 0),
    0x20: ((1, 2, 3), 8), 0x21: ((1, 2, 3), 8),
    0x22: ((1, 2, 3, 4), 4), 0x30: ((1, 2, 3, 4), 0), 0x31: ((0,), 0),
    0x40: ((1, 2, 3), 0), 0x50: ((1, 2, 3), 0), 0x51: ((1, 2, 3), 1),
    0x70: ((0,), 0), 0x71: ((0,), 0), 0x72: ((0,), 0),
    0x73: ((0,), 1), 0x74: ((0,), 0), 0x75: ((4,), 3),
    0x76: ((0,), 3), 0x77: ((0,), 0), 0x78: ((0,), 0), 0x79: ((0,), 0),
    0x80: ((0,), 2), 0x81: ((0,), 5), 0x82: ((0,), 3),
}
OK, INVALID_PARAMETER, UNKNOWN_COMMAND = 0, 1, 3
INVALID_AXIS, INVALID_LENGTH, BUSY, NOT_SUPPORTED = 4, 5, 6, 7
RANGE, TIMEOUT, COMMUNICATION, MULTI_AXIS = 8, 9, 10, 13
WATCHDOG_NOT_READY, WATCHDOG_LATCHED = 16, 17
STORAGE_ERROR, NOT_CONFIGURED, CLEAR_PENDING = 19, 20, 25
MODEL_BOUNDARY = (
    "portable behavioral model; not firmware equivalence, motor dynamics, "
    "GPIO timing, RTOS scheduling, IWDG reset or physical NOR evidence"
)


class ManualClock:
    def __init__(self) -> None:
        self.now_ms = 0

    def __call__(self) -> float:
        return self.now_ms / 1000.0

    def advance(self, ms: int) -> None:
        if isinstance(ms, bool) or not isinstance(ms, int) or ms < 0:
            raise ValueError("elapsed milliseconds must be a nonnegative integer")
        self.now_ms += ms


@dataclass
class AxisState:
    position: int = 0
    velocity: int = 0
    enabled: bool = False
    mode: int = 0
    alarm: int = 0
    current: int = 0
    temperature: int = 25
    data_valid: int = 0x3F
    state_valid: int = 0x3F


@dataclass
class DCState:
    target_rpm: int = 0
    target_set: bool = False
    enable_accepted: bool = False
    output_active: bool = False
    stop_requested: bool = False
    output_mode: int = 0
    applied_duty_permille: int = 0
    voltage_mV: int = 24000  # model fixture, never hardware feedback
    fault_code: int = 0


@dataclass
class JournalRecord:
    body: bytes
    crc32: int
    committed: bool


class ScenarioStorage:
    """Atomic candidate journal with bounded 2-motion/8-event history.

    This models commit/CRC acceptance, NOT W25Q64 page/erase behavior. Failed
    writes never publish a candidate to RAM. Half-commits are retained so a
    recovery scan can explicitly reject them.
    """
    def __init__(self) -> None:
        self.state = dict(sequence=0, motions=[], events=[], clear_requested=0,
                          clear_unconfirmed=0, clear_confirmed=0)
        self.records: list[JournalRecord] = []
        self.next_failure: str | None = None
        self.invalid_records = 0

    @staticmethod
    def _body(state: dict) -> bytes:
        return json.dumps(state, sort_keys=True, separators=(",", ":")).encode("ascii")

    def persist(self, candidate: dict) -> bool:
        candidate = copy.deepcopy(candidate)
        candidate["sequence"] = self.state["sequence"] + 1
        body = self._body(candidate)
        failure, self.next_failure = self.next_failure, None
        if failure == "write":
            return False
        record = JournalRecord(body, zlib.crc32(body) & 0xFFFFFFFF, failure != "half_commit")
        self.records.append(record)
        if failure == "half_commit":
            return False
        self.state = candidate
        return True

    def record_motion(self, now_ms: int, axis: int, kind: int,
                      position: int = 0, velocity: int = 0, result: int = 0,
                      host_sequence: int = 0xFFFFFFFF) -> bool:
        candidate = copy.deepcopy(self.state)
        motion = dict(sequence=host_sequence, timestamp_ms=now_ms,
                      axis=axis, type=kind, position=position, velocity=velocity,
                      acceleration=0, deceleration=0, result=result)
        candidate["motions"] = [motion, *candidate["motions"]][:2]
        return self.persist(candidate)

    def record_event(self, now_ms: int, kind: int, axis: int = 0xFF,
                     code: int = 0, detail: int = 0) -> bool:
        candidate = copy.deepcopy(self.state)
        event = dict(sequence=candidate["sequence"] + 1, timestamp_ms=now_ms,
                     type=kind, axis=axis, code=code, detail=detail)
        candidate["events"] = [event, *candidate["events"]][:8]
        candidate.update(clear_requested=0, clear_unconfirmed=1, clear_confirmed=0)
        return self.persist(candidate)

    def clear(self, action: int) -> int:
        candidate = copy.deepcopy(self.state)
        if action == 1:
            candidate["clear_requested"] = 1
        elif action == 2:
            if not candidate["clear_requested"]:
                return INVALID_PARAMETER
            candidate.update(clear_requested=0, clear_unconfirmed=0, clear_confirmed=1)
        elif action == 3:
            candidate["clear_requested"] = 0
        else:
            return INVALID_PARAMETER
        if not self.persist(candidate):
            return STORAGE_ERROR
        return CLEAR_PENDING if action == 1 else OK

    def recover(self) -> dict:
        self.invalid_records = 0
        valid = []
        for record in self.records:
            if not record.committed or zlib.crc32(record.body) & 0xFFFFFFFF != record.crc32:
                self.invalid_records += 1
                continue
            valid.append(json.loads(record.body))
        if valid:
            self.state = copy.deepcopy(max(valid, key=lambda state: state["sequence"]))
        else:
            self.state = dict(sequence=0, motions=[], events=[], clear_requested=0,
                              clear_unconfirmed=0, clear_confirmed=0)
        return copy.deepcopy(self.state)

    def corrupt_latest_crc(self) -> None:
        if not self.records:
            raise ValueError("no persisted record")
        self.records[-1].crc32 ^= 1


class ScenarioDevice:
    """Deterministic four-axis device for client/scenario integration.

    ``handle(Frame)`` and ``advance(elapsed_ms)`` return emitted Frames. A
    MemoryTransport queues these without opening any external resources.
    Watchdog stop failures can be scripted per axis using ``stop_results``.
    Each latch episode has an initial stop and at most ONE 100ms retry per
    failed axis (two attempts total); successful axes are never retried.
    """
    boundary = MODEL_BOUNDARY

    def __init__(self, *, aux_configured: bool = True, storage_configured: bool = True,
                 clock: ManualClock | None = None, announce_on_heartbeat: bool = True,
                 dc_configured: bool = True) -> None:
        self.clock = clock if clock is not None else ManualClock()
        self.axes = {axis: AxisState() for axis in (1, 2, 3)}
        self.dc_configured = dc_configured
        self.dc = DCState()
        # Wire-only vehicle model: MCU ramp/interlock is covered by Host C tests.
        self.vehicle_direction = 1
        self.vehicle_target = self.vehicle_applied = 0
        self.vehicle_state = 2
        self._next_status_ms = self.now_ms + 500
        self.announce_on_heartbeat = announce_on_heartbeat
        self._announcement_sent = False
        self.aux_configured = aux_configured
        self.storage_configured = storage_configured
        self.store = ScenarioStorage()
        self.store.record_event(self.now_ms, 2, code=1)
        self.last_heartbeat_ms: int | None = None
        self.watchdog_latched = False
        self.stop_results: dict[int, tuple[int, ...]] = {}
        self.stop_attempts = {axis: 0 for axis in (1, 2, 3, 4)}
        self.stop_trace: list[dict] = []
        self.retry_due: dict[int, int] = {}
        self.aux_requested = 0
        self.aux_motion = 0
        self.aux_deadline: int | None = None
        self.light_on = False
        self.history: list[Frame] = []
        self.stream_id = 0
        self.stream_blob = b""
        self.stream_index = 0
        self.stream_state = "IDLE"
        self.stream_last_tx_ms = 0
        self.stream_retries = 0
        self._sequence = 1

    @property
    def now_ms(self) -> int:
        return self.clock.now_ms

    def _response(self, request: Frame, result: int = OK, data: bytes = b"") -> Frame:
        # The request axis is echoed. Never use legacy axis=0 response behavior.
        return Frame(TYPE_RESPONSE, request.sequence, request.command, request.axis,
                     struct.pack("<H", result) + data)

    def _status(self, axis: int, sequence: int, frame_type: int = TYPE_STATUS) -> Frame:
        if axis == 4:
            dc = self.dc
            result = OK if self.dc_configured else NOT_CONFIGURED
            flags = 0
            data = 0
            state = 0
            target = voltage = fault = 0
            mode = duty = 0
            if not result:
                flags = int(dc.enable_accepted) | (2 if dc.output_active else 0) | (4 if dc.stop_requested else 0)
                flags |= (8 if dc.fault_code else 0) | (16 if self.watchdog_latched else 0)
                data = 0x0C
                state = 0x1F
                voltage, fault = dc.voltage_mV, dc.fault_code
                mode, duty = dc.output_mode, dc.applied_duty_permille
            return Frame(frame_type, sequence, 0x40, 4,
                         struct.pack("<HHHHIIIIBHB", result, data, state, flags,
                                     target, 0, voltage, fault, mode, duty, 0))
        state = self.axes[axis]
        flags = int(state.enabled) | (2 if state.enabled and state.velocity else 0)
        flags |= 8 if state.alarm else 16
        flags |= 32 if self.watchdog_latched else 0
        body = struct.pack("<HHHHIqqiii", OK, state.data_valid, state.state_valid,
                           flags, state.alarm, state.position, state.position,
                           state.velocity, state.current, state.temperature)
        return Frame(frame_type, sequence, 0x40, axis, body)

    def status_reports(self) -> list[Frame]:
        sequence = self._sequence
        self._sequence = self._sequence % 0xFFFF + 1
        return [self._status(axis, sequence) for axis in (1, 2, 3, 4)]

    def _stop_axis(self, axis: int, *, watchdog: bool = False) -> int:
        attempt = self.stop_attempts[axis] if watchdog else 0
        outcomes = self.stop_results.get(axis, (OK,))
        result = outcomes[min(attempt, len(outcomes) - 1)]
        if axis == 4 and not self.dc_configured:
            result = NOT_CONFIGURED
        if watchdog:
            self.stop_attempts[axis] += 1
            self.stop_trace.append(dict(axis=axis, at_ms=self.now_ms,
                                        attempt=self.stop_attempts[axis], result=result))
        if axis == 4:
            # Revoke authorization even if the adapter reports a failed stop.
            self.dc.enable_accepted = self.dc.output_active = False
            self.dc.stop_requested = True
            self.dc.target_rpm = 0
            self.dc.output_mode = 3
            self.dc.applied_duty_permille = 0
        elif result == OK:
            self.axes[axis].velocity = 0
        return result

    def set_aux_group(self, *, forward: bool = False, reverse: bool = False,
                      stop: bool = False) -> None:
        """Portable priority-group rule: STOP > REVERSE > FORWARD."""
        requested = 0 if stop else (2 if reverse else (1 if forward else 0))
        if not requested:
            self.aux_requested = self.aux_motion = 0
            self.aux_deadline = None
            return
        self.aux_requested = requested
        if self.aux_deadline is not None:
            return  # Changing the requested destination does not bypass deadtime.
        if self.aux_motion and self.aux_motion != requested:
            self.aux_motion = 0
            self.aux_deadline = self.now_ms + 100
        else:
            self.aux_motion = requested

    def _aux_status(self, request: Frame) -> Frame:
        if not self.aux_configured:
            return self._response(request, NOT_CONFIGURED)
        changing = self.aux_deadline is not None
        # V1 enum: IDLE=0, FORWARD=1, REVERSE=2, DEADTIME=3.
        state = 3 if changing else self.aux_motion
        data = bytes((state, self.aux_requested, int(self.aux_motion == 1),
                      int(self.aux_motion == 2), int(self.light_on), 1, 1, 1,
                      1 | (2 if changing else 0)))
        data += struct.pack("<Ii", max(0, (self.aux_deadline or self.now_ms) - self.now_ms), 0)
        return self._response(request, OK, data)

    def diagnostic_blob(self) -> bytes:
        """Schema 2 immutable wire snapshot, newest-first history, IEEE body CRC32."""
        store = self.store.state
        body = struct.pack("<IBBBB", store["sequence"], 4, store["clear_unconfirmed"],
                           store["clear_confirmed"], store["clear_requested"])
        for state in self.axes.values():
            flags = int(state.enabled) | (2 if state.velocity and state.enabled else 0)
            flags |= 8 if state.alarm else 16
            body += struct.pack("<IIIqiii", 31, flags, state.alarm, state.position,
                                state.velocity, state.current, state.temperature)
        dc = self.dc
        flags = int(dc.enable_accepted) | (2 if dc.output_active else 0) | (4 if dc.stop_requested else 0)
        flags |= (8 if dc.fault_code else 0) | (16 if self.watchdog_latched else 0)
        body += struct.pack("<IIIIII", 0x0D if self.dc_configured else 0,
                            flags, 0, dc.voltage_mV, dc.fault_code, 0 if self.dc_configured else 0xFFFFFFFF)
        outputs = int(self.aux_motion == 1) | (2 if self.aux_motion == 2 else 0)
        outputs |= 4 if self.light_on else 0
        body += struct.pack("<III", 0, outputs, 0 if self.aux_configured else 12)
        body += bytes((len(store["motions"]),))
        for item in store["motions"]:
            body += struct.pack("<IIBBHqiIIi", item["sequence"], item["timestamp_ms"],
                                item["axis"], item["type"], 0, item["position"],
                                item["velocity"], 0, 0, item["result"])
        body += bytes((len(store["events"]),))
        for item in store["events"]:
            body += struct.pack("<IIBBHIi", item["sequence"], item["timestamp_ms"],
                                item["type"], item["axis"], 0, item["code"], item["detail"])
        return body + struct.pack("<IHHI", 0x44494147, 2, len(body) + 12,
                                  zlib.crc32(body) & 0xFFFFFFFF)

    def _fragment(self) -> Frame:
        count = (len(self.stream_blob) + 53) // 54
        index = self.stream_index
        data = self.stream_blob[index * 54:(index + 1) * 54]
        flags = 8 | (1 if index == 0 else 0) | (2 if index + 1 == count else 0)
        header = struct.pack("<BBHHHBB", 1, flags, self.stream_id, index, count, 2, len(data))
        self.stream_last_tx_ms = self.now_ms
        return Frame(TYPE_DIAGNOSTIC, self._sequence, 0, 0, header + data)

    def _diagnostic(self, request: Frame) -> list[Frame]:
        if not self.storage_configured:
            return [self._response(request, NOT_CONFIGURED)]
        if request.command == 0x80:
            if request.payload != b"\x02\x00":
                return [self._response(request, INVALID_PARAMETER)]
            if self.stream_state == "WAITING_ACK":
                return [self._response(request, BUSY)]
            if not self.store.state["events"]:
                return [self._response(request, OK, struct.pack("<HHHB", 0, 0, 0, 2))]
            self.stream_id = self.stream_id % 0xFFFF + 1
            self.stream_blob = self.diagnostic_blob()
            self.stream_index = self.stream_retries = 0
            self.stream_state = "WAITING_ACK"
            metadata = struct.pack("<HHHB", self.stream_id,
                                   (len(self.stream_blob) + 53) // 54, len(self.stream_blob), 1)
            return [self._response(request, OK, metadata), self._fragment()]
        if request.command == 0x82:
            stream_id, action = struct.unpack("<HB", request.payload)
            if action == 0:
                if stream_id != self.stream_id or self.stream_state != "WAITING_ACK":
                    return [self._response(request, INVALID_PARAMETER)]
                self.stream_state = "ABORTED"
                return [self._response(request)]
            if stream_id != 0:
                return [self._response(request, INVALID_PARAMETER)]
            result = self.store.clear(action)
            if action == 2 and result == OK:
                self.stream_state = "ABORTED"
            return [self._response(request, result)]
        stream_id, kind, index = struct.unpack("<HBH", request.payload)
        count = (len(self.stream_blob) + 53) // 54
        if not stream_id or stream_id != self.stream_id or kind > 3:
            return [self._response(request, INVALID_PARAMETER)]
        if kind in (2, 3) and index != 0xFFFF:
            return [self._response(request, INVALID_PARAMETER)]
        if (kind == 0 and index > count) or (kind == 1 and index >= count):
            return [self._response(request, INVALID_PARAMETER)]
        if self.stream_state == "COMPLETE":
            return [self._response(request)]
        if self.stream_state != "WAITING_ACK":
            return [self._response(request, BUSY)]
        if kind == 3:
            self.stream_state = "ABORTED"
        elif kind == 2:
            self.stream_state = "COMPLETE"
        elif kind == 1:
            if self.stream_retries >= 3:
                self.stream_state = "ABORTED"
                return [self._response(request, TIMEOUT)]
            self.stream_retries += 1
            self.stream_index = index
            return [self._response(request), self._fragment()]
        elif index <= self.stream_index:
            return [self._response(request)]  # cumulative duplicate: do not restart.
        elif index != self.stream_index + 1:
            return [self._response(request, INVALID_PARAMETER)]
        else:
            self.stream_index = index
            self.stream_retries = 0
            if index == count:
                self.stream_state = "COMPLETE"
            else:
                return [self._response(request), self._fragment()]
        return [self._response(request)]

    def handle(self, frame: Frame) -> list[Frame]:
        self.history.append(frame)
        if frame.version != 1 or frame.frame_type != TYPE_REQUEST:
            raise ValueError("ScenarioDevice accepts V1 requests only")
        if frame.command not in REQUEST_SHAPES:
            return [self._response(frame, UNKNOWN_COMMAND)]
        axes, length = REQUEST_SHAPES[frame.command]
        if frame.axis not in axes:
            return [self._response(frame, INVALID_AXIS)]
        if len(frame.payload) != length:
            return [self._response(frame, INVALID_LENGTH)]
        cmd, axis = frame.command, frame.axis
        if cmd == 0x02:
            self.last_heartbeat_ms = self.now_ms
            # No ordinary response. Firmware-style initial notification is an
            # unsolicited, valid diagnostic stream; no virtual tick is needed.
            if (self.announce_on_heartbeat and not self._announcement_sent
                    and self.storage_configured and self.store.state["events"]
                    and self.store.state["clear_unconfirmed"]
                    and self.stream_state != "WAITING_ACK"):
                self._announcement_sent = True
                announcement = self._diagnostic(Frame(TYPE_REQUEST, frame.sequence,
                                                       0x80, 0, b"\x02\x00"))
                return [f for f in announcement if f.frame_type == TYPE_DIAGNOSTIC]
            return []  # heartbeat is one-way, never a fabricated OK response.
        if cmd == 0x03:
            if self.last_heartbeat_ms is None or self.now_ms - self.last_heartbeat_ms >= 500:
                return [self._response(frame, WATCHDOG_NOT_READY)]
            self.watchdog_latched = False
            self.retry_due.clear()
            self.stop_attempts = {axis: 0 for axis in (1, 2, 3, 4)}
            return [self._response(frame)]
        if cmd == 0x01:
            infos = {1: b"\x01\x01\x01", 2: b"\x01\x01\x01", 3: b"\x02\x02\x02", 4: b"\x03\x00\x03"}
            selected = (1, 2, 3, 4) if axis == 0 else (axis,)
            return [self._response(frame, OK, bytes((len(selected),)) +
                                   b"".join(bytes((a,)) + infos[a] for a in selected))]
        if cmd == 0x40:
            return [self._status(axis, frame.sequence, TYPE_RESPONSE)]
        if cmd == 0x50:
            if axis == 3:
                return [self._response(frame, NOT_SUPPORTED)]
            return [self._response(frame, OK, bytes((self.axes[axis].mode,)))]
        if cmd == 0x30:
            result = self._stop_axis(axis)  # physical/model stop before storage
            self.store.record_motion(self.now_ms, axis, 7, result=result, host_sequence=frame.sequence)
            if result:
                self.store.record_event(self.now_ms, 5, axis, detail=result)
            return [self._response(frame, result)]
        if cmd == 0x31:
            self.vehicle_target = self.vehicle_applied = 0
            self.vehicle_state = 2
            results = [self._stop_axis(a) for a in (1, 2, 3, 4)]
            overall = OK if all(r == OK for r in results) else MULTI_AXIS
            self.store.record_motion(self.now_ms, 0, 10, result=overall, host_sequence=frame.sequence)
            for a, r in enumerate(results, 1):
                if r:
                    self.store.record_event(self.now_ms, 5, a, detail=r)
            return [self._response(frame, overall, struct.pack("<HHHHH", *results, OK))]
        if cmd == 0x72:
            self.set_aux_group(stop=True)
            return [self._response(frame, OK if self.aux_configured else NOT_CONFIGURED)]
        if cmd == 0x74:
            return [self._aux_status(frame)]
        if cmd in (0x80, 0x81, 0x82):
            return self._diagnostic(frame)
        if cmd in (0x10, 0x20, 0x21, 0x22, 0x51, 0x70, 0x71, 0x75, 0x76, 0x79):
            if self.watchdog_latched:
                return [self._response(frame, WATCHDOG_LATCHED)]
            if self.last_heartbeat_ms is None:
                return [self._response(frame, WATCHDOG_NOT_READY)]
        if cmd == 0x78:
            return [self._response(frame, OK, struct.pack("<BHHBB", self.vehicle_direction,
                    self.vehicle_target, self.vehicle_applied, self.vehicle_state,
                    2 if self.watchdog_latched else 0))]
        if cmd in (0x76, 0x77, 0x79):
            if cmd == 0x76:
                direction, duty = struct.unpack("<BH", frame.payload)
                if direction not in (1, 2) or duty > 1000:
                    return [self._response(frame, RANGE)]
                self.vehicle_direction, self.vehicle_target = direction, duty
                self.vehicle_applied, self.vehicle_state = duty, 1 if duty else 2
            else:
                self.vehicle_target = self.vehicle_applied = 0
                self.vehicle_state = 2
            return [self._response(frame)]
        if cmd in (0x70, 0x71, 0x73):
            if not self.aux_configured:
                return [self._response(frame, NOT_CONFIGURED)]
            if cmd == 0x73:
                if frame.payload[0] > 1:
                    return [self._response(frame, INVALID_PARAMETER)]
                self.light_on = bool(frame.payload[0])
            else:
                self.set_aux_group(forward=cmd == 0x70, reverse=cmd == 0x71)
            return [self._response(frame)]
        if axis == 4:
            if not self.dc_configured:
                return [self._response(frame, NOT_CONFIGURED)]
            dc, result = self.dc, OK
            if cmd == 0x75:
                mode, duty = frame.payload[0], struct.unpack_from("<H", frame.payload, 1)[0]
                if mode not in (1, 2, 3) or duty > 1000 or (mode == 3 and duty != 0):
                    result = RANGE
                else:
                    if duty == 0:
                        mode = 3
                    dc.output_mode = mode
                    dc.applied_duty_permille = duty
                    dc.output_active = mode in (1, 2) and duty > 0
                    dc.enable_accepted = mode in (1, 2)
                    dc.stop_requested = mode in (0, 3)
                    dc.target_rpm = 0
            elif cmd in (0x22, 0x10):
                result = NOT_SUPPORTED
            elif cmd == 0x11:
                dc.enable_accepted = dc.output_active = False
                dc.output_mode, dc.applied_duty_permille = 3, 0
                dc.stop_requested = True
            else:
                raise AssertionError("unexpected axis-4 command")
            if cmd != 0x75:
                self.store.record_motion(self.now_ms, 4, {0x22: 3, 0x10: 8, 0x11: 9}[cmd],
                                         velocity=dc.target_rpm if cmd == 0x22 else 0,
                                         result=result, host_sequence=frame.sequence)
            return [self._response(frame, result)]
        state = self.axes[axis]
        result = OK
        if cmd == 0x10:
            state.enabled = True
        elif cmd == 0x11:
            state.enabled, state.velocity = False, 0
        elif cmd == 0x51:
            if frame.payload[0] not in (0, 1, 4, 5):
                result = RANGE
            elif axis == 3:
                result = NOT_SUPPORTED
            else:
                state.mode = frame.payload[0]
        elif cmd in (0x20, 0x21):
            argument = struct.unpack("<q", frame.payload)[0]
            target = state.position + argument if cmd == 0x20 else argument
            if not -(1 << 63) <= target < (1 << 63) or (axis < 3 and target == 0 and cmd == 0x21):
                result = RANGE
            else:
                state.position = target
            self.store.record_motion(self.now_ms, axis, 1 if cmd == 0x20 else 2,
                                     position=argument, result=result, host_sequence=frame.sequence)
        elif cmd == 0x22:
            argument = struct.unpack("<i", frame.payload)[0]
            state.velocity = argument
            self.store.record_motion(self.now_ms, axis, 3, velocity=argument, host_sequence=frame.sequence)
        else:
            raise AssertionError(f"unimplemented model command {cmd:#x}")
        data = bytes((state.mode,)) if cmd == 0x51 and result == OK else b""
        return [self._response(frame, result, data)]

    def _at_tick(self) -> list[Frame]:
        frames = []
        if self.now_ms >= self._next_status_ms:
            frames.extend(self.status_reports())
            self._next_status_ms = self.now_ms + 500
        if (self.last_heartbeat_ms is not None and not self.watchdog_latched and
                self.now_ms - self.last_heartbeat_ms >= 500):
            self.vehicle_target = self.vehicle_applied = 0
            self.vehicle_state = 2
            self.watchdog_latched = True
            self.store.record_event(self.now_ms, 4, detail=500)
            self.set_aux_group(stop=True)
            for axis in (1, 2, 3, 4):
                result = self._stop_axis(axis, watchdog=True)
                if result:
                    self.retry_due[axis] = self.now_ms + 100
            frames.extend(self.status_reports())
        for axis, due in list(self.retry_due.items()):
            if due <= self.now_ms:
                self._stop_axis(axis, watchdog=True)
                del self.retry_due[axis]  # two total attempts, even if retry failed.
        if self.aux_deadline is not None and self.aux_deadline <= self.now_ms:
            self.aux_motion = self.aux_requested
            self.aux_deadline = None
        if self.stream_state == "WAITING_ACK" and self.now_ms - self.stream_last_tx_ms >= 1000:
            if self.stream_retries >= 3:
                self.stream_state = "ABORTED"
            else:
                self.stream_retries += 1
                frames.append(self._fragment())
        return frames

    def advance(self, ms: int) -> list[Frame]:
        # Process deadlines chronologically, including during a large step.
        if isinstance(ms, bool) or not isinstance(ms, int) or ms < 0:
            raise ValueError("elapsed milliseconds must be a nonnegative integer")
        target = self.now_ms + ms
        frames = self._at_tick()
        while self.now_ms < target:
            deadlines = [target, self._next_status_ms]
            if self.last_heartbeat_ms is not None and not self.watchdog_latched:
                deadlines.append(self.last_heartbeat_ms + 500)
            deadlines.extend(self.retry_due.values())
            if self.aux_deadline is not None:
                deadlines.append(self.aux_deadline)
            if self.stream_state == "WAITING_ACK":
                deadlines.append(self.stream_last_tx_ms + 1000)
            next_tick = min(d for d in deadlines if d > self.now_ms)
            self.clock.advance(next_tick - self.now_ms)
            frames.extend(self._at_tick())
        return frames

    def reboot(self, event_type: int = 2) -> list[Frame]:
        """Model reset; never restores motor enables, aux outputs or light."""
        self.store.recover()
        self.axes = {axis: AxisState() for axis in (1, 2, 3)}
        self.dc = DCState()
        # Wire-only vehicle model: MCU ramp/interlock is covered by Host C tests.
        self.vehicle_direction = 1
        self.vehicle_target = self.vehicle_applied = 0
        self.vehicle_state = 2
        self._next_status_ms = self.now_ms + 500
        self.last_heartbeat_ms = None
        self.watchdog_latched = False
        self.retry_due.clear()
        self.stop_attempts = {axis: 0 for axis in (1, 2, 3, 4)}
        self.set_aux_group(stop=True)
        self.light_on = False
        self.stream_state = "IDLE"
        self._announcement_sent = False
        self.store.record_event(self.now_ms, event_type, code=1)
        return self.status_reports()


class MemoryTransport:
    """Nonblocking serial-like byte adapter. Does not own external resources.

    Empty reads return b'' without advancing virtual time. Tests/engines advance
    the device explicitly; no real clock silently changes scenario outcomes.
    """
    def __init__(self, device: ScenarioDevice | None = None) -> None:
        self.device = device if device is not None else ScenarioDevice()
        self.parser = StreamingParser()
        self._rx = bytearray()
        self._lock = threading.RLock()
        self.closed = False
        self.timeout = 0
        self.write_timeout = 0
        self.writes: list[bytes] = []

    @property
    def is_open(self) -> bool:
        return not self.closed

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def _queue(self, frames: list[Frame]) -> None:
        for frame in frames:
            self._rx.extend(encode_frame(frame))

    def write(self, data: bytes) -> int:
        with self._lock:
            if self.closed:
                raise OSError("memory transport closed")
            raw = bytes(data)
            self.writes.append(raw)
            for frame in self.parser.feed(raw):
                self._queue(self.device.handle(frame))
            return len(raw)

    def read(self, size: int = 4096) -> bytes:
        with self._lock:
            if self.closed:
                raise OSError("memory transport closed")
            if size < 0:
                raise ValueError("negative read size")
            data = bytes(self._rx[:size])
            del self._rx[:size]
            return data

    def advance(self, ms: int) -> None:
        with self._lock:
            if self.closed:
                raise OSError("memory transport closed")
            self._queue(self.device.advance(ms))

    def close(self) -> None:
        with self._lock:
            self.closed = True

class ModelScheduler:
    """Portable bounded FIFO/reservation policy, NOT the firmware scheduler.

    No RX ISR/DMA or RTOS is exercised. Native CTest/HIL remains mandatory for
    claiming these policies on firmware, regardless of this model's assertions.
    """
    def __init__(self, rx_budget: int = 16, capacity: int = 256) -> None:
        if rx_budget < 1 or capacity < rx_budget:
            raise ValueError("invalid model queue bounds")
        self.rx_budget, self.capacity = rx_budget, capacity
        self.queue = deque()
        self.reserved = False

    def enqueue(self, item) -> bool:
        if len(self.queue) >= self.capacity:
            return False
        self.queue.append(item)
        return True

    def drain(self) -> list:
        return [self.queue.popleft() for _ in range(min(self.rx_budget, len(self.queue)))]

    def reserve_response(self) -> bool:
        if self.reserved:
            return False
        self.reserved = True
        return True

    def release_response(self) -> None:
        if not self.reserved:
            raise ValueError("no response reservation")
        self.reserved = False
