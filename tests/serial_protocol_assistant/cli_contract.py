"""Frozen CLI wire contract; no firmware imports or capability negotiation."""
from __future__ import annotations

import enum
import struct
import zlib
from dataclasses import dataclass, field
from typing import Any

try:
    from .pipe_robot_serial_harness_stage2 import Frame, TYPE_RESPONSE, TYPE_STATUS
except ImportError:  # Allow top-level unittest discovery.
    from pipe_robot_serial_harness_stage2 import Frame, TYPE_RESPONSE, TYPE_STATUS

SUITES = ("protocol", "motor", "aux", "diagnostic", "watchdog", "reboot", "storage", "full")
MOTION_COMMANDS = frozenset((0x10, 0x11, 0x20, 0x21, 0x22, 0x51, 0x70, 0x71, 0x75, 0x76, 0x79))
SAFETY_COMMANDS = frozenset((0x30, 0x31, 0x72, 0x77))
DATA_BITS = {"position": 1, "encoder_position": 2, "velocity": 4,
             "current_raw": 8, "temperature_raw": 16, "alarm_code": 32}
DC_DATA_BITS = {"target_rpm": 1, "voltage_mV": 4, "fault_code": 8}
DC_STATE_BITS = {"enable_accepted": 1, "output_active": 2, "stop_requested": 4,
                 "active_fault": 8, "watchdog_latched": 16}
DEVICE_RECORDS = {1: bytes.fromhex("01010101"), 2: bytes.fromhex("02010101"),
                  3: bytes.fromhex("03020202"), 4: bytes.fromhex("04030003")}
UNKNOWN_HOST_SEQUENCE = 0xFFFFFFFF
STATE_BITS = {"enabled": 1, "running": 2, "busy": 4, "fault": 8,
              "target_reached": 16, "watchdog_latched": 32}


class Verdict(str, enum.Enum):
    PASS = "PASS"
    FAIL = "FAIL"
    SKIP = "SKIP"
    BLOCKED = "BLOCKED"
    MANUAL_REQUIRED = "MANUAL_REQUIRED"
    INCONCLUSIVE = "INCONCLUSIVE"


@dataclass(frozen=True)
class CaseSpec:
    case_id: str
    suite: str
    title: str
    risk: str
    stage: str
    commands: tuple[int, ...] = ()
    purpose: str = ""
    preconditions: str = ""
    evidence: str = ""


@dataclass
class CaseResult:
    case_id: str
    title: str
    suite: str
    verdict: Verdict
    stage: str
    detail: str = ""
    evidence: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        from dataclasses import asdict
        result = asdict(self)
        result["verdict"] = self.verdict.value if isinstance(self.verdict, Verdict) else self.verdict
        return result


def response_result(frame: Frame) -> int:
    if frame.frame_type not in (TYPE_RESPONSE, TYPE_STATUS) or len(frame.payload) < 2:
        raise ValueError("not a result response")
    return struct.unpack_from("<H", frame.payload)[0]


def decode_device_info(frame: Frame) -> dict[str, Any]:
    if frame.frame_type != TYPE_RESPONSE or frame.command != 1 or frame.axis not in (0, 1, 2, 3, 4):
        raise ValueError("invalid device-info routing")
    result = response_result(frame)
    if result:
        if len(frame.payload) != 2:
            raise ValueError("failed device-info must contain result only")
        return dict(result=result, records=[])
    selected = (1, 2, 3, 4) if frame.axis == 0 else (frame.axis,)
    expected = b"\x00\x00" + bytes((len(selected),)) + b"".join(DEVICE_RECORDS[a] for a in selected)
    if frame.payload != expected:
        raise ValueError("device-info count/record contents differ from formal four-axis contract")
    return dict(result=0, records=[dict(axis=a, driver=DEVICE_RECORDS[a][1],
                                      position_unit=DEVICE_RECORDS[a][2], velocity_unit=DEVICE_RECORDS[a][3])
                                  for a in selected])


def decode_stop_all(frame: Frame) -> dict[str, Any]:
    if frame.frame_type != TYPE_RESPONSE or frame.command != 0x31 or frame.axis != 0:
        raise ValueError("invalid STOP_ALL routing")
    result = response_result(frame)
    if len(frame.payload) == 2 and result == 0x0012:
        return dict(result=result, executed=False, axis_results={})
    if len(frame.payload) not in (10, 12):
        raise ValueError("executed STOP_ALL requires overall, four axis results and optional vehicle result (10/12 bytes)")
    results = struct.unpack_from("<" + "H" * ((len(frame.payload) - 2) // 2), frame.payload, 2)
    expected = 0 if all(value == 0 for value in results) else 0x000D
    if result != expected:
        raise ValueError("inconsistent STOP_ALL overall/axis results")
    return dict(result=result, executed=True, axis_results=dict(zip((1, 2, 3, 4), results)),
                vehicle_result=results[4] if len(results) == 5 else None)


def decode_status(frame: Frame) -> dict[str, Any]:
    if frame.frame_type not in (TYPE_RESPONSE, TYPE_STATUS) or frame.command != 0x40 or frame.axis not in (1, 2, 3, 4):
        raise ValueError("invalid status routing")
    if frame.axis == 4:
        if frame.frame_type == TYPE_RESPONSE and len(frame.payload) == 2:
            result = response_result(frame)
            if result == 0:
                raise ValueError("successful axis-4 status response requires full payload")
            return dict(axis=4, result=result, data_valid=0, state_valid=0,
                        state_flags=0, voltage_mV=None, fault_code=None,
                        output_mode=None, applied_duty_permille=None,
                        output_is_commanded_state=True)
        if frame.frame_type not in (TYPE_STATUS, TYPE_RESPONSE) or len(frame.payload) != 28:
            raise ValueError("axis 4 status requires a 28-byte payload")
        result, data, state, flags, target, reserved, voltage, fault, mode, duty, tail_reserved = struct.unpack(
            "<HHHHIIIIBHB", frame.payload
        )
        if data & ~0x0C or state & ~0x1F or flags & ~0x1F or reserved:
            raise ValueError("unknown axis-4 status bits or nonzero reserved field")
        if target != 0 or mode > 3 or duty > 1000 or tail_reserved:
            raise ValueError("axis-4 measured RPM/reserved fields or commanded output are invalid")
        if mode in (0, 3) and duty != 0:
            raise ValueError("COAST/BRAKE output must have zero duty")
        if result and (data or state or flags or voltage or fault or mode != 0 or duty):
            raise ValueError("failed axis-4 status claims valid feedback")
        values = dict(voltage_mV=voltage, fault_code=fault)
        return dict(axis=4, result=result, data_valid=0 if result else data,
                    state_valid=0 if result else state, state_flags=flags,
                    output_mode=mode, applied_duty_permille=duty,
                    output_is_commanded_state=True,
                    **{k: v if data & bit and not result else None for k, (bit, v) in
                       {name: (DC_DATA_BITS[name], values[name]) for name in values}.items()},
                    **{k: bool(flags & bit) if state & bit and not result else None
                       for k, bit in DC_STATE_BITS.items()})
    result = response_result(frame)
    if len(frame.payload) == 2 and result and frame.frame_type == TYPE_RESPONSE:
        return {"axis": frame.axis, "result": result, "data_valid": 0, "state_valid": 0,
                "state_flags": 0, **{k: None for k in DATA_BITS}, **{k: None for k in STATE_BITS}}
    if len(frame.payload) != 40:
        raise ValueError("status payload must be 40 bytes")
    result, data, state, flags, alarm, pos, encoder, vel, current, temp = struct.unpack("<HHHHIqqiii", frame.payload)
    watchdog_valid = STATE_BITS["watchdog_latched"]
    if result and (data or state & ~watchdog_valid):
        raise ValueError("failed status claims valid motor feedback")
    if data & ~0x3F or state & ~0x3F or flags & ~0x3F:
        raise ValueError("unknown V1 status bits")
    values = dict(alarm_code=alarm, position=pos, encoder_position=encoder,
                  velocity=vel, current_raw=current, temperature_raw=temp)
    return {"axis": frame.axis, "result": result, "data_valid": data,
            "state_valid": state, "state_flags": flags,
            **{k: v if data & DATA_BITS[k] and not result else None for k, v in values.items()},
            **{k: bool(flags & bit) if state & bit and (not result or bit == watchdog_valid) else None
               for k, bit in STATE_BITS.items()}}


def decode_vehicle_status(frame: Frame) -> dict[str, Any]:
    if frame.frame_type != TYPE_RESPONSE or frame.command != 0x78 or frame.axis != 0:
        raise ValueError("invalid vehicle status routing")
    result = response_result(frame)
    if result:
        if len(frame.payload) != 2:
            raise ValueError("failed vehicle response has unexpected data")
        return dict(result=result, target_direction=None, target_duty_permille=None,
                    applied_duty_permille=None, output_state=None,
                    fault=None, watchdog_latched=None)
    if len(frame.payload) != 9:
        raise ValueError("vehicle status must be 9 bytes")
    direction, target, applied, state, flags = struct.unpack_from("<BHHBB", frame.payload, 2)
    if direction not in (1, 2) or target > 1000 or applied > 1000 or state > 3 or flags & ~3:
        raise ValueError("invalid vehicle status field")
    return dict(result=0, target_direction=direction, target_duty_permille=target,
                applied_duty_permille=applied, output_state=state,
                fault=bool(flags & 1), watchdog_latched=bool(flags & 2))


def decode_aux_status(frame: Frame) -> dict[str, Any]:
    if frame.frame_type != TYPE_RESPONSE or frame.command != 0x74 or frame.axis != 0:
        raise ValueError("invalid auxiliary routing")
    result = response_result(frame)
    if result:
        if len(frame.payload) != 2:
            raise ValueError("failed aux response has unexpected data")
        return {"result": result, "state": None, "configured": False}
    if len(frame.payload) != 19:
        raise ValueError("aux status must be 19 bytes")
    state, requested, forward, reverse, light, fg, rg, lg, flags = frame.payload[2:11]
    if state > 3 or requested > 2 or any(v > 1 for v in (forward, reverse, light, fg, rg, lg)) or flags & ~7:
        raise ValueError("invalid auxiliary enum")
    if forward and reverse:
        raise ValueError("unsafe simultaneous forward/reverse outputs")
    remaining, error = struct.unpack_from("<Ii", frame.payload, 11)
    return dict(result=0, state=state, requested_motion=requested, q0_0_level=forward,
                q0_1_level=reverse, camera_light_on=light, q0_0_gpio=fg, q0_1_gpio=rg,
                camera_light_gpio=lg, flags=flags, dead_time_remaining_ms=remaining,
                last_error=error, configured=bool(flags & 1 and fg and rg), changing_direction=bool(flags & 2))


def decode_diagnostic_blob(blob: bytes, *, legacy_migration: bool = False) -> dict[str, Any]:
    """Validate before exposing records; IEEE CRC covers body, not trailer."""
    if not isinstance(blob, bytes) or not (130 if legacy_migration else 154) <= len(blob) <= (362 if legacy_migration else 386):
        raise ValueError("diagnostic length outside schema bounds")
    body = blob[:-12]
    magic, schema, length, crc = struct.unpack("<IHHI", blob[-12:])
    if magic != 0x44494147 or schema not in ((1, 2) if legacy_migration else (2,)) or length != len(blob):
        raise ValueError("invalid diagnostic trailer/schema/length")
    if zlib.crc32(body) & 0xFFFFFFFF != crc:
        raise ValueError("diagnostic CRC32 mismatch")
    sequence, axis_count, unconfirmed, confirmed, requested = struct.unpack_from("<IBBBB", body)
    if axis_count != (3 if schema == 1 else 4) or any(v not in (0, 1) for v in (unconfirmed, confirmed, requested)):
        raise ValueError("invalid diagnostic header")
    offset = 8
    axes = []
    for axis in range(1, 4):
        valid, flags, alarm, position, velocity, current, temperature = struct.unpack_from("<IIIqiii", body, offset)
        if valid & ~31 or flags & ~31:
            raise ValueError("unknown diagnostic axis bits")
        axes.append(dict(axis=axis, valid_fields=valid, state_flags=flags,
                         position=position if valid & 1 else None,
                         velocity=velocity if valid & 2 else None,
                         current=current if valid & 4 else None,
                         temperature=temperature if valid & 8 else None,
                         alarm_code=alarm if valid & 16 else None))
        offset += 32
    if schema == 2:
        valid, flags, target, voltage, fault, age = struct.unpack_from("<IIIIII", body, offset)
        if valid & ~0x0F or flags & ~0x1F:
            raise ValueError("unknown diagnostic DC bits")
        axes.append(dict(axis=4, valid_fields=valid, state_flags=flags if valid & 1 else None,
                         target_rpm=target if valid & 2 else None,
                         voltage_mV=voltage if valid & 4 else None,
                         fault_code=fault if valid & 8 else None, snapshot_age_ms=age))
        offset += 24
    inputs, outputs, faults = struct.unpack_from("<III", body, offset)
    offset += 12
    motion_count = body[offset]
    offset += 1
    if motion_count > 2 or offset + motion_count * 36 + 1 > len(body):
        raise ValueError("invalid diagnostic motion count")
    motions = []
    for _ in range(motion_count):
        seq, stamp, axis, kind, reserved, pos, vel, acc, dec, result = struct.unpack_from("<IIBBHqiIIi", body, offset)
        max_kind = 7 if schema == 1 else 15
        valid_axes = (0, 1, 2, 3, 0xFF) if schema == 1 else (0, 1, 2, 3, 4, 0xFF)
        if axis not in valid_axes or not 1 <= kind <= max_kind or reserved:
            raise ValueError("invalid diagnostic motion record")
        if schema == 2 and (
                (kind in (10, 11, 12, 13, 15) and axis != 0) or
                (axis == 0 and kind not in (7, 10, 11, 12, 13, 15)) or
                (axis == 4 and kind not in (3, 7, 8, 9, 14)) or
                (axis in (1, 2, 3) and kind not in range(1, 10))):
            raise ValueError("invalid diagnostic DC/global motion type")
        motions.append(dict(sequence=seq, host_sequence=None if seq == UNKNOWN_HOST_SEQUENCE else seq, timestamp_ms=stamp, axis=axis, type=kind,
                            position=pos, velocity=vel, acceleration=acc, deceleration=dec, result=result))
        offset += 36
    event_count = body[offset]
    offset += 1
    if event_count > 8 or offset + event_count * 20 != len(body):
        raise ValueError("invalid diagnostic event count/length")
    events = []
    for _ in range(event_count):
        seq, stamp, kind, axis, reserved, code, detail = struct.unpack_from("<IIBBHIi", body, offset)
        if axis not in ((0, 1, 2, 3, 0xFF) if schema == 1 else (0, 1, 2, 3, 4, 0xFF)) or not 1 <= kind <= (4 if schema == 1 else 5) or reserved:
            raise ValueError("invalid diagnostic event")
        events.append(dict(sequence=seq, timestamp_ms=stamp, type=kind, axis=axis, code=code, detail=detail))
        offset += 20
    return dict(schema_version=schema, total_length=length, crc32=crc,
                state_sequence=sequence, axis_count=axis_count, clear_unconfirmed=unconfirmed,
                clear_confirmed=confirmed, clear_requested=requested, axes=axes,
                aux_input_bits=inputs, aux_output_bits=outputs, aux_fault_bits=faults,
                motion_count=motion_count, motions=motions, event_count=event_count, events=events)
