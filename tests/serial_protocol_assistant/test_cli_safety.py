"""Independent vectors and negative authorization tests (no serial dependency)."""
import copy
import json
import struct
import tempfile
import unittest
import zlib
from pathlib import Path

from tests.serial_protocol_assistant.cli_contract import decode_status, decode_aux_status, decode_diagnostic_blob
from tests.serial_protocol_assistant.cli_safety import SafetyGate, SafetyError, validate_profile, load_profile
from tests.serial_protocol_assistant.pipe_robot_serial_harness_stage2 import Frame


def filled_profile():
    # Test-only numerical limits, never shipped as a usable hardware profile.
    axes = {str(a): dict(position_unit="counts", velocity_unit="rpm" if a == 3 else "pps",
                        test_velocity=10, max_relative_displacement=20,
                        absolute_min=-50, absolute_max=50, max_run_ms=1000,
                        stop_timeout_ms=1000, required_feedback=["position", "velocity", "running"],
                        zero_velocity_tolerance=0, position_stability_tolerance=1,
                        stable_observation_ms=100) for a in (1, 2, 3)}
    return dict(schema_version=1, device_id="TEST ONLY", operator="unittest",
                emergency_stop_confirmed=True, axes=axes,
                aux=dict(max_run_ms=500, stop_timeout_ms=1000, stop_verification="manual_hil"),
                required_evidence=["driver_feedback", "physical_stop"])


def valid_status(axis=1):
    return dict(axis=axis, result=0, position=0, velocity=0, running=False,
                fault=False, watchdog_latched=False)


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.gate = SafetyGate(filled_profile(), "motion", clock=lambda: self.now)
        self.gate.refresh_status(valid_status())
        self.gate.authorize_axis(1, 0)

    def test_overspeed_feedback_revokes_and_latches_stop(self):
        gate = SafetyGate(filled_profile(), "motion", clock=lambda: 0.0)
        gate.refresh_status(valid_status())
        gate.authorize_axis(1, 0)
        gate.refresh_status(dict(valid_status(), velocity=11, running=True))
        with self.assertRaises(SafetyError):
            gate.check_request(0x22, 1, struct.pack("<i", 1))
        gate.refresh_status(valid_status())
        self.assertTrue(gate.check_deadline())
        self.assertFalse(gate.check_deadline())

    def test_bench_blocks_all_controlled_commands(self):
        gate = SafetyGate(filled_profile(), "bench")
        for cmd, axis, payload in ((0x10,1,b""),(0x11,1,b""),(0x51,1,b"\0"),
                                   (0x20,1,struct.pack("<q",1)),(0x21,1,struct.pack("<q",1)),
                                   (0x22,1,struct.pack("<i",1)),(0x70,0,b""),(0x71,0,b"")):
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                gate.check_request(cmd, axis, payload)
        for cmd, axis in ((0x30,1),(0x31,0),(0x72,0),(0x02,0)):
            gate.check_request(cmd, axis)

    def test_single_axis_exclusive_and_aux_exclusive(self):
        with self.assertRaises(SafetyError): self.gate.authorize_axis(2, 0)
        with self.assertRaises(SafetyError): self.gate.authorize_aux()
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 2)

    def test_bounds_velocity_and_cumulative_relative_projection(self):
        packet = struct.pack("<q", 20)
        self.gate.check_request(0x20, 1, packet)
        self.gate.check_request(0x20, 1, packet)  # pure revalidation
        for _ in range(2):
            self.gate.check_request(0x20, 1, packet)
            self.gate.record_sent(0x20, 1, packet)
        with self.assertRaises(SafetyError): self.gate.check_request(0x20, 1, packet)
        with self.assertRaises(SafetyError): self.gate.check_request(0x22, 1, struct.pack("<i", 11))
        with self.assertRaises(SafetyError): self.gate.check_request(0x21, 1, struct.pack("<q", 51))
        with self.assertRaises(SafetyError): self.gate.check_request(0x20, 1, struct.pack("<q", -21))

    def test_missing_stale_fault_and_unknown_feedback_fail_closed(self):
        self.now = 0.501
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 1)
        self.assertTrue(self.gate.check_deadline())
        self.gate.refresh_status(valid_status())
        self.gate.authorize_axis(1, 0)
        invalid = valid_status(); invalid["velocity"] = None
        self.gate.refresh_status(invalid)
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 1)
        self.assertTrue(self.gate.check_deadline())
        self.gate.refresh_status(valid_status()); self.gate.authorize_axis(1, 0)
        fault = valid_status(); fault["fault"] = True
        self.gate.refresh_status(fault)
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 1)

    def test_fault_stop_signal_survives_revoke_and_good_feedback(self):
        broken=valid_status(); broken["watchdog_latched"]=True
        self.gate.refresh_status(broken)
        self.gate.refresh_status(valid_status())
        self.assertTrue(self.gate.check_deadline())
        self.assertFalse(self.gate.check_deadline())
        with self.assertRaises(SafetyError): self.gate.check_request(0x10,1)

    def test_relative_actual_position_and_running_feedback(self):
        status=valid_status(); status["position"]=45
        self.gate.refresh_status(status)
        with self.assertRaises(SafetyError): self.gate.check_request(0x20,1,struct.pack("<q",10))
        status["position"]=0; status["velocity"]=10; status["running"]=True
        self.gate.refresh_status(status)
        with self.assertRaises(SafetyError): self.gate.check_request(0x20,1,struct.pack("<q",10))
        self.gate.revoke("test"); status["velocity"]=0; status["running"]=False; status["position"]=45
        self.gate.refresh_status(status)
        with self.assertRaises(SafetyError): self.gate.authorize_axis(1,0)

    def test_fixed_deadline_not_extended_and_stop_revokes(self):
        self.now = 0.4; self.gate.refresh_status(valid_status())
        self.gate.record_sent(0x22, 1, struct.pack("<i", 1))
        self.now = 1.0
        self.assertTrue(self.gate.check_deadline())
        self.gate.refresh_status(valid_status()); self.gate.authorize_axis(1, 0)
        self.gate.record_sent(0x30, 1, b"")
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 1)

    def test_send_guard_linearizes_check_and_bookkeeping(self):
        payload = struct.pack("<q", 1)
        with self.gate.send_guard(0x20, 1, payload):
            # Re-entrant state access is allowed while the guarded write is in flight.
            self.gate.check_request(0x20, 1, payload)
        self.assertEqual(self.gate._projected, 1)

    def test_send_guard_does_not_record_short_or_failed_write(self):
        payload = struct.pack("<q", 1)
        with self.assertRaisesRegex(RuntimeError, "write failed"):
            with self.gate.send_guard(0x20, 1, payload):
                raise RuntimeError("write failed")
        self.assertEqual(self.gate._projected, 0)

    def test_logging_failure_blocks_movement_but_not_stop(self):
        self.gate.log_healthy = False
        with self.assertRaises(SafetyError): self.gate.check_request(0x10, 1)
        self.gate.check_request(0x31, 0)

    def test_profile_validation_rejects_blank_bool_units_and_inverted_limits(self):
        edits = [("operator", ""), ("emergency_stop_confirmed", False)]
        for key,value in edits:
            profile=filled_profile(); profile[key]=value
            with self.assertRaises(SafetyError): validate_profile(profile)
        for key,value in (("test_velocity",True),("max_run_ms",None),("velocity_unit","rpm"),
                          ("absolute_max",-51),("required_feedback",["running"]),
                          ("stable_observation_ms",1001)):
            profile=filled_profile(); profile["axes"]["1"][key]=value
            with self.assertRaises(SafetyError): validate_profile(profile)
        with self.assertRaises(SafetyError): SafetyGate(mode="motion")

    def test_profile_detached_and_hash_uses_original_file(self):
        original=filled_profile(); validated=validate_profile(original)
        original["axes"]["1"]["test_velocity"]=999
        self.assertEqual(validated["axes"]["1"]["test_velocity"],10)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"profile.json"; path.write_text(json.dumps(validated),encoding="utf-8")
            loaded,digest=load_profile(path)
            self.assertEqual(loaded,validated); self.assertEqual(len(digest),64)

    def test_pending_fault_stop_blocks_aux_authorization(self):
        for field, value in (("fault", True), ("watchdog_latched", True),
                             ("velocity", None), ("position", 51)):
            with self.subTest(field=field):
                gate = SafetyGate(filled_profile(), "motion", clock=lambda: self.now)
                gate.refresh_status(valid_status())
                gate.authorize_axis(1, 0)
                status = valid_status()
                status[field] = value
                gate.refresh_status(status)
                self.assertTrue(gate._stop_required)
                # A generic revocation is not evidence that the stop was processed.
                gate.revoke("operator cancelled")
                with self.assertRaisesRegex(SafetyError, "停止要求"):
                    gate.authorize_aux()
                for command in (0x70, 0x71):
                    with self.assertRaises(SafetyError):
                        gate.check_request(command, 0)
                gate.check_request(0x72, 0)
                gate.check_request(0x31, 0)

    def test_pending_stop_cannot_use_existing_aux_lease(self):
        self.gate.revoke("test")
        self.gate.authorize_aux()
        with self.gate._lock:
            self.gate._stop_required = True
        for command in (0x70, 0x71):
            with self.assertRaisesRegex(SafetyError, "停止要求"):
                self.gate.check_request(command, 0)
        self.gate.check_request(0x72, 0)

    def test_aux_lease_and_expiry(self):
        self.gate.revoke("test"); self.gate.authorize_aux()
        self.gate.check_request(0x70,0)
        self.now=0.5; self.assertTrue(self.gate.check_deadline())
        with self.assertRaises(SafetyError): self.gate.check_request(0x71,0)


class DecoderTests(unittest.TestCase):
    def test_invalid_feedback_is_unknown_not_zero(self):
        payload=struct.pack("<HHHHIqqiii",0,0,0,0,0,0,0,0,0,0)
        for kind in (0x81,0x82):
            result=decode_status(Frame(kind,2,0x40,3,payload))
            self.assertIsNone(result["position"]); self.assertIsNone(result["running"])
            self.assertIsNone(result["velocity"])

    def test_get_status_response_and_periodic_status_share_decoder_not_route(self):
        payload=struct.pack("<HHHHIqqiii",0,0x3F,0x3F,0x20,0,7,8,0,0,1)
        for kind in (0x81,0x82):
            status=decode_status(Frame(kind,9,0x40,1,payload))
            self.assertEqual(status["position"],7); self.assertTrue(status["watchdog_latched"])

    def test_failed_status_preserves_watchdog_metadata_but_not_motor_feedback(self):
        payload=struct.pack("<HHHHIqqiii",14,0,0x20,0x20,0,0,0,0,0,0)
        for kind in (0x81,0x82):
            with self.subTest(frame_type=kind):
                status=decode_status(Frame(kind,5536,0x40,1,payload))
                self.assertEqual(status["result"],14)
                self.assertTrue(status["watchdog_latched"])
                self.assertIsNone(status["position"])
                self.assertIsNone(status["running"])

    def test_failed_status_rejects_motor_feedback_validity(self):
        payload=struct.pack("<HHHHIqqiii",14,0,0x21,0x20,0,0,0,0,0,0)
        with self.assertRaisesRegex(ValueError,"valid motor feedback"):
            decode_status(Frame(0x82,5536,0x40,1,payload))

    def test_aux_unknown_state_rejected(self):
        payload=struct.pack("<H9BIi",0,4,0,0,0,0,1,1,1,1,0,0)
        with self.assertRaises(ValueError): decode_aux_status(Frame(0x81,0,0x74,0,payload))


class DiagnosticDecoderTests(unittest.TestCase):
    def blob(self):
        # Independent V1 event fixture: global reset axis FF, no legacy range bytes.
        body=bytes.fromhex("01000000 03 01 00 00") + bytes(96) + bytes(12) + b"\x00\x01"
        body += struct.pack("<IIBBHIi",9,500,2,0xFF,0,8,-1)
        return body + struct.pack("<IHHI",0x44494147,1,len(body)+12,zlib.crc32(body))

    def test_global_axis_ff_event_is_valid(self):
        decoded=decode_diagnostic_blob(self.blob(), legacy_migration=True)
        self.assertEqual(decoded["events"][0]["axis"],255)
        self.assertEqual(decoded["events"][0]["detail"],-1)
        self.assertIsNone(decoded["axes"][0]["position"])

    def schema2_blob(self, motions):
        body = struct.pack("<IBBBB", 7, 4, 0, 0, 0)
        body += bytes(96 + 24 + 12)
        body += bytes((len(motions),))
        for axis, kind in motions:
            body += struct.pack("<IIBBHqiIIi", 24, 673578, axis, kind,
                                0, 0, 0, 0, 0, 0)
        body += b"\x00"
        return body + struct.pack("<IHHI", 0x44494147, 2,
                                  len(body) + 12, zlib.crc32(body))

    def test_schema2_auxiliary_history_extensions_are_valid_global_records(self):
        decoded = decode_diagnostic_blob(self.schema2_blob(((0, 10), (0, 13))))
        self.assertEqual([item["type"] for item in decoded["motions"]], [10, 13])
        self.assertTrue(all(item["axis"] == 0 for item in decoded["motions"]))
        for kind in (11, 12):
            with self.subTest(kind=kind):
                result = decode_diagnostic_blob(self.schema2_blob(((0, kind),)))
                self.assertEqual(result["motions"][0]["type"], kind)

    def test_schema2_auxiliary_history_extensions_reject_wrong_axis(self):
        for axis, kind in ((1, 11), (4, 13), (0, 3), (4, 1)):
            blob = self.schema2_blob(((axis, kind),))
            with self.subTest(axis=axis, kind=kind), self.assertRaises(ValueError):
                decode_diagnostic_blob(blob)

    def test_bad_crc_schema_and_length_rejected(self):
        blob=self.blob()
        for index in (0,-8,-6,-1):
            bad=bytearray(blob); bad[index]^=1
            with self.subTest(index=index), self.assertRaises(ValueError): decode_diagnostic_blob(bytes(bad))

    def test_unknown_axis_and_record_type_with_correct_crc_rejected(self):
        for index,value in ((127,4),(126,5)):
            bad=bytearray(self.blob()); bad[index]=value
            bad[-4:]=struct.pack("<I",zlib.crc32(bad[:-12]))
            with self.subTest(index=index), self.assertRaises(ValueError): decode_diagnostic_blob(bytes(bad))

    def test_both_aux_outputs_active_is_feedback_fault(self):
        payload=struct.pack("<H9BIi",0,1,1,1,1,0,1,1,1,1,0,0)
        with self.assertRaises(ValueError): decode_aux_status(Frame(0x81,0,0x74,0,payload))


if __name__ == "__main__": unittest.main()
