"""Scenario regression tests. No sockets, serial handles or physical devices."""
from __future__ import annotations

import copy
import json
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from tests.serial_protocol_assistant import cli_scenarios as scenarios
from tests.serial_protocol_assistant import pipe_robot_serial_harness_stage2 as wire
from tests.serial_protocol_assistant.cli_contract import (
    SUITES, MOTION_COMMANDS, Verdict, decode_status, decode_aux_status,
    decode_diagnostic_blob, response_result,
)
from tests.serial_protocol_assistant.cli_safety import SafetyGate, SafetyError
from tests.serial_protocol_assistant.cli_simulator import (
    ScenarioDevice, MemoryTransport, ManualClock, ScenarioStorage, ModelScheduler,
    REQUEST_SHAPES, NOT_CONFIGURED, WATCHDOG_NOT_READY, WATCHDOG_LATCHED,
    COMMUNICATION, MULTI_AXIS, INVALID_PARAMETER,
)


def request(device, cmd, axis=0, payload=b"", sequence=1):
    return device.handle(wire.Frame(wire.TYPE_REQUEST, sequence, cmd, axis, payload))


def reply(device, cmd, axis=0, payload=b""):
    return next(f for f in request(device, cmd, axis, payload) if f.frame_type == wire.TYPE_RESPONSE)


class FakeClient:
    """Caller-owned in-process protocol client; models post-TX accounting only.

    Not the production client oracle. Its diagnostic result stands in for the
    separately tested client's validated/persisted result contract.
    """
    def __init__(self, device=None, safety=None):
        self.device = device or ScenarioDevice(announce_on_heartbeat=False, dc_configured=False)
        self.safety = safety
        self.healthy = True
        self.ordinary_unresolved = False
        self.statuses = {f.axis: f for f in self.device.status_reports()}
        self.diagnostics = []
        self.calls = []
        self.stops = []
        self.silence_calls = []
        self.sent_records = []
        self.sequence = 0
        self.fail_command = None
        self.bad_status = False
        self.device.handle(wire.Frame(1, 1, 2, 0))

    def request(self, cmd, axis=0, payload=b"", timeout=None):
        if self.ordinary_unresolved:
            raise RuntimeError("ordinary unresolved")
        if self.safety:
            self.safety.check_request(cmd, axis, payload)
        self.calls.append((cmd, axis, bytes(payload)))
        if cmd == self.fail_command:
            self.ordinary_unresolved = True
            raise TimeoutError("injected timeout, outcome unknown")
        self.sequence += 1
        frames = self.device.handle(wire.Frame(1, self.sequence, cmd, axis, payload))
        if self.safety:
            self.safety.record_sent(cmd, axis, payload)
            self.sent_records.append((cmd, axis, bytes(payload)))
        response = next(f for f in frames if f.frame_type == wire.TYPE_RESPONSE)
        if cmd == 0x40:
            if self.bad_status:
                response = wire.Frame(response.frame_type, response.sequence, cmd, axis,
                                      struct.pack("<HHHHIqqiii", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))
            self.statuses[axis] = response
        return response

    def emergency_stop(self, reason):
        self.stops.append(reason)
        for cmd in (0x72, 0x31):
            self.calls.append((cmd, 0, b""))
            self.device.handle(wire.Frame(1, 100, cmd, 0))
            if self.safety:
                self.safety.record_sent(cmd, 0, b"")
                self.sent_records.append((cmd, 0, b""))

    def wait_diagnostic(self, timeout=5):
        if self.device.stream_state != "WAITING_ACK":
            return None
        decoded = decode_diagnostic_blob(self.device.stream_blob)
        decoded.update(stream_id=self.device.stream_id, persisted=True, path="FAKE_VALIDATED_IN_PROCESS.bin")
        self.diagnostics.append(decoded)
        request(self.device, 0x81, payload=struct.pack("<HBH", self.device.stream_id, 2, 0xFFFF))
        return decoded

    def set_tx_silence(self, enabled):
        self.silence_calls.append(enabled)
        if enabled:
            self.device.advance(500)
            self.statuses = {f.axis: f for f in self.device.status_reports()}
        else:
            request(self.device, 2)


class CatalogueTests(unittest.TestCase):
    def test_exact_26_command_coverage_and_described_unique_cases(self):
        cases = scenarios.get_cases()
        self.assertEqual(len(cases), len({c.case_id for c in cases}))
        self.assertEqual({cmd for c in cases for cmd in c.commands}, set(wire.COMMANDS.values()))
        self.assertEqual(len(REQUEST_SHAPES), 26)
        for case in cases:
            self.assertTrue(case.title and case.purpose and case.preconditions and case.evidence)
            self.assertIsInstance(case.commands, tuple)
            self.assertIn(case.suite, SUITES[:-1])

    def test_every_suite_is_deterministic_and_all_passes_executed_assertions(self):
        for suite in SUITES:
            with self.subTest(suite=suite):
                first = scenarios.run_simulation(suite)
                second = scenarios.run_simulation(suite)
                self.assertEqual([r.to_dict() for r in first], [r.to_dict() for r in second])
                self.assertEqual([c.case_id for c in scenarios.get_cases(suite)], [r.case_id for r in first])
                self.assertTrue(first)
                for row in first:
                    self.assertEqual(row.verdict, Verdict.PASS, f"{row.case_id}: {row.detail}")
                    self.assertGreater(row.evidence["assertions"], 0)
                    self.assertEqual(row.stage, "sim")
                    self.assertFalse(row.evidence["firmware_equivalence"])
                    self.assertEqual(row.evidence["physical_acceptance"], "NOT_TESTED")

    def test_all22_dispatch_not_just_coverage_labels(self):
        seen = []
        original = ScenarioDevice.handle
        def capture(device, frame):
            seen.append(frame.command)
            return original(device, frame)
        case = next(c for c in scenarios.get_cases() if c.case_id == "protocol.command_execution")
        checks = scenarios._Checks()
        with patch.object(ScenarioDevice, "handle", capture):
            scenarios._simulate(case, checks)
        self.assertEqual(set(seen), set(wire.COMMANDS.values()))
        self.assertGreater(checks.count, 22)

    def test_invalid_suite_rejected_and_caller_cannot_mutate_catalogue(self):
        for call in (scenarios.get_cases, scenarios.run_simulation):
            with self.assertRaises(ValueError): call("unknown")
        rows = scenarios.get_cases(); rows.clear()
        self.assertTrue(scenarios.get_cases())

    def test_simulation_output_deterministic_preserves_existing_artifact(self):
        with tempfile.TemporaryDirectory() as directory:
            rows = scenarios.run_simulation("aux", directory)
            path = Path(directory) / "simulation_cases.json"
            original = path.read_bytes()
            self.assertEqual(json.loads(original), [r.to_dict() for r in rows])
            with self.assertRaises(FileExistsError): scenarios.run_simulation("aux", directory)
            self.assertEqual(path.read_bytes(), original)

    def test_simulator_opens_no_hardware_or_sockets(self):
        with patch("socket.socket", side_effect=AssertionError("socket forbidden")), patch("time.sleep", side_effect=AssertionError("real time forbidden")):
            self.assertTrue(all(r.verdict == Verdict.PASS for r in scenarios.run_simulation()))

    def test_pass_assertions_cannot_be_disabled_or_omitted(self):
        checks = scenarios._Checks()
        with self.assertRaises(AssertionError): checks.check(False, "mandatory")
        with self.assertRaises(AssertionError): checks.rejects(lambda: None)
        with patch.object(scenarios, "_simulate", side_effect=AssertionError("injected failed assertion")):
            self.assertTrue(all(r.verdict == Verdict.FAIL for r in scenarios.run_simulation("aux")))


class IndependentWireTests(unittest.TestCase):
    def test_literal_request_vectors_are_not_roundtrip_oracles(self):
        expected = ((scenarios.STATUS_REQUEST, wire.Frame(1, 0x1234, 0x40, 2)),
                    (scenarios.HEARTBEAT_REQUEST, wire.Frame(1, 1, 2, 0)),
                    (scenarios.RELATIVE_REQUEST, wire.Frame(1, 7, 0x20, 3, struct.pack("<q", -5))))
        for raw, frame in expected:
            self.assertEqual(wire.encode_frame(frame), raw)
            self.assertEqual(wire.decode_frame(raw), frame)
        self.assertEqual(wire.crc16_modbus(b"123456789"), 0x4B37)

    def test_literal_status_axis2_signed_values_and_validity(self):
        frame = wire.decode_frame(scenarios.STATUS_RESPONSE)
        status = decode_status(frame)
        self.assertEqual((frame.axis, frame.sequence), (2, 0x1234))
        self.assertEqual((status["position"], status["encoder_position"], status["velocity"]), (-5, -5, -7))
        self.assertIs(status["target_reached"], True)
        self.assertIs(status["running"], False)

    def test_legal_diagnostic_v1_global_axis_ff_independent_crc(self):
        fixture = scenarios.DIAGNOSTIC_SCHEMA1_LEGACY
        self.assertEqual(len(fixture), 150)
        self.assertEqual(struct.unpack_from("<IHHI", fixture, len(fixture) - 12), (0x44494147, 1, 150, 0xf5101692))
        self.assertEqual(scenarios._crc32_independent(fixture[:-12]), 0xf5101692)
        decoded = decode_diagnostic_blob(fixture, legacy_migration=True)
        self.assertEqual(decoded["events"][0]["axis"], 0xFF)
        self.assertEqual(decoded["events"][0]["type"], 2)
        self.assertEqual(len(decoded["axes"]), 3)
        self.assertNotEqual(ScenarioDevice().diagnostic_blob(), fixture)
        with self.assertRaises(ValueError): decode_diagnostic_blob(bytes(range(120)))

    def test_diagnostic_corruption_schema_length_and_reserved_rejected(self):
        for index in (10, -8, -6):
            invalid = bytearray(scenarios.DIAGNOSTIC_SCHEMA2); invalid[index] ^= 1
            with self.assertRaises(ValueError): decode_diagnostic_blob(bytes(invalid))
        invalid = bytearray(scenarios.DIAGNOSTIC_SCHEMA2)
        # Event reserved word at offset128; repair CRC independently so enum/layout
        # validation (rather than generic CRC failure) must catch corruption.
        invalid[152] = 1
        invalid[-4:] = struct.pack("<I", scenarios._crc32_independent(invalid[:-12]))
        with self.assertRaises(ValueError): decode_diagnostic_blob(bytes(invalid))


class PortableModelTests(unittest.TestCase):
    def test_manual_clock_and_transport_do_not_advance_on_read(self):
        clock = ManualClock(); transport = MemoryTransport(ScenarioDevice(clock=clock))
        self.assertEqual(transport.read(), b"")
        self.assertEqual(clock.now_ms, 0)
        for invalid in (-1, 1.1, True):
            with self.assertRaises(ValueError): clock.advance(invalid)
        clock.advance(10); self.assertEqual(clock(), 0.01)
        self.assertEqual(transport.write(scenarios.STATUS_REQUEST[:5]), 5)
        self.assertEqual(transport.in_waiting, 0)
        transport.write(scenarios.STATUS_REQUEST[5:])
        parser = wire.StreamingParser(); frames = []
        while transport.in_waiting: frames.extend(parser.feed(transport.read(3)))
        self.assertEqual((frames[0].axis, frames[0].sequence), (2, 0x1234))
        self.assertEqual(clock.now_ms, 10)
        transport.close(); transport.close()
        self.assertFalse(transport.is_open)
        for action in (lambda: transport.read(), lambda: transport.write(b""), lambda: transport.advance(1)):
            with self.assertRaises(OSError): action()

    def test_watchdog_unarmed_then_500ms_and_latch_after_heartbeat(self):
        d = ScenarioDevice(); d.advance(5000)
        self.assertFalse(d.watchdog_latched)
        self.assertEqual(response_result(reply(d, 0x10, 1)), WATCHDOG_NOT_READY)
        request(d, 2); d.advance(499); self.assertFalse(d.watchdog_latched)
        d.advance(1); self.assertTrue(d.watchdog_latched)
        request(d, 2); self.assertTrue(d.watchdog_latched)
        self.assertEqual(response_result(reply(d, 0x10, 1)), WATCHDOG_LATCHED)

    def test_axis4_output_command_status_and_stop_brake(self):
        d = ScenarioDevice(announce_on_heartbeat=False)
        request(d, 2)
        forward = reply(d, 0x75, 4, struct.pack("<BH", 1, 1000))
        self.assertEqual(response_result(forward), 0)
        status = decode_status(d._status(4, 2))
        self.assertEqual((status["output_mode"], status["applied_duty_permille"]), (1, 1000))
        self.assertTrue(status["output_is_commanded_state"])

        invalid = reply(d, 0x75, 4, struct.pack("<BH", 3, 1))
        self.assertNotEqual(response_result(invalid), 0)
        self.assertEqual(response_result(reply(d, 0x30, 4)), 0)
        stopped = decode_status(d._status(4, 3))
        self.assertEqual((stopped["output_mode"], stopped["applied_duty_permille"]), (3, 0))

    def test_large_advance_preserves_retry_deadlines_only_failed_two_total(self):
        d = ScenarioDevice(); d.stop_results = {2: (COMMUNICATION, 0), 3: (COMMUNICATION, COMMUNICATION)}
        request(d, 2); d.advance(5000)
        self.assertEqual(d.stop_attempts, {1: 1, 2: 2, 3: 2, 4: 1})
        self.assertEqual([(s["axis"], s["at_ms"]) for s in d.stop_trace], [(1, 500), (2, 500), (3, 500), (4, 500), (2, 600), (3, 600)])
        self.assertEqual(response_result(reply(d, 3)), WATCHDOG_NOT_READY)
        request(d, 2); self.assertEqual(response_result(reply(d, 3)), 0)
        self.assertFalse(d.watchdog_latched)
        self.assertEqual(d.stop_attempts, {1: 0, 2: 0, 3: 0, 4: 0})
        self.assertEqual(d.retry_due, {})

    def test_aux_deadtime_both_directions_reverse_priority_stop_interrupt(self):
        d = ScenarioDevice(); request(d, 2)
        reply(d, 0x70); reply(d, 0x71)
        self.assertEqual(d.aux_motion, 0)
        d.advance(99); self.assertEqual(d.aux_motion, 0)
        d.advance(1); self.assertEqual(d.aux_motion, 2)
        reply(d, 0x70); d.advance(100); self.assertEqual(d.aux_motion, 1)
        reply(d, 0x71); reply(d, 0x72); d.advance(100)
        self.assertEqual((d.aux_motion, d.aux_requested, d.aux_deadline), (0, 0, None))
        d.set_aux_group(forward=True, reverse=True); self.assertEqual(d.aux_motion, 2)
        d.set_aux_group(forward=True, reverse=True, stop=True); self.assertEqual(d.aux_motion, 0)

    def test_reboot_never_restores_light_motor_or_aux(self):
        d = ScenarioDevice(); request(d, 2)
        reply(d, 0x10, 1); reply(d, 0x70); reply(d, 0x73, payload=b"\x01")
        before = len(d.store.state["events"])
        d.reboot(); request(d, 2)
        self.assertFalse(d.light_on)
        self.assertFalse(d.axes[1].enabled)
        self.assertEqual(d.aux_motion, 0)
        self.assertEqual(len(d.store.state["events"]), before + 1)
        self.assertEqual(d.store.state["events"][0]["axis"], 0xFF)

    def test_storage_journal_failures_crc_half_commit_and_rings(self):
        for fault in ("write", "half_commit", "crc"):
            with self.subTest(fault=fault):
                store = ScenarioStorage(); store.record_event(0, 2)
                saved = copy.deepcopy(store.state)
                if fault == "crc":
                    self.assertTrue(store.record_event(1, 1, axis=1)); store.corrupt_latest_crc()
                else:
                    store.next_failure = fault
                    self.assertFalse(store.record_event(1, 1, axis=1))
                    self.assertEqual(store.state, saved)
                self.assertEqual(store.recover(), saved)
        store = ScenarioStorage()
        for n in range(12): store.record_event(n, 1, axis=1, code=n)
        for n in range(5): store.record_motion(n, 1, 1, position=n)
        self.assertEqual([r["code"] for r in store.state["events"]], list(range(11, 3, -1)))
        self.assertEqual([r["position"] for r in store.state["motions"]], [4, 3])

    def test_model_policy_reservation_and_fifo_are_not_firmware_evidence(self):
        q = ModelScheduler(2, 3)
        for n in range(3): self.assertTrue(q.enqueue(n))
        self.assertFalse(q.enqueue(3))
        self.assertEqual(q.drain(), [0, 1]); self.assertEqual(q.drain(), [2])
        self.assertTrue(q.reserve_response()); self.assertFalse(q.reserve_response())
        q.release_response(); self.assertTrue(q.reserve_response())
        for row in scenarios.run_simulation():
            if row.case_id.startswith("firmware."):
                self.assertEqual(row.stage, "sim")
                self.assertEqual(row.evidence["required_external_stage"], "firmware_ctest/HIL")
                self.assertFalse(row.evidence["firmware_equivalence"])


class HardwareBoundariesTests(unittest.TestCase):
    def rows(self, client, suite="full", **kwargs):
        return {r.case_id: r for r in scenarios.run_hardware(client, suite, **kwargs)}

    def test_full_bench_returns_every_spec_and_never_illegal_motion(self):
        client = FakeClient()
        rows = self.rows(client)
        self.assertEqual(set(rows), {c.case_id for c in scenarios.get_cases()})
        self.assertTrue(client.calls)
        self.assertTrue(all(cmd in scenarios.BENCH_COMMANDS for cmd, _, _ in client.calls))
        self.assertFalse({cmd for cmd, _, _ in client.calls} & (set(MOTION_COMMANDS) | {2, 3, 0x73, 0x82}))
        for row in rows.values():
            if row.verdict == Verdict.PASS:
                self.assertGreater(row.evidence["assertions"], 0)
                self.assertNotEqual(row.stage, "physical_hil")
            if row.case_id.startswith("firmware."):
                self.assertEqual(row.verdict, Verdict.MANUAL_REQUIRED)
                self.assertEqual(row.stage, "firmware_ctest")
                self.assertIn("firmware_ctest/HIL", row.evidence["required_external_stage"])
        self.assertEqual(rows["motor.axis1"].verdict, Verdict.BLOCKED)
        self.assertEqual(rows["aux.light"].verdict, Verdict.BLOCKED)

    def test_stop_ack_not_configured_is_protocol_pass_not_stop_acceptance(self):
        client = FakeClient()
        row = self.rows(client, "protocol")["protocol.stop_ack"]
        self.assertEqual(row.verdict, Verdict.PASS)
        self.assertEqual(row.stage, "protocol_hw")
        self.assertEqual(row.evidence["protocol_completion"], "PASS")
        self.assertEqual(row.evidence["stop_all"]["result"], MULTI_AXIS)
        self.assertEqual(row.evidence["stop_all"]["axis_results"],
                         {1: 0, 2: 0, 3: 0, 4: NOT_CONFIGURED})
        self.assertFalse(row.evidence["aggregate_all_axes_success"])
        self.assertEqual(row.evidence["driver_acceptance"], "MANUAL_REQUIRED")
        self.assertEqual(row.evidence["physical_acceptance"], "MANUAL_REQUIRED")
        self.assertIn("Protocol PASS", row.detail)
        self.assertIn("no physical stop is claimed", row.detail)
        self.assertNotIn("stop_feedback", row.evidence)

    def test_response_routing_never_queries_axis4_get_status(self):
        client = FakeClient()
        row = self.rows(client, "protocol")["protocol.response_routing"]
        self.assertNotEqual(row.verdict, Verdict.FAIL)
        self.assertFalse(any(command == 0x40 and axis == 4
                             for command, axis, _ in client.calls))
        self.assertEqual(row.evidence["axis4_periodic"],
                         "not_observed_no_GET_STATUS4_or_fabricated_feedback")

    def test_missing_profile_blocks_all_motion_without_guessed_defaults(self):
        client = FakeClient()
        rows = self.rows(client, "motor", mode="motion", confirm=lambda _: True)
        for axis in (1, 2, 3): self.assertEqual(rows[f"motor.axis{axis}"].verdict, Verdict.BLOCKED)
        self.assertFalse(any(cmd in MOTION_COMMANDS for cmd, _, _ in client.calls))

    def test_missing_aux_and_storage_not_configured_block_not_pass(self):
        device = ScenarioDevice(aux_configured=False, storage_configured=False, announce_on_heartbeat=False)
        rows = self.rows(FakeClient(device))
        for cid in ("aux.status", "aux.not_configured", "diagnostic.snapshot", "diagnostic.transfer", "storage.not_configured"):
            self.assertEqual(rows[cid].verdict, Verdict.BLOCKED, rows[cid].detail)
            self.assertIn("NOT_CONFIGURED", rows[cid].detail)

    def test_not_configured_on_mandatory_motor_feedback_blocks(self):
        client = FakeClient()
        original = client.request
        def missing(cmd, axis=0, payload=b""):
            if cmd == 0x40:
                client.calls.append((cmd, axis, payload))
                return wire.Frame(wire.TYPE_RESPONSE, 1, cmd, axis, struct.pack("<H", NOT_CONFIGURED))
            return original(cmd, axis, payload)
        client.request = missing
        row = self.rows(client, "protocol")["protocol.status_axes"]
        self.assertEqual(row.verdict, Verdict.BLOCKED)

    def test_denied_confirmation_no_motion_transmitted(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        rows = self.rows(client, "motor", mode="motion", safety=gate, confirm=lambda _: False)
        self.assertTrue(all(rows[f"motor.axis{a}"].verdict == Verdict.BLOCKED for a in (1, 2, 3)))
        self.assertFalse(any(cmd in MOTION_COMMANDS for cmd, _, _ in client.calls))

    def test_invalid_feedback_blocks_instead_of_manufacturing_baseline(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate); client.bad_status = True
        rows = self.rows(client, "motor", mode="motion", safety=gate, confirm=lambda _: True)
        self.assertTrue(all(rows[f"motor.axis{a}"].verdict == Verdict.BLOCKED for a in (1, 2, 3)))
        self.assertFalse(any(cmd in MOTION_COMMANDS for cmd, _, _ in client.calls))

    def test_velocity_profile_first_fresh_each_action_and_record_once(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        confirmations = []
        def confirm(prompt): confirmations.append(prompt); return True
        rows = self.rows(client, "motor", mode="motion", safety=gate, confirm=confirm)
        for axis in (1, 2, 3):
            row = rows[f"motor.axis{axis}"]
            self.assertEqual(row.verdict, Verdict.PASS, row.detail)
            self.assertEqual(row.stage, "driver_feedback")
            self.assertEqual(row.evidence["physical_acceptance"], "MANUAL_REQUIRED")
            actions = [(i, cmd, payload) for i, (cmd, a, payload) in enumerate(client.calls) if a == axis and cmd in MOTION_COMMANDS]
            self.assertEqual([cmd for _, cmd, _ in actions], [0x22, 0x10, 0x20])
            self.assertEqual(actions[0][2], struct.pack("<i", gate.profile["axes"][str(axis)]["test_velocity"]))
            for i, cmd, payload in actions:
                self.assertEqual(client.calls[i - 1][:2], (0x40, axis))
                self.assertEqual(client.sent_records.count((cmd, axis, payload)), 1)
        self.assertEqual(len(confirmations), 6)
        self.assertFalse(any(cmd in (3, 0x11, 0x51, 0x82) for cmd, _, _ in client.calls))

    def test_baseline_changed_after_confirmation_blocks(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        confirmations = 0
        def confirm(prompt):
            nonlocal confirmations
            confirmations += 1
            if confirmations == 2: client.device.axes[1].position += 1
            return True
        rows = self.rows(client, "motor", mode="motion", safety=gate, confirm=confirm)
        self.assertEqual(rows["motor.axis1"].verdict, Verdict.BLOCKED)
        self.assertFalse(any(cmd == 0x20 and axis == 1 for cmd, axis, _ in client.calls))

    def test_stop_ok_with_missing_stable_feedback_not_pass(self):
        profile = scenarios._profile_fixture()
        for axis in profile["axes"].values():
            axis.update(stop_timeout_ms=10, stable_observation_ms=5)
        gate = SafetyGate(profile, "motion"); client = FakeClient(safety=gate)
        original = client.request
        def never_stopped(cmd, axis=0, payload=b"", timeout=None):
            response = original(cmd, axis, payload, timeout=timeout)
            if cmd == 0x30: client.bad_status = True
            return response
        client.request = never_stopped
        row = self.rows(client, "motor", mode="motion", safety=gate, confirm=lambda _: True)["motor.axis1"]
        self.assertNotEqual(row.verdict, Verdict.PASS)
        self.assertIn("feedback", row.detail)
        self.assertFalse(any(cmd == 0x20 for cmd, _, _ in client.calls))

    def test_tx_silence_operator_confirmed_keeps_rx_no_auto_clear(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        row = self.rows(client, "watchdog", mode="motion", safety=gate, confirm=lambda _: True)["watchdog.tx_silence"]
        self.assertEqual(row.verdict, Verdict.PASS, row.detail)
        self.assertEqual(client.silence_calls, [True, False])
        self.assertEqual(row.stage, "driver_feedback")
        self.assertIn("NOT proven", row.detail)
        self.assertFalse(any(cmd in (3, 0x82) for cmd, _, _ in client.calls))
        self.assertTrue(client.device.watchdog_latched)

    def test_unconfirmed_fault_has_no_silence_or_reset(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        row = self.rows(client, "watchdog", mode="motion", safety=gate, confirm=lambda _: False)["watchdog.tx_silence"]
        self.assertEqual(row.verdict, Verdict.BLOCKED)
        self.assertEqual(client.silence_calls, [])
        reboot = self.rows(client, "reboot")
        self.assertTrue(all(row.verdict == Verdict.MANUAL_REQUIRED for row in reboot.values()))
        self.assertTrue(all("Manual" in row.detail or "manual" in row.detail for row in reboot.values()))

    def test_unresolved_unhealthy_and_timeout_each_selected_row_survives(self):
        for kind in ("unresolved", "unhealthy", "timeout"):
            with self.subTest(kind=kind):
                client = FakeClient()
                if kind == "unresolved": client.ordinary_unresolved = True
                elif kind == "unhealthy": client.healthy = False
                else: client.fail_command = 1
                rows = self.rows(client, "protocol")
                self.assertEqual(set(rows), {c.case_id for c in scenarios.get_cases("protocol")})
                self.assertEqual(rows["protocol.device_info"].verdict, Verdict.INCONCLUSIVE)
                self.assertFalse(any(cmd in MOTION_COMMANDS for cmd, _, _ in client.calls))

    def test_aux_serial_outputs_do_not_prove_interlock_or_mechanical_stop(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        rows = self.rows(client, "aux", mode="motion", safety=gate, confirm=lambda _: True)
        for cid in ("aux.direction_deadtime", "aux.stop_interrupt"):
            self.assertEqual(rows[cid].verdict, Verdict.MANUAL_REQUIRED, rows[cid].detail)
            self.assertEqual(rows[cid].stage, "physical_hil")
            self.assertGreater(rows[cid].evidence["assertions"], 0)
        self.assertEqual(rows["aux.light"].verdict, Verdict.PASS)
        self.assertFalse(client.device.light_on)

    def test_invalid_mode_and_cross_client_gate_rejected(self):
        with self.assertRaises(ValueError): scenarios.run_hardware(FakeClient(), mode="unknown")
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        other = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=other)
        row = self.rows(client, "motor", mode="motion", safety=gate, confirm=lambda _: True)["motor.axis1"]
        self.assertEqual(row.verdict, Verdict.BLOCKED)
        self.assertFalse(any(cmd in MOTION_COMMANDS for cmd, _, _ in client.calls))


class MemoryEngineIntegrationTests(unittest.TestCase):
    def test_first_heartbeat_announces_valid_diag_immediately_without_get(self):
        d = ScenarioDevice()
        emitted = request(d, 2)
        self.assertEqual(len(emitted), 1)
        self.assertEqual(emitted[0].frame_type, wire.TYPE_DIAGNOSTIC)
        self.assertEqual(d.now_ms, 0)
        self.assertEqual(request(d, 2), [])
        self.assertEqual(d.stream_blob, scenarios.DIAGNOSTIC_SCHEMA2)
        d.reboot()
        self.assertEqual(request(d, 2)[0].frame_type, wire.TYPE_DIAGNOSTIC)

    def test_real_engine_memory_transport_rx_and_persistence_no_hardware(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        with tempfile.TemporaryDirectory() as directory:
            transport = MemoryTransport(ScenarioDevice())
            client = ProtocolClient(transport, directory, response_timeout=0.5)
            try:
                client.start()
                diagnostic = client.wait_diagnostic(timeout=2.0)
                self.assertIsInstance(diagnostic, dict)
                self.assertTrue(diagnostic["persisted"])
                self.assertEqual(diagnostic["schema_version"], 2)
                self.assertEqual(diagnostic["events"][0]["axis"], 0xFF)
                raw = Path(diagnostic["path"]).read_bytes()
                self.assertEqual(raw, scenarios.DIAGNOSTIC_SCHEMA2)
                frame = client.request(0x40, 2)
                self.assertEqual(decode_status(frame)["axis"], 2)
                self.assertTrue(client.healthy)
                self.assertFalse(any(f.command == 0x80 for f in transport.device.history))
            finally:
                client.close()
            self.assertTrue(transport.closed)
            self.assertFalse(any(f.command in (3, 0x82) for f in transport.device.history))


class FinalBoundaryRegressionTests(unittest.TestCase):
    def spec(self, case_id):
        return next(case for case in scenarios.get_cases() if case.case_id == case_id)

    def run_one(self, client, case_id, **kwargs):
        case = self.spec(case_id)
        with patch.object(scenarios, "get_cases", return_value=[case]):
            return scenarios.run_hardware(client, suite=case.suite, **kwargs)[0]

    def test_new_no_get_and_empty_rows_are_manifested_and_assertion_backed(self):
        cases = {case.case_id: case for case in scenarios.get_cases("diagnostic")}
        self.assertIn("diagnostic.proactive_no_get", cases)
        self.assertIn("diagnostic.empty", cases)
        self.assertNotIn(0x80, cases["diagnostic.proactive_no_get"].commands)
        rows = {row.case_id: row for row in scenarios.run_simulation("diagnostic")}
        for name in ("diagnostic.proactive_no_get", "diagnostic.empty"):
            self.assertEqual(rows[name].verdict, Verdict.PASS, rows[name].detail)
            self.assertGreater(rows[name].evidence["assertions"], 5)
            self.assertEqual(rows[name].stage, "sim")

    def test_every_user_facing_spec_field_has_chinese_guidance(self):
        for case in scenarios.get_cases():
            for name in ("title", "purpose", "preconditions", "evidence"):
                self.assertTrue(any("\u4e00" <= char <= "\u9fff" for char in getattr(case, name)),
                                (case.case_id, name))
        for axis in (1, 2, 3):
            self.assertIn("0x11", self.spec(f"motor.axis{axis}").purpose)
            self.assertIn("0x21", self.spec(f"motor.axis{axis}").purpose)
        self.assertIn("人工", self.spec("motor.modes").purpose)

    def test_client_races_slots_and_save_failure_have_separate_unclaimed_test_evidence(self):
        import ast
        source = Path(__file__).with_name("test_cli_client.py").read_text(encoding="utf-8")
        methods = {node.name for node in ast.walk(ast.parse(source)) if isinstance(node, ast.FunctionDef)}
        rows = {row.case_id: row for row in scenarios.run_simulation()}
        for case_id in ("protocol.command_execution", "protocol.safety_lease", "diagnostic.transfer",
                        "diagnostic.proactive_no_get", "watchdog.tx_silence"):
            reference = rows[case_id].evidence["client_engine_evidence"]
            self.assertEqual(reference["status"], "REQUIRES_SEPARATE_SELF_TEST_RUN")
            self.assertIs(reference["executed_by_this_runner"], False)
            self.assertEqual(reference["test_module"], "tests.serial_protocol_assistant.test_cli_client")
            self.assertTrue(set(reference["tests"]).issubset(methods))
            self.assertGreaterEqual(len(reference["tests"]), 16)

    def test_native_mode_enum_exactly_0_1_4_5_not_range5(self):
        d = ScenarioDevice(announce_on_heartbeat=False)
        request(d, 2)
        for axis in (1, 2):
            for value in (0, 1, 4, 5):
                self.assertEqual(response_result(reply(d, 0x51, axis, bytes((value,)))), 0)
                self.assertEqual(reply(d, 0x50, axis).payload, bytes((0, 0, value)))
            for value in (2, 3, 6, 255):
                self.assertEqual(response_result(reply(d, 0x51, axis, bytes((value,)))), scenarios.RANGE)
                self.assertEqual(reply(d, 0x50, axis).payload, b"\x00\x00\x05")
        self.assertEqual(response_result(reply(d, 0x50, 3)), scenarios.NOT_SUPPORTED)

    def test_hardware_mode5_accepted_but_mode2_cannot_pass(self):
        d = ScenarioDevice(announce_on_heartbeat=False)
        d.axes[1].mode = d.axes[2].mode = 5
        row = self.run_one(FakeClient(d), "protocol.mode_queries")
        self.assertEqual(row.verdict, Verdict.PASS, row.detail)
        d.axes[1].mode = 2
        row = self.run_one(FakeClient(d), "protocol.mode_queries")
        self.assertEqual(row.verdict, Verdict.FAIL)

    def test_proactive_eligibility_requires_unconfirmed_nonempty_configured_history(self):
        confirmed = ScenarioDevice()
        self.assertEqual(confirmed.store.clear(1), scenarios.CLEAR_PENDING)
        self.assertEqual(confirmed.store.clear(2), 0)
        self.assertTrue(confirmed.store.state["events"])
        self.assertEqual(request(confirmed, 2), [])
        empty = ScenarioDevice(); empty.store = ScenarioStorage()
        self.assertEqual(request(empty, 2), [])
        missing = ScenarioDevice(storage_configured=False)
        self.assertEqual(request(missing, 2), [])
        invalid = ScenarioDevice()
        self.assertEqual(response_result(request(invalid, 2, payload=b"bad")[0]), scenarios.INVALID_LENGTH)
        self.assertIsNone(invalid.last_heartbeat_ms)
        self.assertFalse(invalid._announcement_sent)
        self.assertEqual(request(invalid, 2)[0].frame_type, wire.TYPE_DIAGNOSTIC)

    def test_empty_metadata_is_literal_storage_state2_not_state1(self):
        d = ScenarioDevice(); d.store = ScenarioStorage()
        transport = MemoryTransport(d)
        transport.write(scenarios.HEARTBEAT_REQUEST)
        self.assertEqual(transport.read(4096), b"")
        frames = request(d, 0x80, payload=b"\x02\x00")
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, bytes.fromhex("000000000000000002"))
        self.assertNotEqual(d.stream_state, "WAITING_ACK")
        self.assertFalse(d.stream_blob)
        transport.close()

    def test_hardware_empty_is_pass_only_for_existing_empty_store_without_clear(self):
        d = ScenarioDevice(announce_on_heartbeat=False); d.store = ScenarioStorage()
        client = FakeClient(d)
        row = self.run_one(client, "diagnostic.empty")
        self.assertEqual(row.verdict, Verdict.PASS, row.detail)
        self.assertEqual(row.stage, "protocol_hw")
        self.assertEqual(row.evidence["commands"], [0x80])
        self.assertEqual(client.calls, [(0x80, 0, b"\x02\x00")])
        self.assertEqual(d.store.state["events"], [])
        nonempty = FakeClient()
        row = self.run_one(nonempty, "diagnostic.empty")
        self.assertEqual(row.verdict, Verdict.SKIP)
        self.assertFalse(any(cmd in (3, 0x82) for cmd, _, _ in nonempty.calls))
        missing = FakeClient(ScenarioDevice(storage_configured=False))
        self.assertEqual(self.run_one(missing, "diagnostic.empty").verdict, Verdict.BLOCKED)

    def test_no_get_hardware_requires_provenance_and_never_requests_get(self):
        client = FakeClient()
        row = self.run_one(client, "diagnostic.proactive_no_get")
        self.assertEqual(row.verdict, Verdict.INCONCLUSIVE)
        self.assertEqual(client.calls, [])
        client.events = [{"kind": "started"}, {"kind": "tx_raw", "command": 0x80}]
        row = self.run_one(client, "diagnostic.proactive_no_get")
        self.assertEqual(row.verdict, Verdict.INCONCLUSIVE)
        self.assertEqual(client.calls, [])
        self.assertEqual(row.evidence["commands"], [])

    def test_real_client_no_get_case_asserts_file_and_complete_session_audit(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        with tempfile.TemporaryDirectory() as directory:
            transport = MemoryTransport(ScenarioDevice())
            client = ProtocolClient(transport, directory, response_timeout=0.5)
            client.start()
            try:
                row = self.run_one(client, "diagnostic.proactive_no_get")
                self.assertEqual(row.verdict, Verdict.PASS, row.detail)
                self.assertEqual(row.stage, "protocol_hw")
                self.assertEqual(set(row.evidence["commands"]), {2, 0x81})
                self.assertGreater(row.evidence["assertions"], 5)
                self.assertEqual(row.evidence["provenance"], "SESSION_START_HB_RX_COMPLETE_WITHOUT_GET")
                self.assertEqual(Path(row.evidence["diagnostic"]["path"]).read_bytes(), scenarios.DIAGNOSTIC_SCHEMA2)
                self.assertFalse(any(frame.command == 0x80 for frame in transport.device.history))
            finally:
                client.close()

    def test_axis_selector_runs_only_selected_axis_and_preserves_full_default_manifest(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        rows = scenarios.run_hardware(client, "motor", "motion", gate, lambda _: True, axes=(2,))
        self.assertEqual([row.case_id for row in rows], ["motor.axis2"])
        self.assertEqual(rows[0].verdict, Verdict.PASS, rows[0].detail)
        self.assertTrue(any(cmd == 0x20 and axis == 2 for cmd, axis, _ in client.calls))
        self.assertFalse(any(cmd in MOTION_COMMANDS and axis in (1, 3) for cmd, axis, _ in client.calls))
        defaults = scenarios.run_hardware(FakeClient(), "motor")
        self.assertEqual([row.case_id for row in defaults], [spec.case_id for spec in scenarios.get_cases("motor")])

    def test_invalid_axis_selection_fails_before_any_hardware_request(self):
        for suite, axes in (("full", (1,)), ("motor", (True,)), ("motor", (0,)),
                            ("motor", (4,)), ("motor", (1, 1)), ("motor", []), ("motor", "2")):
            client = FakeClient()
            with self.assertRaises(ValueError): scenarios.run_hardware(client, suite, axes=axes)
            self.assertEqual(client.calls, [])

    def test_actual_hardware_command_coverage_never_credits_unexecuted_disable_absolute_or_mode(self):
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = FakeClient(safety=gate)
        row = self.run_one(client, "motor.axis1", mode="motion", safety=gate, confirm=lambda _: True)
        self.assertEqual(row.verdict, Verdict.PASS, row.detail)
        self.assertIn(0x11, row.evidence["case_commands"])
        self.assertIn(0x21, row.evidence["case_commands"])
        self.assertFalse(set(row.evidence["commands"]) & {0x11, 0x21, 0x51})
        self.assertEqual(row.evidence["required_manual_commands"], [0x11, 0x21])
        self.assertEqual(row.evidence["manual_command_verdict"], "MANUAL_REQUIRED")
        self.assertEqual(row.evidence["physical_acceptance"], "MANUAL_REQUIRED")
        self.assertEqual(row.stage, "driver_feedback")
        self.assertEqual(set(row.evidence["commands"]), set(row.evidence["asserted_commands"]))
        mode = self.run_one(FakeClient(), "motor.modes")
        self.assertEqual(mode.verdict, Verdict.MANUAL_REQUIRED)
        self.assertEqual(mode.evidence["commands"], [])
        self.assertEqual(mode.evidence["required_manual_commands"], [0x51])

    def test_aux_off_cleanup_failure_is_inconclusive_with_attempt_and_error_trace(self):
        class CleanupFails(FakeClient):
            light_writes = 0
            def request(self, cmd, axis=0, payload=b""):
                if cmd == 0x73:
                    self.light_writes += 1
                    if self.light_writes == 3:
                        raise TimeoutError("cleanup OFF response lost")
                return super().request(cmd, axis, payload)
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = CleanupFails(safety=gate)
        row = self.run_one(client, "aux.light", mode="motion", safety=gate, confirm=lambda _: True)
        self.assertEqual(row.verdict, Verdict.INCONCLUSIVE)
        self.assertEqual(row.evidence["light_cleanup"], "FAILED_OR_UNPROVEN")
        self.assertIn("cleanup OFF", row.evidence["light_cleanup_error"])
        self.assertEqual(row.evidence["attempted_commands"].count(0x73), 3)
        self.assertEqual(row.evidence["executed_commands"].count(0x73), 2)
        self.assertEqual(row.evidence["request_errors"][-1]["command"], 0x73)
        self.assertEqual(row.evidence["request_errors"][-1]["tx_outcome"], "UNKNOWN")
        self.assertTrue(client.stops)

    def test_cleanup_off_ack_without_off_status_is_not_pass(self):
        class CleanupLies(FakeClient):
            light_writes = 0
            def request(self, cmd, axis=0, payload=b""):
                if cmd == 0x73: self.light_writes += 1
                if cmd == 0x74 and self.light_writes == 3:
                    self.device.light_on = True
                return super().request(cmd, axis, payload)
        gate = SafetyGate(scenarios._profile_fixture(), "motion")
        client = CleanupLies(safety=gate)
        row = self.run_one(client, "aux.light", mode="motion", safety=gate, confirm=lambda _: True)
        self.assertEqual(row.verdict, Verdict.INCONCLUSIVE)
        self.assertEqual(row.evidence["light_cleanup"], "FAILED_OR_UNPROVEN")

    def test_permission_error_is_blocked_not_oserror_inconclusive(self):
        class Refused(FakeClient):
            def request(self, cmd, axis=0, payload=b""):
                raise PermissionError("operator policy")
        row = self.run_one(Refused(), "protocol.device_info")
        self.assertEqual(row.verdict, Verdict.BLOCKED)
        self.assertEqual(row.evidence["commands"], [])
        self.assertEqual(row.evidence["attempted_commands"], [1])

    def test_unexpected_client_exception_keeps_every_selected_result_row(self):
        class Malformed(FakeClient):
            def request(self, cmd, axis=0, payload=b""):
                raise TypeError("malformed external client")
        rows = scenarios.run_hardware(Malformed(), "full")
        self.assertEqual([row.case_id for row in rows], [case.case_id for case in scenarios.get_cases()])
        info = next(row for row in rows if row.case_id == "protocol.device_info")
        self.assertEqual(info.verdict, Verdict.INCONCLUSIVE)
        self.assertIn("TypeError", info.detail)




class NativeReservationRegressionTests(unittest.TestCase):
    """Exercise the frozen client's arbiter, never change its slot engine."""

    def info_case(self):
        return next(c for c in scenarios.get_cases("protocol") if c.case_id == "protocol.device_info")

    def test_active_timely_diagnostic_ack_queues_query_without_false_inconclusive(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        ack_started, release_ack, request_started = (threading.Event() for _ in range(3))

        class HeldAckTransport(MemoryTransport):
            held = False

            def write(self, data):
                frame, = wire.StreamingParser().feed(bytes(data))
                if frame.command == 0x81 and not self.held:
                    self.held = True
                    ack_started.set()
                    if not release_ack.wait(2.0):
                        raise TimeoutError("test ACK hold exceeded finite bound")
                return super().write(data)

        with tempfile.TemporaryDirectory() as directory:
            transport = HeldAckTransport(ScenarioDevice())
            # Prime a legal asynchronous diagnostic without a client GET. Disable
            # realtime heartbeat in this slot test; no sleeps or virtual ticks.
            transport.write(wire.encode_frame(wire.Frame(1, 65000, 2, 0)))
            client = ProtocolClient(transport, directory, heartbeat=False, response_timeout=1.0)
            rows, errors, occupied_at_entry = [], [], []
            original_request = client.request

            def observed_request(command, axis, payload):
                occupied_at_entry.append(client.ordinary_unresolved)
                request_started.set()
                return original_request(command, axis, payload)

            def run():
                try:
                    rows.extend(scenarios.run_hardware(client, suite="protocol", mode="bench"))
                except Exception as exc:
                    errors.append(exc)

            worker = None
            try:
                client.start()
                self.assertTrue(ack_started.wait(1.0), "native ACK must occupy the ordinary slot")
                self.assertTrue(client.ordinary_unresolved)
                with patch.object(client, "request", side_effect=observed_request), \
                        patch.object(scenarios, "get_cases", return_value=[self.info_case()]):
                    worker = threading.Thread(target=run, daemon=True)
                    worker.start()
                    try:
                        self.assertTrue(request_started.wait(0.5), "runner must delegate occupied ACK to the safe arbiter")
                    finally:
                        release_ack.set()
                    worker.join(2.0)
                    self.assertFalse(worker.is_alive())
                self.assertFalse(errors, errors)
                self.assertEqual(occupied_at_entry, [True])
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0].verdict, Verdict.PASS, rows)
                self.assertGreater(rows[0].evidence["assertions"], 0)
                self.assertEqual(rows[0].evidence["ordinary_slot_occupied_before_request"], [1])
                self.assertEqual(rows[0].evidence["attempted_commands"], [1])
                self.assertEqual(rows[0].evidence["asserted_commands"], [1])
                self.assertEqual(sum(f.command == 1 for f in transport.device.history), 1)
                self.assertFalse(any(f.command in MOTION_COMMANDS for f in transport.device.history))
            finally:
                release_ack.set()
                client.close()
                if worker is not None:
                    worker.join(2.0)

    def test_native_expired_business_slot_never_transmits_new_business_or_auto_retry(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient

        class LostStatusTransport(MemoryTransport):
            def __init__(self):
                super().__init__(ScenarioDevice(announce_on_heartbeat=False))
                self.business_writes = []

            def write(self, data):
                frame, = wire.StreamingParser().feed(bytes(data))
                if frame.command not in (2, 0x31, 0x72):
                    self.business_writes.append((frame.command, frame.axis))
                if frame.command == 0x40:
                    return len(data)  # Full TX with no response: reserve, never retry.
                return super().write(data)

        with tempfile.TemporaryDirectory() as directory:
            transport = LostStatusTransport()
            client = ProtocolClient(transport, directory, heartbeat=False, response_timeout=0.05)
            try:
                client.start()
                with self.assertRaises(TimeoutError):
                    client.request(0x40, 1)
                self.assertTrue(client.ordinary_unresolved)
                self.assertFalse(client.healthy)
                before = list(transport.business_writes)
                rows = scenarios.run_hardware(client, suite="protocol", mode="bench")
                self.assertEqual({r.case_id for r in rows}, {c.case_id for c in scenarios.get_cases("protocol")})
                self.assertEqual(transport.business_writes, before)
                self.assertEqual(before, [(0x40, 1)])
                info = next(r for r in rows if r.case_id == "protocol.device_info")
                self.assertEqual(info.verdict, Verdict.INCONCLUSIVE)
                self.assertEqual(info.evidence["attempted_commands"], [])
                self.assertEqual(info.evidence["commands"], [])
            finally:
                client.close()

    def test_missing_ordinary_slot_api_still_fails_closed_without_query(self):
        client = FakeClient()
        del client.ordinary_unresolved
        with patch.object(scenarios, "get_cases", return_value=[self.info_case()]):
            rows = scenarios.run_hardware(client)
        self.assertEqual(rows[0].verdict, Verdict.INCONCLUSIVE)
        self.assertEqual(rows[0].evidence["attempted_commands"], [])
        self.assertFalse(any(cmd not in (0x31, 0x72) for cmd, _, _ in client.calls))


if __name__ == "__main__":
    unittest.main()
