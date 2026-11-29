"""Cross-module acceptance using only in-memory transport; never opens COM."""
from __future__ import annotations

import contextlib
import io
import json
import struct
import tempfile
import time
import unittest
import zlib
from pathlib import Path

from tests.serial_protocol_assistant import cli
from tests.serial_protocol_assistant.cli_client import ProtocolClient
from tests.serial_protocol_assistant.cli_contract import Verdict, decode_diagnostic_blob
from tests.serial_protocol_assistant.cli_report import replay_log
from tests.serial_protocol_assistant.cli_safety import SafetyGate
from tests.serial_protocol_assistant.cli_scenarios import get_cases, run_hardware
from tests.serial_protocol_assistant.cli_simulator import MemoryTransport, ScenarioDevice
from tests.serial_protocol_assistant.pipe_robot_serial_harness_stage2 import Frame, decode_frame


def wait_until(predicate, seconds=2.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return bool(predicate())


def independent_blob():
    # Native C schema sizes, not the model's serializer. Global reset uses axisFF.
    body = struct.pack("<IBBBB", 5, 4, 1, 0, 0) + bytes(96) + bytes(24) + bytes(12)
    body += b"\x00\x01" + struct.pack("<IIBBHIi", 4, 10, 2, 0xFF, 0, 1, 0)
    return body + struct.pack("<IHHI", 0x44494147, 2, 174, zlib.crc32(body) & 0xFFFFFFFF)


class UnsolicitedPeer(ScenarioDevice):
    """Independent wire stimulus. ACK response echoes without a fake GET."""
    def __init__(self):
        super().__init__()
        self.offered = False

    def handle(self, frame):
        if frame.command == 0x81:
            self.history.append(frame)
            return [Frame(0x81, frame.sequence, frame.command, frame.axis, b"\x00\x00")]
        # Override only first heartbeat stimulus; no diagnostic GET is injected.
        if frame.command == 2:
            self.history.append(frame)
            self.last_heartbeat_ms = self.now_ms
            if self.offered:
                return []
            self.offered = True
            blob = independent_blob()
            count = (len(blob) + 53) // 54
            output = []
            for index in range(count):
                part = blob[index * 54:(index + 1) * 54]
                flags = 8 | (1 if index == 0 else 0) | (2 if index + 1 == count else 0)
                payload = struct.pack("<BBHHHBB", 1, flags, 27, index, count, 2, len(part)) + part
                output.append(Frame(0x83, 100 + index, 0, 0, payload))
            return output
        return super().handle(frame)


class IntegrationTests(unittest.TestCase):
    def test_unsolicited_valid_global_reset_is_saved_without_get(self):
        with tempfile.TemporaryDirectory() as folder:
            transport = MemoryTransport(UnsolicitedPeer())
            client = ProtocolClient(transport, Path(folder), response_timeout=0.5)
            client.start()
            try:
                completed = client.wait_diagnostic(2.0)
                self.assertIsNotNone(completed)
                self.assertFalse(any(f.command in (0x80, 0x82, 3) for f in transport.device.history))
                complete = [f for f in transport.device.history
                            if f.command == 0x81 and struct.unpack("<HBH", f.payload)[1] == 2]
                self.assertEqual(len(complete), 1)
                self.assertEqual(struct.unpack("<HBH", complete[0].payload), (27, 2, 0xFFFF))
                blobs = list(Path(folder).glob("*.bin"))
                self.assertEqual(len(blobs), 1)
                self.assertEqual(blobs[0].read_bytes(), independent_blob())
                decoded = decode_diagnostic_blob(blobs[0].read_bytes())
                self.assertEqual(decoded["events"][0]["axis"], 0xFF)
                self.assertEqual(decoded["clear_unconfirmed"], 1)
                client.emergency_stop("integration cleanup")
                self.assertTrue(client.wait_stops(0.8))
            finally:
                client.close()
            self.assertTrue(transport.closed)
            frames = [decode_frame(raw) for raw in transport.writes]
            self.assertFalse(any(f.command in (0x10, 0x11, 0x20, 0x21, 0x22, 0x51, 0x70, 0x71) for f in frames))
            rows = replay_log(Path(folder) / "raw.jsonl")
            # Independent persistence/CRC validity is also checked by replay.
            self.assertTrue(any(row.case_id.startswith("replay.blob.") and row.verdict == Verdict.PASS for row in rows), rows)
            self.assertFalse(any(row.verdict == Verdict.FAIL for row in rows), rows)

    def test_native_client_query_log_replay_has_bounded_response_evidence(self):
        class QueryPeer(ScenarioDevice):
            # Keep this case about response routing, not active diagnostic transfer.
            def handle(self, frame):
                if frame.command == 2:
                    self.history.append(frame)
                    self.last_heartbeat_ms = self.now_ms
                    return []
                return super().handle(frame)
        with tempfile.TemporaryDirectory() as folder:
            transport = MemoryTransport(QueryPeer())
            client = ProtocolClient(transport, Path(folder), response_timeout=0.5)
            client.start()
            try:
                response = client.request(1, axis=2)
                self.assertEqual((response.frame_type, response.command, response.axis), (0x81, 1, 2))
                self.assertEqual(response.payload, bytes.fromhex("00000102010101"))
                client.emergency_stop("query cleanup")
                self.assertTrue(client.wait_stops(0.8))
                self.assertTrue(client.healthy)
            finally:
                client.close()
            rows = replay_log(Path(folder) / "raw.jsonl")
            self.assertTrue(rows)
            self.assertTrue(all(row.verdict == Verdict.PASS for row in rows), rows)
            events = [json.loads(line) for line in (Path(folder) / "events.jsonl").read_text().splitlines()]
            self.assertTrue(any(row.get("kind") == "stop_response" for row in events))

    def test_bench_runner_with_native_client_keeps_all_cases_and_no_motion(self):
        # The hardware runner is exercised through a real threaded client, but
        # this transport is memory-only: it creates no hardware acceptance.
        with tempfile.TemporaryDirectory() as folder:
            transport = MemoryTransport(ScenarioDevice(dc_configured=False))
            gate = SafetyGate(mode="bench")
            client = ProtocolClient(transport, Path(folder), response_timeout=0.5, safety=gate)
            client.start()
            try:
                rows = run_hardware(client, suite="protocol", mode="bench", safety=gate,
                                    confirm=lambda _: self.fail("bench requested motion authorization"))
                self.assertEqual([row.case_id for row in rows],
                                 [case.case_id for case in get_cases("protocol")])
                self.assertFalse(any(row.verdict in (Verdict.FAIL, Verdict.INCONCLUSIVE) for row in rows), rows)
                self.assertTrue(all(row.verdict == Verdict.MANUAL_REQUIRED for row in rows
                                    if row.case_id.startswith("firmware.")))
                self.assertTrue(all(row.verdict == Verdict.PASS for row in rows
                                    if row.case_id in ("protocol.device_info", "protocol.status_axes", "protocol.mode_queries", "protocol.stop_ack")))
                self.assertTrue(client.healthy)
                self.assertFalse(client.ordinary_unresolved)
                client.emergency_stop("bench integration cleanup")
                self.assertTrue(client.wait_stops(0.8))
            finally:
                client.close()
            forbidden = {3, 0x10, 0x11, 0x20, 0x21, 0x22, 0x51, 0x70, 0x71, 0x73, 0x82}
            self.assertFalse(any(frame.command in forbidden for frame in transport.device.history))
            self.assertTrue(transport.closed)

    def test_real_sim_entry_reports_only_software_acceptance(self):
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            code = cli.main(["sim", "--suite", "full", "--output-dir", folder])
            self.assertEqual(code, 0)
            report = json.loads(next(Path(folder).glob("*/report.json")).read_text(encoding="utf-8"))
            self.assertFalse(report["manifest"]["hardware_connected"])
            self.assertFalse(report["manifest"]["physical_hil_passed"])
            self.assertTrue(report["results"])
            self.assertTrue(all(row["stage"] == "sim" for row in report["results"]))
            self.assertTrue(all(row["evidence"].get("assertions", 0) > 0 for row in report["results"]))


if __name__ == "__main__":
    unittest.main()
