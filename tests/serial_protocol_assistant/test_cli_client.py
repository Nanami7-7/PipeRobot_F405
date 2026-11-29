"""Simulation-only client regressions. No serial hardware is ever opened."""
from __future__ import annotations
import collections
from contextlib import contextmanager
import json
from pathlib import Path
import socket
import struct
import tempfile
import threading
import time
import types
import unittest
from unittest import mock
import zlib

from tests.serial_protocol_assistant import cli_client as engine
from tests.serial_protocol_assistant.cli_client import ProtocolClient, SocketTransport
from tests.serial_protocol_assistant.cli_contract import decode_diagnostic_blob
from tests.serial_protocol_assistant.cli_safety import SafetyGate
from tests.serial_protocol_assistant.pipe_robot_serial_harness_stage2 import (
    ACK_ABORT, ACK_COMPLETE, ACK_NACK, ACK_NEXT, COMMANDS, DIAG_DATA_MAX, Frame,
    TYPE_DIAGNOSTIC, TYPE_RESPONSE, TYPE_STATUS, decode_frame, encode_frame,
    make_diagnostic_frame,
)

class FakeClock:
    def __init__(self):
        self.value = 1000.0
        self.lock = threading.Lock()
    def __call__(self):
        with self.lock:
            return self.value
    def advance(self, amount):
        with self.lock:
            self.value += amount

class FakeSafety:
    def __init__(self):
        self.checks, self.sent, self.revocations, self.statuses = [], [], [], []
        self.allow_motion, self.log_healthy, self.expired = True, True, False
    def check_request(self, command, axis, payload):
        self.checks.append((command, axis, payload))
        if command in engine.cli_contract.MOTION_COMMANDS and not self.allow_motion:
            raise ValueError("motion authorization revoked")
    def record_sent(self, command, axis, payload):
        self.sent.append((command, axis, payload))
    def revoke(self, reason):
        self.revocations.append(reason)
        self.allow_motion = False
    def check_deadline(self):
        return self.expired
    def refresh_status(self, status):
        self.statuses.append(status)

class MemoryTransport:
    """Bounded fake duplex byte transport with independent RX injection."""
    def __init__(self, clock=time.monotonic):
        self.clock, self.cv = clock, threading.Condition()
        self.incoming = collections.deque()
        self.frames, self.writer_names = [], []
        self.closed, self.close_count = False, 0
        self.read_error, self.on_write = None, None
        self.short_write = False
        self.write_entered, self.write_release = threading.Event(), None
    def read(self, size):
        with self.cv:
            if not self.incoming and not self.closed and self.read_error is None:
                self.cv.wait(.01)
            if self.read_error is not None:
                raise self.read_error
            if self.closed:
                raise ConnectionError("closed transport")
            if not self.incoming:
                return b""
            data = self.incoming.popleft()
            if len(data) > size:
                self.incoming.appendleft(data[size:])
            return data[:size]
    def inject(self, frame, split=False):
        data = encode_frame(frame) if isinstance(frame, Frame) else frame
        with self.cv:
            self.incoming.extend((data[:1], data[1:7], data[7:]) if split else (data,))
            self.cv.notify_all()
    def disconnect(self):
        with self.cv:
            self.read_error = ConnectionError("peer disconnected")
            self.cv.notify_all()
    def write(self, data):
        self.write_entered.set()
        if self.write_release is not None and not self.write_release.wait(.5):
            raise TimeoutError("blocked fake write")
        frame = decode_frame(data)
        with self.cv:
            if self.closed:
                raise ConnectionError("write after close")
            self.frames.append(frame)
            self.writer_names.append(threading.current_thread().name)
            self.cv.notify_all()
        if self.short_write:
            return len(data) - 1
        if self.on_write is not None:
            self.on_write(frame)
        return len(data)
    def close(self):
        with self.cv:
            self.closed = True
            self.close_count += 1
            self.cv.notify_all()
    def matching(self, command):
        with self.cv:
            return [f for f in self.frames if f.command == command]

class AsyncCall:
    def __init__(self, function):
        self.result, self.error, self.done = None, None, threading.Event()
        def run():
            try:
                self.result = function()
            except Exception as exc:
                self.error = exc
            finally:
                self.done.set()
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()
    def join(self, timeout=1):
        if not self.done.wait(timeout):
            raise AssertionError("async operation did not finish")
        self.thread.join(.1)
        return self

def terminal(request, result=0, payload=None):
    if payload is None:
        if request.command == COMMANDS["STOP_ALL"]:
            payload = struct.pack("<HHHHH", 0x000D if result else 0, result, 0, 0, 0)
        elif not result and request.command in (COMMANDS["GET_MODE"], COMMANDS["SET_MODE"]):
            payload = struct.pack("<HB", result, 0)
        else:
            payload = struct.pack("<H", result)
    return Frame(TYPE_RESPONSE, request.sequence, request.command, request.axis, payload)

def status_payload(position=5, *, result=0, data_valid=0x3F, state_valid=0x3F, state_flags=0):
    return struct.pack("<HHHHIqqiii", result, data_valid, state_valid, state_flags,
                       0, position, position, 0, 0, 0)


def safety_profile():
    """Simulation-only limits; never a profile for connecting real hardware."""
    axes = {str(axis): dict(position_unit="counts", velocity_unit="rpm" if axis == 3 else "pps", test_velocity=10,
                           max_relative_displacement=20, absolute_min=-50, absolute_max=50,
                           max_run_ms=1000, stop_timeout_ms=1000,
                           required_feedback=["position", "velocity", "running"],
                           zero_velocity_tolerance=0, position_stability_tolerance=1,
                           stable_observation_ms=100) for axis in (1, 2, 3)}
    return dict(schema_version=1, device_id="TEST ONLY", operator="unittest",
                emergency_stop_confirmed=True, axes=axes,
                aux=dict(max_run_ms=500, stop_timeout_ms=1000, stop_verification="manual_hil"),
                required_evidence=["driver_feedback", "physical_stop"])

def diagnostic_blob():
    body = struct.pack("<IBBBB", 7, 4, 0, 0, 0)
    body += b"".join(struct.pack("<IIIqiii", 31, 0, 0, i, 0, 0, 0) for i in (1, 2, 3))
    body += bytes(24) + struct.pack("<III", 0, 0, 0) + b"\0\0"
    return body + struct.pack("<IHHI", 0x44494147, 2, len(body) + 12, zlib.crc32(body))

class DiagnosticPeer:
    """ACK-driven firmware simulation; diagnostic ACKs get ordinary terminals."""
    def __init__(self, transport, blob=None, complete_reply=True):
        self.transport = transport
        blob = diagnostic_blob() if blob is None else blob
        chunks = [blob[i:i + DIAG_DATA_MAX] for i in range(0, len(blob), DIAG_DATA_MAX)] or [b""]
        self.frames = [make_diagnostic_frame(17, i, len(chunks), chunk, sequence=700 + i)
                       for i, chunk in enumerate(chunks)]
        self.acks, self.complete_reply, self.before_complete = [], complete_reply, None
        transport.on_write = self.receive
    def receive(self, frame):
        if frame.command != COMMANDS["ACK_REBOOT_DIAGNOSTIC"]:
            return
        stream, kind, index = struct.unpack("<HBH", frame.payload)
        self.acks.append((stream, kind, index, frame))
        if kind == ACK_COMPLETE and self.before_complete:
            self.before_complete()
        if kind != ACK_COMPLETE or self.complete_reply:
            self.transport.inject(terminal(frame), split=True)
        if kind in (ACK_NEXT, ACK_NACK) and index < len(self.frames):
            self.transport.inject(self.frames[index], split=True)
    def start(self):
        self.transport.inject(self.frames[0], split=True)
    def kinds(self):
        return [a[1] for a in self.acks]

class ClientTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.clients, self.calls, self.releases = [], [], []
    def tearDown(self):
        for event in self.releases:
            event.set()
        for client in self.clients:
            client.close()
        for call in self.calls:
            call.thread.join(.6)
        for client in self.clients:
            for thread in client._threads:
                thread.join(.6)
        self.temp.cleanup()
    def eventually(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail("condition did not become true before deadline")
            time.sleep(.003)
    def client(self, **kwargs):
        safety = kwargs.pop("safety", FakeSafety())
        transport = kwargs.pop("transport", MemoryTransport(kwargs.get("clock", time.monotonic)))
        kwargs.setdefault("heartbeat", False)
        output = kwargs.pop("output_dir", self.root / str(len(self.clients)))
        client = ProtocolClient(transport, output, safety=safety, **kwargs)
        self.clients.append(client)
        client.start()
        return client, transport, safety
    def call(self, function):
        call = AsyncCall(function)
        self.calls.append(call)
        return call
    def sent(self, transport, command):
        self.eventually(lambda: transport.matching(command))
        frame = transport.matching(command)[-1]
        client = next(client for client in self.clients if client.transport is transport)
        self.eventually(lambda: any(event["kind"] == "tx_raw" and event["sequence"] == frame.sequence
                                    for event in client.events))
        return frame
    def assert_no_complete(self, peer):
        self.assertNotIn(ACK_COMPLETE, peer.kinds())

    @contextmanager
    def stall_audit(self, client, operation, kind="audit_probe"):
        entered, release = threading.Event(), threading.Event()
        self.releases.append(release)
        original = client._logs["events"]
        def block():
            if not entered.is_set():
                entered.set()
                if not release.wait(2):
                    raise TimeoutError("bounded test audit stall")
        if operation == "fsync":
            real_fsync = engine.os.fsync
            fds = {log.fileno() for log in client._logs.values()}
            def sync(fd):
                if fd in fds:
                    block()
                return real_fsync(fd)
            with mock.patch.object(engine.os, "fsync", side_effect=sync):
                try:
                    yield entered, release, original
                finally:
                    release.set()
                    self.eventually(lambda: client._log_active_since is None, timeout=1)
        else:
            class Log:
                armed = False
                def write(self, data):
                    if f'"kind": "{kind}"' in data:
                        self.armed = True
                        if operation == "write":
                            block()
                    return original.write(data)
                def flush(self):
                    if self.armed and operation == "flush":
                        block()
                    return original.flush()
                def __getattr__(self, name):
                    return getattr(original, name)
            client._logs["events"] = Log()
            try:
                yield entered, release, original
            finally:
                release.set()
                self.eventually(lambda: client._log_active_since is None, timeout=1)
                client._logs["events"] = original

    @staticmethod
    def reply_queries_and_stops(transport, extra=None):
        def receive(frame):
            if extra is not None:
                extra(frame)
            if frame.command != COMMANDS["HEARTBEAT"] and frame.command != COMMANDS["ACK_REBOOT_DIAGNOSTIC"]:
                transport.inject(terminal(frame))
        transport.on_write = receive

    def test_exact_response_routing_status_is_not_ack(self):
        client, transport, safety = self.client()
        call = self.call(lambda: client.request(COMMANDS["GET_STATUS"], 1))
        request = self.sent(transport, COMMANDS["GET_STATUS"])
        transport.inject(Frame(TYPE_STATUS, request.sequence, request.command, 1, status_payload()))
        transport.inject(Frame(TYPE_RESPONSE, request.sequence + 1, request.command, 1, status_payload()))
        transport.inject(Frame(TYPE_RESPONSE, request.sequence, COMMANDS["GET_MODE"], 1, b"\0\0\0"))
        transport.inject(Frame(TYPE_RESPONSE, request.sequence, request.command, 2, status_payload()))
        self.eventually(lambda: len([e for e in client.events if e["kind"] == "response_unmatched"]) == 3)
        self.assertFalse(call.done.is_set())
        self.assertTrue(client.ordinary_unresolved)
        reply = terminal(request, payload=status_payload(9))
        transport.inject(reply, split=True)
        self.assertEqual(call.join().result, reply)
        self.assertFalse(client.ordinary_unresolved)
        self.assertEqual(safety.statuses[-1]["position"], 9)
        self.assertEqual(len(transport.frames), 1)

    def test_parser_resync_invalid_status_cannot_release_slot(self):
        client, transport, safety = self.client()
        call = self.call(lambda: client.request(COMMANDS["GET_STATUS"], 1))
        request = self.sent(transport, COMMANDS["GET_STATUS"])
        bad = bytearray(encode_frame(terminal(request, payload=status_payload())))
        bad[-1] ^= 1
        transport.inject(b"garbage" + bytes(bad))
        transport.inject(terminal(request, payload=b"\0\0"))
        self.eventually(lambda: any(e["kind"] == "invalid_frame" for e in client.events))
        self.assertFalse(call.done.is_set())
        self.assertEqual(safety.statuses, [])
        transport.inject(terminal(request, payload=status_payload()), split=True)
        self.assertIsNone(call.join().error)

    def test_entry_lock_prevents_concurrent_requests(self):
        client, transport, _ = self.client()
        first = self.call(lambda: client.request(COMMANDS["GET_MODE"], 1))
        request = self.sent(transport, COMMANDS["GET_MODE"])
        with self.assertRaisesRegex(RuntimeError, "already in progress"):
            client.request(COMMANDS["GET_MODE"], 2)
        transport.inject(terminal(request))
        self.assertIsNone(first.join().error)

    def test_timeout_retains_slot_and_late_reply_cannot_match_newer(self):
        client, transport, _ = self.client(response_timeout=.06)
        with self.assertRaises(TimeoutError):
            client.request(COMMANDS["GET_MODE"], 1)
        old = transport.matching(COMMANDS["GET_MODE"])[0]
        self.assertTrue(client.ordinary_unresolved)
        with self.assertRaisesRegex(RuntimeError, "unresolved"):
            client.request(COMMANDS["GET_MODE"], 1)
        transport.inject(terminal(old))
        self.eventually(lambda: not client.ordinary_unresolved)
        newer = self.call(lambda: client.request(COMMANDS["GET_MODE"], 1, timeout=.5))
        self.eventually(lambda: len(transport.matching(COMMANDS["GET_MODE"])) == 2)
        new = transport.matching(COMMANDS["GET_MODE"])[-1]
        transport.inject(terminal(old))
        self.eventually(lambda: any(e["kind"] == "response_unmatched" for e in client.events))
        self.assertFalse(newer.done.is_set())
        transport.inject(terminal(new))
        self.assertEqual(newer.join().result.sequence, new.sequence)
        self.assertNotEqual(old.sequence, new.sequence)

    def test_actual_safety_gate_unmatched_status_cannot_seed_or_refresh_baseline(self):
        clock = FakeClock()
        gate = SafetyGate(safety_profile(), "motion", clock=clock)
        client, transport, _ = self.client(safety=gate, clock=clock)
        unsolicited = Frame(TYPE_RESPONSE, 500, 0x40, 1, status_payload(0))
        transport.inject(unsolicited)
        self.eventually(lambda: any(e["kind"] == "response_unmatched" and e["sequence"] == 500
                                   for e in client.events))
        self.assertEqual(client.statuses, {})
        with self.assertRaises(ValueError):
            gate.authorize_axis(1, 0)

        call = self.call(lambda: client.request(0x40, 1))
        request = self.sent(transport, 0x40)
        transport.inject(terminal(request, payload=status_payload(0)))
        self.assertIsNone(call.join().error)
        gate.authorize_axis(1, 0)
        clock.advance(.4)
        transport.inject(terminal(request, payload=status_payload(1)))
        self.eventually(lambda: any(e["kind"] == "response_unmatched" and e["sequence"] == request.sequence
                                   for e in client.events))
        # Duplicate old terminal must not freshen an otherwise-expiring lease.
        self.assertEqual(client.statuses[1].payload, status_payload(0))
        clock.advance(.101)
        with self.assertRaises(ValueError):
            gate.authorize_axis(1, 0)
        self.sent(transport, COMMANDS["STOP_ALL"])

        # Unlike an unmatched 0x81, a valid periodic 0x82 is current feedback.
        transport.inject(Frame(TYPE_STATUS, 501, 0x40, 1, status_payload(0)))
        self.eventually(lambda: client.statuses.get(1) is not None and client.statuses[1].sequence == 501)
        gate.authorize_axis(1, 0)

    def test_late_get_status_terminal_releases_slot_without_refreshing_safety(self):
        gate = SafetyGate(safety_profile(), "motion")
        client, transport, _ = self.client(safety=gate, response_timeout=.06)
        with self.assertRaises(TimeoutError):
            client.request(0x40, 1)
        request = self.sent(transport, 0x40)
        self.assertTrue(client.ordinary_unresolved)
        transport.inject(terminal(request, payload=b"\0\0"))
        self.eventually(lambda: any(e["kind"] == "invalid_frame" and e["sequence"] == request.sequence
                                   for e in client.events))
        self.assertTrue(client.ordinary_unresolved)
        transport.inject(terminal(request, payload=status_payload(0)))
        self.eventually(lambda: not client.ordinary_unresolved)
        self.assertEqual(client.statuses, {})
        with self.assertRaises(ValueError):
            gate.authorize_axis(1, 0)

    def test_get_status_after_stop_or_silence_cannot_refresh_safety(self):
        for reason in ("stop", "silence"):
            with self.subTest(reason=reason):
                client, transport, safety = self.client()
                call = self.call(lambda: client.request(0x40, 1))
                request = self.sent(transport, 0x40)
                if reason == "stop":
                    client.emergency_stop("invalidate pending status")
                else:
                    client.set_tx_silence(True)
                self.assertIsInstance(call.join().error, RuntimeError)
                transport.inject(terminal(request, payload=status_payload(0)))
                self.eventually(lambda: not client.ordinary_unresolved)
                self.assertEqual(client.statuses, {})
                self.assertEqual(safety.statuses, [])
                client.close()

    def test_racing_get_status_only_refreshes_after_successful_full_write(self):
        for fail in (False, True):
            with self.subTest(write_failure=fail):
                client, transport, safety = self.client()
                release = threading.Event()
                self.releases.append(release)
                def write_callback(frame):
                    if frame.command == 0x40:
                        transport.inject(terminal(frame, payload=status_payload(0)))
                        if not release.wait(.5):
                            raise TimeoutError("fake write stall")
                        if fail:
                            raise OSError("fake ambiguous write failure")
                transport.on_write = write_callback
                call = self.call(lambda: client.request(0x40, 1))
                self.eventually(lambda: client._pending is not None and client._pending.early_response is not None)
                self.assertEqual(client.statuses, {})
                self.assertEqual(safety.statuses, [])
                self.assertFalse(call.done.is_set())
                release.set()
                call.join()
                if fail:
                    self.assertIsNotNone(call.error)
                    self.assertEqual(safety.statuses, [])
                    self.assertEqual(client.statuses, {})
                else:
                    self.assertIsNone(call.error)
                    self.assertEqual(len(safety.statuses), 1)
                    self.assertEqual(client.statuses[1].payload, status_payload(0))
                client.close()

    def test_get_status_terminal_at_deadline_cannot_refresh_safety(self):
        clock = FakeClock()
        client, transport, safety = self.client(clock=clock, response_timeout=.4)
        def reply(frame):
            if frame.command == 0x40:
                # The TX scheduler cannot run its timeout check inside write.
                # The routing path must reject a deadline-crossing response too.
                clock.advance(.4)
                transport.inject(terminal(frame, payload=status_payload(0)))
        transport.on_write = reply
        with self.assertRaises(TimeoutError):
            client.request(0x40, 1)
        self.eventually(lambda: not client.ordinary_unresolved)
        self.assertEqual(safety.statuses, [])
        self.assertEqual(client.statuses, {})
        self.assertFalse(client.healthy)

    def test_actual_safety_gate_bad_feedback_latches_ordered_stops(self):
        invalid = {
            "missing_position": status_payload(0, data_valid=0x3E),
            "failed_result": status_payload(0, result=1, data_valid=0, state_valid=0),
            "fault": status_payload(0, state_flags=8),
            "watchdog_latched": status_payload(0, state_flags=32),
            "outside_bounds": status_payload(51),
        }
        for name, payload in invalid.items():
            with self.subTest(reason=name):
                clock = FakeClock()
                gate = SafetyGate(safety_profile(), "motion", clock=clock)
                client, transport, _ = self.client(safety=gate, clock=clock)
                def reply(frame):
                    transport.inject(terminal(frame, payload=status_payload(0)
                                              if frame.command == 0x40 else None))
                transport.on_write = reply
                client.request(0x40, 1)
                gate.authorize_axis(1, 0)
                # Both statuses arrive in one RX read. Good later feedback may
                # not clear the latched stop requirement before TX consumes it.
                bad = Frame(TYPE_STATUS, 810, 0x40, 1, payload)
                good = Frame(TYPE_STATUS, 811, 0x40, 1, status_payload(0))
                transport.inject(encode_frame(bad) + encode_frame(good))
                self.sent(transport, COMMANDS["STOP_ALL"])
                self.assertTrue(client.wait_stops(.5))
                self.assertEqual([f.command for f in transport.frames[1:]], [0x72, 0x31])
                self.assertFalse(client.healthy)
                with self.assertRaises(ValueError):
                    gate.check_request(0x20, 1, struct.pack("<q", 1))
                client.close()

    def test_actual_safety_gate_relative_projection_recorded_once(self):
        clock = FakeClock()
        gate = SafetyGate(safety_profile(), "motion", clock=clock)
        client, transport, _ = self.client(safety=gate, clock=clock)
        transport.on_write = lambda frame: transport.inject(terminal(
            frame, payload=status_payload(0) if frame.command == 0x40 else None))
        client.request(0x40, 1)
        gate.authorize_axis(1, 0)
        for _ in range(2):
            client.request(0x20, 1, struct.pack("<q", 20))
        with self.assertRaises(ValueError):
            client.request(0x20, 1, struct.pack("<q", 20))
        self.assertEqual(len(transport.matching(0x20)), 2)

    def test_heartbeat_one_way_100ms_no_catchup(self):
        clock = FakeClock()
        client, transport, _ = self.client(clock=clock, heartbeat=True)
        self.sent(transport, COMMANDS["HEARTBEAT"])
        clock.advance(.099)
        time.sleep(.025)
        self.assertEqual(len(transport.matching(COMMANDS["HEARTBEAT"])), 1)
        clock.advance(.002)
        self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) == 2)
        self.sent(transport, COMMANDS["HEARTBEAT"])
        clock.advance(.151)
        self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) == 3)
        time.sleep(.025)
        self.assertEqual(len(transport.matching(COMMANDS["HEARTBEAT"])), 3)
        self.assertFalse(client.ordinary_unresolved)
        with self.assertRaises(ValueError):
            client.request(COMMANDS["HEARTBEAT"])

    def test_heartbeat_gap_revokes_motion_and_orders_stops(self):
        clock = FakeClock()
        client, transport, safety = self.client(clock=clock, heartbeat=True)
        self.sent(transport, COMMANDS["HEARTBEAT"])
        clock.advance(.501)
        self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) == 2)
        self.assertEqual([f.command for f in transport.frames[1:]], [0x72, 0x31, 0x02])
        self.assertTrue(any("200ms" in reason for reason in safety.revocations))
        self.assertFalse(client.healthy)

    def test_silence_suppresses_tx_stops_and_heartbeat_but_not_rx(self):
        clock = FakeClock()
        client, transport, safety = self.client(clock=clock, heartbeat=True)
        self.sent(transport, 0x02)
        client.set_tx_silence(True)
        time.sleep(.02)
        baseline = len(transport.frames)
        client.emergency_stop("operator")
        clock.advance(1)
        transport.inject(Frame(TYPE_STATUS, 30, 0x40, 1, status_payload()))
        self.eventually(lambda: 1 in client.statuses)
        time.sleep(.025)
        self.assertEqual(len(transport.frames), baseline)
        with self.assertRaises(RuntimeError):
            client.request(0x50, 1)
        self.assertTrue(safety.statuses)
        client.set_tx_silence(False)
        self.eventually(lambda: len(transport.matching(0x02)) == 2)
        self.assertEqual([f.command for f in transport.frames[baseline:baseline + 2]], [0x72, 0x31])

    def test_emergency_stop_nonblocking_with_blocked_write(self):
        release = threading.Event()
        self.releases.append(release)
        transport = MemoryTransport()
        transport.write_release = release
        client, _, _ = self.client(transport=transport)
        call = self.call(lambda: client.request(0x50, 1))
        self.assertTrue(transport.write_entered.wait(.5))
        begin = time.monotonic()
        client.emergency_stop("blocked write")
        self.assertLess(time.monotonic() - begin, .05)
        release.set()
        self.sent(transport, 0x31)
        self.assertIsInstance(call.join().error, RuntimeError)
        self.assertTrue(client.ordinary_unresolved)
        self.assertEqual([f.command for f in transport.frames[-2:]], [0x72, 0x31])
        self.assertEqual(set(transport.writer_names), {"protocol-tx"})

    def test_tx_safety_recheck_after_logging_without_double_bookkeeping(self):
        safety = FakeSafety()
        client, transport, _ = self.client(safety=safety)
        original = client._record
        def record(kind, **fields):
            accepted = original(kind, **fields)
            if kind == "tx_attempt":
                safety.allow_motion = False
            return accepted
        # Queue revocation is tested at the admission/prewrite boundary, not
        # through an observer callback (which is now intentionally async).
        with mock.patch.object(client, "_record", side_effect=record):
            with self.assertRaisesRegex(ValueError, "revoked"):
                client.request(0x20, 1, struct.pack("<q", 4))
        self.sent(transport, 0x31)
        self.assertFalse(transport.matching(0x20))
        self.assertFalse([s for s in safety.sent if s[0] == 0x20])
        self.assertEqual(len([c for c in safety.checks if c[0] == 0x20]), 2)
        self.assertFalse(client.ordinary_unresolved)

    def test_record_sent_exactly_once_after_successful_full_write(self):
        client, transport, safety = self.client()
        transport.on_write = lambda frame: transport.inject(terminal(frame))
        payload = struct.pack("<q", 4)
        client.request(0x20, 1, payload)
        self.eventually(lambda: len(safety.sent) == 1)
        self.assertEqual(safety.sent, [(0x20, 1, payload)])
        self.assertEqual(safety.checks.count((0x20, 1, payload)), 2)

    def test_short_write_retains_ambiguous_slot_without_record_sent(self):
        client, transport, safety = self.client()
        transport.short_write = True
        with self.assertRaises(RuntimeError):
            client.request(0x20, 1, struct.pack("<q", 1))
        self.assertEqual(safety.sent, [])
        self.assertTrue(client.ordinary_unresolved)
        self.assertFalse(client.healthy)
        self.assertTrue(safety.revocations)

    def test_safety_deadline_revokes_and_stops_once(self):
        client, transport, safety = self.client()
        safety.expired = True
        self.sent(transport, 0x31)
        time.sleep(.025)
        self.assertEqual(len(transport.matching(0x31)), 1)
        self.assertTrue(any("deadline" in reason for reason in safety.revocations))

    def test_missing_safety_is_read_only_not_motion_bypass(self):
        client, transport, _ = self.client(safety=None)
        for command, axis, payload in ((0x10, 1, b""), (0x20, 1, struct.pack("<q", 1)), (0x70, 0, b"")):
            with self.subTest(command=command), self.assertRaises(PermissionError):
                client.request(command, axis, payload)
        self.assertEqual(transport.frames, [])

    def test_valid_diagnostic_fsync_atomic_replace_before_complete(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        operations = []
        real_fsync, real_replace = engine.os.fsync, engine.os.replace
        def fsync(fd):
            if fd in [log.fileno() for log in client._logs.values()]:
                self.assertEqual(threading.current_thread().name, "protocol-log")
                operations.append("audit_fsync")
            else:
                operations.append("fsync")
            return real_fsync(fd)
        def replace(source, target):
            self.assertEqual(operations[-1], "fsync")
            real_replace(source, target)
            operations.append("replace")
        def before_complete():
            self.assertEqual(operations[-1], "replace")
            paths = list(client.output_dir.glob("diagnostic-*.bin"))
            self.assertEqual(len(paths), 1)
            self.assertEqual(paths[0].read_bytes(), diagnostic_blob())
            operations.append("complete")
        peer.before_complete = before_complete
        with mock.patch.object(engine.os, "fsync", side_effect=fsync), mock.patch.object(engine.os, "replace", side_effect=replace):
            peer.start()
            result = client.wait_diagnostic(1)
        self.assertIsNotNone(result)
        self.assertTrue(result["persisted"])
        self.assertEqual(decode_diagnostic_blob(Path(result["path"]).read_bytes())["state_sequence"], 7)
        # Audit/shutdown log syncs may follow; require durable-file ordering
        # and durable completion evidence rather than an exact global call list.
        file_sync, replaced, completed = (operations.index(kind) for kind in ("fsync", "replace", "complete"))
        self.assertLess(file_sync, replaced)
        self.assertLess(replaced, completed)
        self.assertGreaterEqual(operations[completed + 1:].count("audit_fsync"), 2)
        self.assertEqual(peer.kinds(), [ACK_NEXT, ACK_NEXT, ACK_COMPLETE])
        self.assertFalse(client.ordinary_unresolved)
        self.assertIsNone(client.wait_diagnostic(0))
        self.assertFalse(list(client.output_dir.glob("*.tmp")))

    def test_diagnostic_published_only_after_matched_complete_terminal(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport, complete_reply=False)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        complete = peer.acks[-1][3]
        self.assertTrue(client.ordinary_unresolved)
        self.assertIsNone(client.wait_diagnostic(.02))
        transport.inject(Frame(TYPE_STATUS, complete.sequence, 0x40, 1, status_payload()))
        time.sleep(.02)
        self.assertTrue(client.ordinary_unresolved)
        transport.inject(terminal(complete))
        self.assertIsNotNone(client.wait_diagnostic(.5))

    def test_complete_terminal_requires_durable_audit_before_publication(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport, complete_reply=False)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        complete = peer.acks[-1][3]
        synced = []
        real_fsync = engine.os.fsync
        audit_fds = {log.fileno() for log in client._logs.values()}
        def fsync(fd):
            self.assertEqual(client.diagnostics, [])
            self.assertIsNone(client.wait_diagnostic(0))
            synced.append(fd)
            return real_fsync(fd)
        with mock.patch.object(engine.os, "fsync", side_effect=fsync):
            transport.inject(terminal(complete))
            result = client.wait_diagnostic(.5)
        self.assertIsNotNone(result)
        self.assertEqual(set(synced), audit_fds)
        saved = [json.loads(line) for line in (client.output_dir / "events.jsonl").read_text().splitlines()]
        evidence = [event for event in saved if event["kind"] == "diagnostic_complete"]
        self.assertEqual(len(evidence), 1)
        self.assertEqual(evidence[0]["sequence"], complete.sequence)
        self.assertEqual(evidence[0]["result"], 0)

    def test_complete_terminal_audit_fsync_failure_never_publishes(self):
        client, transport, safety = self.client()
        peer = DiagnosticPeer(transport, complete_reply=False)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        complete = peer.acks[-1][3]
        with mock.patch.object(engine.os, "fsync", side_effect=OSError("audit fsync failed")):
            transport.inject(terminal(complete))
            self.eventually(lambda: not safety.log_healthy)
        self.sent(transport, COMMANDS["STOP_ALL"])
        self.assertEqual(client.diagnostics, [])
        self.assertIsNone(client.wait_diagnostic(.02))
        self.assertFalse(client.healthy)
        self.assertFalse(client.ordinary_unresolved)
        self.assertEqual(peer.kinds().count(ACK_COMPLETE), 1)

    def test_stale_complete_terminal_after_stop_silence_disconnect_or_fault(self):
        for action in ("stop", "silence", "disconnect", "fatal"):
            with self.subTest(action=action):
                client, transport, _ = self.client()
                peer = DiagnosticPeer(transport, complete_reply=False)
                peer.start()
                self.eventually(lambda: ACK_COMPLETE in peer.kinds())
                complete = peer.acks[-1][3]
                if action == "stop":
                    client.emergency_stop("revoked before terminal")
                elif action == "silence":
                    client.set_tx_silence(True)
                elif action == "disconnect":
                    transport.disconnect()
                    self.eventually(lambda: client._disconnected)
                else:
                    client._fault("fatal before terminal", fatal=True)
                transport.inject(terminal(complete))
                time.sleep(.03)
                self.assertEqual(client.diagnostics, [])
                self.assertIsNone(client.wait_diagnostic(.02))
                self.assertFalse(any(e["kind"] == "diagnostic_complete" for e in client.events))
                self.assertEqual(peer.kinds().count(ACK_COMPLETE), 1)
                client.close()

    def test_persisted_callback_revocation_prevents_atomic_complete_enqueue(self):
        for action in ("stop", "silence", "disconnect", "fatal"):
            with self.subTest(action=action):
                holder, observed = {}, threading.Event()
                def sink(event):
                    if event["kind"] != "diagnostic_persisted":
                        return
                    client = holder["client"]
                    if action == "stop":
                        client.emergency_stop("persistence callback revoked session")
                    elif action == "silence":
                        client.set_tx_silence(True)
                    elif action == "disconnect":
                        client._fault("disconnected in persistence callback", disconnect=True)
                    else:
                        client._fault("fatal in persistence callback", fatal=True)
                    observed.set()
                client, transport, _ = self.client(event_sink=sink)
                holder["client"] = client
                peer = DiagnosticPeer(transport)
                peer.start()
                self.assertTrue(observed.wait(.5))
                time.sleep(.02)
                self.assert_no_complete(peer)
                self.assertEqual(client.diagnostics, [])
                self.assertIsNone(client.wait_diagnostic(.02))
                client.close()

    def test_completion_evidence_callback_stop_prevents_publication(self):
        holder, observed = {}, threading.Event()
        def sink(event):
            if event["kind"] == "diagnostic_complete":
                client = holder["client"]
                self.assertEqual(client.diagnostics, [])
                client.emergency_stop("revoked during completion evidence")
                observed.set()
        client, transport, _ = self.client(event_sink=sink)
        holder["client"] = client
        peer = DiagnosticPeer(transport)
        peer.start()
        self.assertTrue(observed.wait(.5))
        self.assertEqual(client.diagnostics, [])
        self.assertIsNone(client.wait_diagnostic(.02))

    def test_tempfile_creation_and_short_or_failed_file_write_never_complete(self):
        real_fdopen = engine.os.fdopen
        for action in ("create", "short_write", "failed_write"):
            with self.subTest(action=action):
                client, transport, _ = self.client()
                peer = DiagnosticPeer(transport)
                class BadFile:
                    def __init__(self, fd, mode):
                        self.file = real_fdopen(fd, mode)
                    def __enter__(self):
                        return self
                    def __exit__(self, *args):
                        self.file.close()
                    def write(self, blob):
                        if action == "failed_write":
                            raise OSError("file write failed")
                        return self.file.write(blob[:-1])
                    def flush(self):
                        self.file.flush()
                    def fileno(self):
                        return self.file.fileno()
                patch = (mock.patch.object(engine.tempfile, "mkstemp", side_effect=OSError("create failed"))
                         if action == "create" else mock.patch.object(engine.os, "fdopen", side_effect=BadFile))
                with patch:
                    peer.start()
                    self.eventually(lambda: ACK_ABORT in peer.kinds())
                self.assert_no_complete(peer)
                self.assertEqual(client.diagnostics, [])
                self.assertFalse(list(client.output_dir.glob("diagnostic-*.bin")))
                self.assertFalse(list(client.output_dir.glob("*.tmp")))
                client.close()

    def test_invalid_v1_crc_schema_length_and_records_never_complete(self):
        good = diagnostic_blob()
        invalids = [good[:-1] + bytes((good[-1] ^ 1,)),
                    good[:-8] + struct.pack("<H", 1) + good[-6:],
                    good[:-6] + struct.pack("<H", len(good) + 1) + good[-4:],
                    b"garbage", good + b"x"]
        body = bytearray(good[:-12])
        body[4] = 3
        invalids.append(bytes(body) + struct.pack("<IHHI", 0x44494147, 2, len(good), zlib.crc32(body)))
        for blob in invalids:
            with self.subTest(blob=blob[-12:].hex()):
                client, transport, safety = self.client()
                peer = DiagnosticPeer(transport, blob)
                peer.start()
                self.eventually(lambda: ACK_ABORT in peer.kinds())
                self.assert_no_complete(peer)
                self.assertEqual(client.diagnostics, [])
                self.assertFalse(list(client.output_dir.glob("diagnostic-*.bin")))
                self.assertTrue(safety.revocations)
                client.close()

    def test_invalid_fragment_header_aborts_without_complete(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        first = peer.frames[0]
        payload = bytearray(first.payload)
        payload[1] |= 0x80
        transport.inject(Frame(TYPE_DIAGNOSTIC, first.sequence, first.command, first.axis, bytes(payload)))
        self.eventually(lambda: ACK_ABORT in peer.kinds())
        self.assert_no_complete(peer)

    def test_gap_sends_nack_as_real_ordinary_request(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        transport.inject(peer.frames[1])
        self.assertIsNotNone(client.wait_diagnostic(1))
        self.assertEqual(peer.acks[0][1:3], (ACK_NACK, 0))
        self.assertEqual(peer.acks[0][3].frame_type, 0x01)

    def test_conflicting_duplicate_fails_safely(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        transport.on_write = None
        transport.inject(peer.frames[0])
        ack = self.sent(transport, 0x81)
        first = peer.frames[0]
        payload = first.payload[:-1] + bytes((first.payload[-1] ^ 1,))
        transport.inject(Frame(TYPE_DIAGNOSTIC, first.sequence, first.command, first.axis, payload))
        self.sent(transport, 0x31)
        self.assertTrue(client.ordinary_unresolved)
        transport.on_write = peer.receive
        transport.inject(terminal(ack))
        self.eventually(lambda: ACK_ABORT in peer.kinds())
        self.assert_no_complete(peer)

    def test_fsync_or_replace_failure_never_completes(self):
        for operation in ("fsync", "replace"):
            with self.subTest(operation=operation):
                client, transport, safety = self.client()
                peer = DiagnosticPeer(transport)
                with mock.patch.object(engine.os, operation, side_effect=OSError("disk failure")):
                    peer.start()
                    self.eventually(lambda: ACK_ABORT in peer.kinds())
                self.assert_no_complete(peer)
                self.assertEqual(client.diagnostics, [])
                self.assertFalse(list(client.output_dir.glob("*.tmp")))
                self.assertFalse(list(client.output_dir.glob("diagnostic-*.bin")))
                self.assertTrue(safety.revocations)
                client.close()

    def test_late_persistence_invalidated_by_stop_silence_disconnect_close(self):
        for action in ("stop", "silence", "disconnect", "close"):
            with self.subTest(action=action):
                client, transport, _ = self.client()
                peer = DiagnosticPeer(transport)
                entered, release = threading.Event(), threading.Event()
                self.releases.append(release)
                original = client._persist_diagnostic
                def delayed(diag, blob):
                    entered.set()
                    if not release.wait(1):
                        raise TimeoutError("test persistence not released")
                    return original(diag, blob)
                client._persist_diagnostic = delayed
                peer.start()
                self.assertTrue(entered.wait(.5))
                if action == "stop":
                    client.emergency_stop("stop during disk IO")
                elif action == "silence":
                    client.set_tx_silence(True)
                elif action == "disconnect":
                    transport.disconnect()
                    self.eventually(lambda: client._disconnected)
                else:
                    begin = time.monotonic()
                    client.close()
                    self.assertLess(time.monotonic() - begin, .7)
                release.set()
                if action == "silence":
                    client.set_tx_silence(False)
                if action != "close":
                    self.eventually(lambda: any(e["kind"] == "diagnostic_persistence_stale" for e in client.events))
                else:
                    client._threads[-1].join(.2)
                self.assert_no_complete(peer)
                self.assertEqual(client.diagnostics, [])
                self.assertFalse(list(client.output_dir.glob("diagnostic-*.bin")))
                client.close()

    def test_pending_ordinary_blocks_ack_until_exact_terminal(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        query = self.call(lambda: client.request(0x50, 1))
        ordinary = self.sent(transport, 0x50)
        peer.start()
        self.eventually(lambda: any(e["kind"] == "rx_frame" and e["frame_type"] == TYPE_DIAGNOSTIC for e in client.events))
        time.sleep(.02)
        self.assertEqual(peer.acks, [])
        transport.inject(terminal(ordinary))
        self.assertIsNone(query.join().error)
        self.assertIsNotNone(client.wait_diagnostic(1))

    def test_unresolved_timeout_blocks_complete_even_after_durable_save(self):
        client, transport, _ = self.client(response_timeout=.06)
        with self.assertRaises(TimeoutError):
            client.request(0x50, 1)
        ordinary = transport.matching(0x50)[0]
        peer = DiagnosticPeer(transport)
        for frame in peer.frames:
            transport.inject(frame)
        self.eventually(lambda: any(e["kind"] == "diagnostic_persisted" for e in client.events))
        self.assertTrue(client.ordinary_unresolved)
        self.assert_no_complete(peer)
        transport.inject(terminal(ordinary))
        self.assertIsNotNone(client.wait_diagnostic(1))

    def test_internal_ack_pauses_public_query_in_shared_slot(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport)
        transport.on_write = None
        peer.start()
        ack = self.sent(transport, 0x81)
        query = self.call(lambda: client.request(0x50, 1, timeout=1))
        time.sleep(.02)
        self.assertFalse(query.done.is_set())
        self.assertFalse(transport.matching(0x50))
        transport.on_write = peer.receive
        transport.inject(terminal(ack))
        transport.inject(peer.frames[1])
        self.assertIsNotNone(client.wait_diagnostic(.5))
        ordinary = self.sent(transport, 0x50)
        transport.inject(terminal(ordinary))
        self.assertIsNone(query.join().error)

    def test_internal_ack_timeout_retains_slot_no_complete(self):
        client, transport, _ = self.client(response_timeout=.06)
        peer = DiagnosticPeer(transport)
        transport.on_write = None
        peer.start()
        ack = self.sent(transport, 0x81)
        self.sent(transport, 0x31)
        self.assertTrue(client.ordinary_unresolved)
        transport.on_write = peer.receive
        transport.inject(terminal(ack))
        self.eventually(lambda: ACK_ABORT in peer.kinds())
        self.assert_no_complete(peer)

    def test_rejected_complete_terminal_does_not_publish(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport, complete_reply=False)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        transport.inject(terminal(peer.acks[-1][3], result=4))
        self.eventually(lambda: ACK_ABORT in peer.kinds())
        self.assertEqual(client.diagnostics, [])

    def test_log_failure_revokes_and_marks_log_unhealthy_without_recursion(self):
        client, transport, safety = self.client()
        client._logs["events"].close()
        client._record("force_failed_log")
        self.eventually(lambda: not safety.log_healthy)
        with self.assertRaises(RuntimeError):
            client.request(0x50, 1)
        self.sent(transport, 0x31)
        self.assertFalse(safety.log_healthy)
        self.assertFalse(client.healthy)
        self.assertFalse(transport.matching(0x50))
        faults = [e for e in client.events if e["kind"] == "fault"]
        self.assertEqual(len([e for e in faults if "log_write_failed" in e["reason"]]), 1)

    def test_output_directory_failure_still_revokes_and_stops(self):
        path = self.root / "not-directory"
        path.write_bytes(b"file")
        client, transport, safety = self.client(output_dir=path)
        self.sent(transport, 0x31)
        self.assertFalse(client.healthy)
        self.assertFalse(safety.log_healthy)
        with self.assertRaises(RuntimeError):
            client.request(0x50, 1)

    def test_callback_failure_disabled_events_bounded(self):
        calls = []
        def bad_sink(event):
            calls.append(event)
            raise ValueError("callback failure")
        client, transport, safety = self.client(event_sink=bad_sink)
        self.sent(transport, 0x31)
        self.assertEqual(len(calls), 1)
        self.assertIsNone(client.event_sink)
        self.assertFalse(safety.log_healthy)
        client.EVENT_LIMIT = 10
        for i in range(50):
            client._record("test", index=i)
        self.assertEqual(len(client.events), 10)
        self.assertEqual(client.events[-1]["index"], 49)

    def test_jsonl_raw_tx_rx_and_decoded_status(self):
        client, transport, _ = self.client()
        transport.on_write = lambda frame: transport.inject(terminal(frame, payload=status_payload()))
        client.request(0x40, 1)
        client.close()
        raw = [json.loads(line) for line in (client.output_dir / "raw.jsonl").read_text().splitlines()]
        events = [json.loads(line) for line in (client.output_dir / "events.jsonl").read_text().splitlines()]
        self.assertTrue({"tx", "rx"} <= {e["direction"] for e in raw})
        self.assertTrue(all("data_hex" in e for e in raw if e["kind"] in ("tx_attempt", "tx_raw", "rx_raw")))
        decoded = [e["decoded"] for e in events if e["kind"] == "rx_frame" and e.get("decoded")]
        self.assertEqual(decoded[0]["position"], 5)

    def test_actual_raw_jsonl_response_timeout_and_full_write_evidence(self):
        client, transport, _ = self.client(response_timeout=.4)
        transport.on_write = lambda frame: transport.inject(terminal(frame, payload=(
            status_payload() if frame.command == 0x40 else None)))
        client.request(0x40, 1)
        client.emergency_stop("replay baseline")
        self.assertTrue(client.wait_stops(.5))
        client.close()
        records = [json.loads(line) for line in (client.output_dir / "raw.jsonl").read_text().splitlines()]
        attempts = [record for record in records if record["kind"] == "tx_attempt"]
        commits = [record for record in records if record["kind"] == "tx_raw"]
        key = lambda record: (record["sequence"], record["command"], record["axis"])
        self.assertEqual({key(record) for record in attempts}, {key(record) for record in commits})
        self.assertEqual({key(record) for record in commits},
                         {(frame.sequence, frame.command, frame.axis) for frame in transport.frames})
        for attempt in attempts:
            commit = next(record for record in commits if key(record) == key(attempt))
            self.assertEqual(attempt["data_hex"], commit["data_hex"])
            self.assertLessEqual(attempt["timestamp"], commit["timestamp"])
            self.assertGreater(attempt["timeout_ms"], 0)
            self.assertLessEqual(attempt["timeout_ms"], 400.001)
        replies = [decode_frame(bytes.fromhex(record["data_hex"])) for record in records
                   if record["kind"] == "rx_raw"]
        self.assertEqual({(frame.sequence, frame.command, frame.axis) for frame in replies},
                         {key(record) for record in commits})
        stop_replies = [event for event in client.events if event["kind"] == "stop_response"]
        self.assertEqual(len(stop_replies), 4)  # baseline + bounded close batch

    def test_tx_attempt_revoked_or_failed_never_claims_successful_tx_raw(self):
        for action in ("revoke", "silence", "short_write", "write_failure"):
            with self.subTest(action=action):
                holder = {}
                client, transport, safety = self.client()
                original = client._record
                def record(kind, **fields):
                    accepted = original(kind, **fields)
                    if kind == "tx_attempt" and fields["command"] == 0x20:
                        if action == "revoke":
                            safety.allow_motion = False
                        elif action == "silence":
                            client.set_tx_silence(True)
                    return accepted
                client._record = record
                if action == "short_write":
                    transport.short_write = True
                elif action == "write_failure":
                    def fail_write(data):
                        raise OSError("transport write failed")
                    transport.write = fail_write
                with self.assertRaises(Exception):
                    client.request(0x20, 1, struct.pack("<q", 4), timeout=.2)
                attempts = [event for event in client.events if event["kind"] == "tx_attempt"
                            and event["command"] == 0x20]
                self.assertEqual(len(attempts), 1)
                self.assertFalse([event for event in client.events if event["kind"] in ("tx_raw", "tx_frame")
                                  and event["command"] == 0x20])
                self.assertFalse([entry for entry in safety.sent if entry[0] == 0x20])
                client.close()

    def test_racing_response_waits_full_write_outcome_and_success_log(self):
        client, transport, safety = self.client()
        release, injected = threading.Event(), threading.Event()
        self.releases.append(release)
        def write_callback(frame):
            if frame.command == 0x50:
                transport.inject(terminal(frame))
                injected.set()
                if not release.wait(.5):
                    raise TimeoutError("fake post-delivery write stall")
        transport.on_write = write_callback
        call = self.call(lambda: client.request(0x50, 1))
        self.assertTrue(injected.wait(.5))
        self.eventually(lambda: client._pending is not None and client._pending.early_response is not None)
        self.assertFalse(call.done.is_set())
        self.assertTrue(client.ordinary_unresolved)
        self.assertFalse([event for event in client.events if event["kind"] == "tx_raw" and event["command"] == 0x50])
        release.set()
        self.assertIsNone(call.join().error)
        committed = next(event for event in client.events if event["kind"] == "tx_raw" and event["command"] == 0x50)
        incoming = next(event for event in client.events if event["kind"] == "rx_raw")
        # The injected clock need not advance; append order still captures RX
        # racing the full-write commit and replay must pair identities first.
        self.assertLess(client.events.index(incoming), client.events.index(committed))
        self.assertLessEqual(incoming["timestamp"], committed["timestamp"])
        self.assertEqual(len([entry for entry in safety.sent if entry[0] == 0x50]), 1)

    def test_malformed_complete_terminal_and_stop_results_never_prove_success(self):
        client, transport, _ = self.client()
        peer = DiagnosticPeer(transport, complete_reply=False)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        complete = peer.acks[-1][3]
        transport.inject(terminal(complete, payload=b"\0\0\0"))
        self.eventually(lambda: any(event["kind"] == "invalid_frame" and event["sequence"] == complete.sequence
                                   for event in client.events))
        self.assertTrue(client.ordinary_unresolved)
        self.assertEqual(client.diagnostics, [])
        client.emergency_stop("reject malformed terminal")
        stop = self.sent(transport, 0x31)
        transport.inject(terminal(stop, payload=b"\0\0"))
        self.assertFalse(client.wait_stops(.03))
        transport.inject(terminal(complete))
        self.eventually(lambda: not client.ordinary_unresolved)
        self.assertEqual(client.diagnostics, [])

    def test_wait_stops_requires_both_exact_success_terminals(self):
        client, transport, _ = self.client()
        client.emergency_stop("baseline")
        first = self.sent(transport, 0x72)
        second = self.sent(transport, 0x31)
        self.assertFalse(client.wait_stops(.02))
        transport.inject(terminal(first))
        transport.inject(Frame(TYPE_RESPONSE, second.sequence + 1, second.command, 0, b"\0\0"))
        self.assertFalse(client.wait_stops(.02))
        transport.inject(terminal(second))
        self.assertTrue(client.wait_stops(.5))
        evidence = [e for e in client.events if e["kind"] == "stop_response"]
        self.assertEqual({e["command"] for e in evidence}, {0x72, 0x31})
        self.assertTrue(all(e["result"] == 0 for e in evidence))
        self.assertFalse(client.ordinary_unresolved)

    def test_wait_stops_failure_timeout_evidence(self):
        client, transport, _ = self.client(response_timeout=.06)
        client.emergency_stop("baseline")
        stop = self.sent(transport, 0x72)
        self.sent(transport, 0x31)
        transport.inject(terminal(stop, result=4))
        self.assertFalse(client.wait_stops(.2))
        self.eventually(lambda: any(e["kind"] == "stop_timeout" for e in client.events))
        self.assertTrue(any(e["kind"] == "stop_response" and e["result"] == 4 for e in client.events))

    def test_close_bounded_stops_before_close_unblocks_request(self):
        client, transport, safety = self.client()
        call = self.call(lambda: client.request(0x50, 1, timeout=10))
        self.sent(transport, 0x50)
        begin = time.monotonic()
        client.close()
        self.assertLess(time.monotonic() - begin, .7)
        self.assertIsInstance(call.join().error, RuntimeError)
        self.assertTrue(transport.closed)
        self.assertEqual([f.command for f in transport.frames[-2:]], [0x72, 0x31])
        self.assertTrue(all(not t.is_alive() for t in client._threads))
        self.assertTrue(safety.revocations)
        client.close()
        self.assertEqual(transport.close_count, 1)

    def test_close_respects_silence(self):
        client, transport, _ = self.client()
        client.set_tx_silence(True)
        client.close()
        self.assertTrue(transport.closed)
        self.assertEqual(transport.frames, [])

    def test_close_before_start_safe_no_hardware(self):
        transport, safety = MemoryTransport(), FakeSafety()
        client = ProtocolClient(transport, self.root, safety=safety)
        client.close()
        self.assertTrue(transport.closed)
        self.assertTrue(safety.revocations)
        with self.assertRaises(RuntimeError):
            client.start()

    def test_slow_log_write_flush_do_not_block_rx_hb_or_stop(self):
        for operation in ("write", "flush"):
            with self.subTest(operation=operation):
                client, transport, safety = self.client(heartbeat=True)
                self.reply_queries_and_stops(transport)
                self.sent(transport, COMMANDS["HEARTBEAT"])
                with self.stall_audit(client, operation) as (entered, release, _):
                    client._record("audit_probe")
                    self.assertTrue(entered.wait(.5))
                    before = len(transport.matching(COMMANDS["HEARTBEAT"]))
                    self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) >= before + 2, timeout=.4)
                    self.assertEqual(client.request(0x50, 1, timeout=.2).command, 0x50)
                    begin = time.monotonic()
                    client.emergency_stop("slow log probe")
                    self.assertLess(time.monotonic() - begin, .05)
                    self.assertTrue(client.wait_stops(.2))
                    self.assertTrue(safety.log_healthy)
                    self.assertTrue(client.healthy)
                    release.set()
                client.close()
                self.assertTrue(client.logging_complete)

    def test_slow_complete_audit_fsync_does_not_block_hb_or_stop(self):
        client, transport, safety = self.client(heartbeat=True)
        peer = DiagnosticPeer(transport, complete_reply=False)
        self.reply_queries_and_stops(transport, peer.receive)
        peer.start()
        self.eventually(lambda: ACK_COMPLETE in peer.kinds())
        complete = peer.acks[-1][3]
        self.eventually(lambda: client._pending is not None and client._pending.write_finished)
        with self.stall_audit(client, "fsync") as (entered, release, _):
            transport.inject(terminal(complete))
            self.assertTrue(entered.wait(.5))
            before = len(transport.matching(COMMANDS["HEARTBEAT"]))
            self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) >= before + 2, timeout=.4)
            self.assertFalse(client.ordinary_unresolved)
            self.assertEqual(client.diagnostics, [])
            client.emergency_stop("revoke pending durable barrier")
            self.assertTrue(client.wait_stops(.2))
            self.assertTrue(safety.log_healthy)
            release.set()
        time.sleep(.02)
        self.assertEqual(client.diagnostics, [])
        client.close()
        self.assertTrue(client.logging_complete)

    def test_slow_callback_isolated_from_logs_rx_hb_and_stops(self):
        for target in ("rx_frame", "tx_attempt"):
            with self.subTest(target=target):
                entered, release = threading.Event(), threading.Event()
                self.releases.append(release)
                def sink(event):
                    if event["kind"] == target and not entered.is_set():
                        entered.set()
                        release.wait(2)
                client, transport, safety = self.client(heartbeat=True, event_sink=sink)
                self.reply_queries_and_stops(transport)
                if target == "rx_frame":
                    transport.inject(Frame(TYPE_STATUS, 800, 0x40, 1, status_payload()))
                self.assertTrue(entered.wait(.5))
                before = len(transport.matching(COMMANDS["HEARTBEAT"]))
                self.eventually(lambda: len(transport.matching(COMMANDS["HEARTBEAT"])) >= before + 2, timeout=.4)
                self.assertEqual(client.request(0x50, 1, timeout=.2).command, 0x50)
                client.emergency_stop("callback isolation")
                self.assertTrue(client.wait_stops(.2))
                self.assertTrue(safety.log_healthy)
                self.assertTrue((client.output_dir / "raw.jsonl").read_text())
                release.set()
                client.close()
                self.assertTrue(client.logging_complete)

    def test_audit_worker_and_backlog_timeout_without_queue_overflow(self):
        for operation in ("write", "flush", "fsync", "callback"):
            with self.subTest(operation=operation):
                entered, release = threading.Event(), threading.Event()
                self.releases.append(release)
                def sink(event):
                    if event["kind"] == "audit_probe":
                        entered.set()
                        release.wait(2)
                client, transport, safety = self.client(heartbeat=True, event_sink=sink if operation == "callback" else None)
                self.reply_queries_and_stops(transport)
                client.AUDIT_PROGRESS_TIMEOUT = .12
                if operation == "callback":
                    client._record("audit_probe")
                    self.assertTrue(entered.wait(.5))
                    self.eventually(lambda: not safety.log_healthy, timeout=.4)
                    release.set()
                else:
                    with self.stall_audit(client, operation) as (entered, release, _):
                        client._record("audit_probe", durable=operation == "fsync")
                        self.assertTrue(entered.wait(.5))
                        self.eventually(lambda: not safety.log_healthy, timeout=.4)
                        self.assertTrue(client.wait_stops(.2))
                        release.set()
                self.assertTrue(client.wait_stops(.2))
                self.assertFalse(safety.allow_motion)
                self.assertLess(len(client._log_queue), client.LOG_QUEUE_LIMIT)
                reason = "callback_progress_timeout" if operation == "callback" else "log_progress_timeout"
                self.assertEqual(sum(e["kind"] == "fault" and e.get("reason") == reason for e in client.events), 1)
                with self.assertRaises(Exception):
                    client.request(0x20, 1, struct.pack("<q", 1), timeout=.05)
                client.close()
                self.assertFalse(client.logging_complete)

    def test_queue_overflow_latches_fault_and_stops_without_recursion(self):
        for queue in ("log", "callback"):
            with self.subTest(queue=queue):
                entered, release = threading.Event(), threading.Event()
                self.releases.append(release)
                def sink(event):
                    if event["kind"] == "audit_probe":
                        entered.set()
                        release.wait(2)
                client, transport, safety = self.client(event_sink=sink if queue == "callback" else None)
                self.reply_queries_and_stops(transport)
                client.AUDIT_PROGRESS_TIMEOUT = 2
                def overflow():
                    self.assertTrue(client._record("queued", index=1))
                    self.assertTrue(client._record("queued", index=2))
                    self.assertFalse(client._record("queued", index=3))
                    self.assertTrue(client.wait_stops(.3))
                    self.assertFalse(safety.log_healthy)
                    self.assertFalse(safety.allow_motion)
                    faults = [e for e in client.events if e["kind"] == "fault" and "queue_overflow" in e["reason"]]
                    self.assertEqual(len(faults), 1)
                if queue == "log":
                    with self.stall_audit(client, "write") as (entered, release, _):
                        client._record("audit_probe")
                        self.assertTrue(entered.wait(.5))
                        client.LOG_QUEUE_LIMIT = 2
                        overflow()
                        release.set()
                else:
                    client._record("audit_probe")
                    self.assertTrue(entered.wait(.5))
                    client.CALLBACK_QUEUE_LIMIT = 2
                    overflow()
                    release.set()
                client.close()
                self.assertFalse(client.logging_complete)

    def test_late_durable_barrier_cannot_publish_revoked_session(self):
        for action in ("stop", "silence", "disconnect", "fatal", "close"):
            with self.subTest(action=action):
                client, transport, _ = self.client()
                client.AUDIT_PROGRESS_TIMEOUT = 2
                peer = DiagnosticPeer(transport, complete_reply=False)
                self.reply_queries_and_stops(transport, peer.receive)
                peer.start()
                self.eventually(lambda: ACK_COMPLETE in peer.kinds())
                complete = peer.acks[-1][3]
                self.eventually(lambda: client._pending is not None and client._pending.write_finished)
                with self.stall_audit(client, "fsync") as (entered, release, _):
                    transport.inject(terminal(complete))
                    self.assertTrue(entered.wait(.5))
                    self.eventually(lambda: not client.ordinary_unresolved)
                    self.assertEqual(client.diagnostics, [])
                    if action == "stop":
                        client.emergency_stop("barrier revocation")
                    elif action == "silence":
                        client.set_tx_silence(True)
                    elif action == "disconnect":
                        transport.disconnect()
                        self.eventually(lambda: client._disconnected)
                    elif action == "fatal":
                        client._fault("barrier fatal", fatal=True)
                    else:
                        client.close()
                        self.assertFalse(client.logging_complete)
                    release.set()
                if action == "silence":
                    client.set_tx_silence(False)
                time.sleep(.03)
                self.assertEqual(client.diagnostics, [])
                self.assertIsNone(client.wait_diagnostic(.01))
                self.assertEqual(peer.kinds().count(ACK_COMPLETE), 1)
                client.close()
                if action == "close":
                    self.assertFalse(client.logging_complete)  # no late success upgrade

    def test_logging_complete_only_after_full_normal_close(self):
        client, transport, _ = self.client()
        self.reply_queries_and_stops(transport)
        self.assertFalse(client.logging_complete)
        client.request(0x50, 1)
        for index in range(30):
            client._record("accepted_audit", index=index)
        client.close()
        self.assertTrue(client.logging_complete)
        events = [json.loads(line) for line in (client.output_dir / "events.jsonl").read_text().splitlines()]
        self.assertEqual([e["index"] for e in events if e["kind"] == "accepted_audit"], list(range(30)))
        raw = [json.loads(line) for line in (client.output_dir / "raw.jsonl").read_text().splitlines()]
        sent = {(f.sequence, f.command, f.axis) for f in transport.frames}
        self.assertEqual({(e["sequence"], e["command"], e["axis"]) for e in raw if e["kind"] == "tx_raw"}, sent)
        self.assertTrue(all(not thread.is_alive() for thread in client._threads))
        client.close()
        self.assertTrue(client.logging_complete)

    def test_close_never_waits_on_active_log_callback_or_transport(self):
        for operation in ("write", "flush", "fsync", "callback", "transport"):
            with self.subTest(operation=operation):
                entered, release = threading.Event(), threading.Event()
                self.releases.append(release)
                def sink(event):
                    if event["kind"] == "audit_probe":
                        entered.set()
                        release.wait(2)
                client, transport, safety = self.client(event_sink=sink if operation == "callback" else None)
                self.reply_queries_and_stops(transport)
                client.AUDIT_PROGRESS_TIMEOUT = 2
                def check_close():
                    begin = time.monotonic()
                    client.close()
                    self.assertLess(time.monotonic() - begin, .6)
                    self.assertFalse(client.logging_complete)
                    self.assertFalse(safety.log_healthy)
                    if operation != "transport":
                        self.assertTrue(transport.closed)
                if operation in ("write", "flush", "fsync"):
                    with self.stall_audit(client, operation) as (entered, release, file):
                        client._record("audit_probe", durable=operation == "fsync")
                        self.assertTrue(entered.wait(.5))
                        check_close()
                        self.assertFalse(file.closed)  # no caller closing active descriptor
                        release.set()
                else:
                    if operation == "callback":
                        client._record("audit_probe")
                        self.assertTrue(entered.wait(.5))
                    else:
                        original_close = transport.close
                        def delayed_close():
                            entered.set()
                            release.wait(2)
                            original_close()
                        transport.close = delayed_close
                    check_close()
                    self.assertTrue(entered.is_set())
                    release.set()
                for thread in client._threads:
                    thread.join(.5)
                self.assertFalse(any(t.is_alive() for t in client._threads))
                self.assertFalse(client.logging_complete)

    def test_backlog_age_expires_even_when_worker_keeps_progressing(self):
        client, transport, safety = self.client(heartbeat=True)
        self.reply_queries_and_stops(transport)
        client.AUDIT_PROGRESS_TIMEOUT = .12
        file = client._logs["events"]
        writes = []
        class Log:
            def write(self, data):
                if '"kind": "backlog_probe"' in data:
                    writes.append(time.monotonic())
                    time.sleep(.03)  # each operation is well below the timeout
                return file.write(data)
            def __getattr__(self, name):
                return getattr(file, name)
        client._logs["events"] = Log()
        for index in range(12):
            client._record("backlog_probe", index=index)
        self.eventually(lambda: not safety.log_healthy, timeout=.4)
        self.assertGreaterEqual(len(writes), 3)
        self.assertTrue(client.wait_stops(.2))
        self.assertTrue(any(e["kind"] == "fault" and e.get("reason") == "log_progress_timeout" for e in client.events))
        client.close()
        self.assertFalse(client.logging_complete)

    def test_callback_failure_first_during_close_is_not_logging_complete(self):
        called = []
        def sink(event):
            if event["kind"] == "stop_sent":
                called.append(event)
                raise RuntimeError("close-only observer failure")
        client, transport, safety = self.client(event_sink=sink)
        self.reply_queries_and_stops(transport)
        self.assertTrue(client.healthy)
        self.assertTrue(safety.log_healthy)
        client.close()
        self.assertEqual(len(called), 1)
        self.assertFalse(client.logging_complete)
        self.assertFalse(safety.log_healthy)
        self.assertTrue(any(e["kind"] == "fault" and "event_sink_failed" in e["reason"] for e in client.events))

    def test_aborted_callback_during_close_is_not_logging_complete(self):
        for failure in (SystemExit, KeyboardInterrupt):
            with self.subTest(failure=failure.__name__):
                called = []
                def sink(event):
                    if event["kind"] == "stop_sent":
                        called.append(event)
                        raise failure("close-only observer abort")
                client, transport, safety = self.client(event_sink=sink)
                self.reply_queries_and_stops(transport)
                self.assertTrue(client.healthy)
                client.close()
                self.assertEqual(len(called), 1)
                self.assertFalse(client.logging_complete)
                self.assertFalse(safety.log_healthy)
                self.assertFalse(client._callback_queue)
                self.assertFalse(any(t.is_alive() for t in client._threads))
                self.assertTrue(any(e["kind"] == "fault" and "event_sink_failed" in e["reason"] for e in client.events))

    def test_aborted_log_finalize_or_close_is_not_logging_complete(self):
        for operation in ("fsync", "close"):
            for failure in (SystemExit, KeyboardInterrupt):
                with self.subTest(operation=operation, failure=failure.__name__):
                    client, transport, safety = self.client()
                    self.reply_queries_and_stops(transport)
                    if operation == "fsync":
                        with mock.patch.object(engine.os, "fsync", side_effect=failure("audit finalize abort")):
                            client.close()
                        reason = "log_finalize_failed"
                    else:
                        file = client._logs["events"]
                        class Log:
                            def close(self):
                                file.close()
                                raise failure("audit close abort")
                            def __getattr__(self, name):
                                return getattr(file, name)
                        client._logs["events"] = Log()
                        client.close()
                        reason = "log_close_failed"
                    self.assertFalse(client.logging_complete)
                    self.assertFalse(safety.log_healthy)
                    self.assertTrue(all(file.closed for file in client._logs.values()))
                    self.assertFalse(any(t.is_alive() for t in client._threads))
                    self.assertTrue(any(e["kind"] == "fault" and reason in e["reason"] for e in client.events))

    def test_short_log_write_latches_failure_never_claims_complete(self):
        client, transport, safety = self.client()
        self.reply_queries_and_stops(transport)
        file = client._logs["events"]
        class Log:
            def write(self, data):
                if '"kind": "short_write_probe"' in data:
                    return file.write(data[:len(data) // 2])
                return file.write(data)
            def __getattr__(self, name):
                return getattr(file, name)
        client._logs["events"] = Log()
        client._record("short_write_probe")
        self.eventually(lambda: not safety.log_healthy)
        self.assertTrue(client.wait_stops(.3))
        self.assertFalse(safety.allow_motion)
        client.close()
        self.assertFalse(client.logging_complete)
        self.assertTrue(any(e["kind"] == "fault" and "short audit log write" in e["reason"] for e in client.events))

    def test_final_fsync_failure_during_close_is_not_logging_complete(self):
        client, transport, safety = self.client()
        self.reply_queries_and_stops(transport)
        self.assertTrue(client.healthy)
        with mock.patch.object(engine.os, "fsync", side_effect=OSError("shutdown fsync failure")):
            client.close()
        self.assertFalse(client.logging_complete)
        self.assertFalse(safety.log_healthy)
        self.assertTrue(all(file.closed for file in client._logs.values()))
        self.assertTrue(any(e["kind"] == "fault" and "log_finalize_failed" in e["reason"] for e in client.events))

    def test_log_close_failure_never_claims_logging_complete(self):
        client, transport, safety = self.client()
        self.reply_queries_and_stops(transport)
        file = client._logs["events"]
        class Log:
            def __getattr__(self, name):
                return getattr(file, name)
            def close(self):
                file.close()
                raise OSError("final audit close failure")
        client._logs["events"] = Log()
        client.close()
        self.assertFalse(client.logging_complete)
        self.assertFalse(safety.log_healthy)
        self.assertTrue(file.closed)
        self.assertTrue(any(e["kind"] == "fault" and "log_close_failed" in e["reason"] for e in client.events))

    def test_real_delayed_heartbeat_full_write_revokes_before_reset(self):
        entered, release = threading.Event(), threading.Event()
        self.releases.append(release)
        transport, times = MemoryTransport(), []
        original_write = transport.write
        count = [0]
        def write(raw):
            if decode_frame(raw).command == COMMANDS["HEARTBEAT"]:
                count[0] += 1
                if count[0] == 2:
                    entered.set()
                    release.wait(1)
                result = original_write(raw)
                times.append(time.monotonic())
                return result
            return original_write(raw)
        transport.write = write
        self.reply_queries_and_stops(transport)
        client, _, safety = self.client(transport=transport, heartbeat=True)
        self.assertTrue(entered.wait(.5))
        time.sleep(.24)
        release.set()
        self.sent(transport, COMMANDS["STOP_ALL"])
        self.assertGreater(times[1] - times[0], .2)
        self.assertTrue(any("200ms" in reason for reason in safety.revocations))
        self.assertFalse(client.healthy)
        self.assertFalse(safety.allow_motion)
        self.assertEqual([f.command for f in transport.frames[2:4]], [COMMANDS["AUX_STOP"], COMMANDS["STOP_ALL"]])
        self.assertTrue(client.wait_stops(.3))

    def test_prewrite_gap_cancels_unsent_slot_and_orders_stop_before_hb(self):
        clock = FakeClock()
        client, transport, safety = self.client(clock=clock, heartbeat=True)
        self.reply_queries_and_stops(transport)
        self.sent(transport, COMMANDS["HEARTBEAT"])
        original = client._record
        def record(kind, **fields):
            accepted = original(kind, **fields)
            if kind == "tx_attempt" and fields["command"] == 0x50:
                clock.advance(.25)
            return accepted
        with mock.patch.object(client, "_record", side_effect=record):
            with self.assertRaises(RuntimeError):
                client.request(0x50, 1, timeout=.5)
        self.sent(transport, COMMANDS["STOP_ALL"])
        self.eventually(lambda: not client.ordinary_unresolved)
        self.assertFalse(transport.matching(0x50))
        self.assertTrue(any("200ms" in reason for reason in safety.revocations))
        self.assertEqual([f.command for f in transport.frames[1:3]], [COMMANDS["AUX_STOP"], COMMANDS["STOP_ALL"]])
        self.assertFalse(any(e["kind"] == "tx_raw" and e["command"] == 0x50 for e in client.events))

    def test_serial_lazy_import_safe_rts_dtr_and_warning_no_hardware(self):
        order = []
        class FakeSerial:
            def __init__(self, **kwargs):
                order.append(("construct", kwargs))
                self._rts = self._dtr = True
            @property
            def rts(self):
                return self._rts
            @rts.setter
            def rts(self, value):
                order.append(("rts", value))
                self._rts = value
            @property
            def dtr(self):
                return self._dtr
            @dtr.setter
            def dtr(self, value):
                order.append(("dtr", value))
                self._dtr = value
            def open(self):
                order.append(("open", self.port))
                assert not self.rts and not self.dtr
            def close(self):
                order.append(("close",))
        with mock.patch.dict("sys.modules", {"serial": types.SimpleNamespace(Serial=FakeSerial)}):
            with self.assertWarnsRegex(RuntimeWarning, "RTS/DTR"):
                transport = engine.SerialTransport("FAKE-NOT-HARDWARE")
            transport.close()
        self.assertEqual(order[0][1]["timeout"], .05)
        self.assertEqual(order[0][1]["write_timeout"], .1)
        self.assertEqual(order[0][1]["port"], None)
        self.assertLess(order.index(("rts", False)), order.index(("open", "FAKE-NOT-HARDWARE")))
        self.assertLess(order.index(("dtr", False)), order.index(("open", "FAKE-NOT-HARDWARE")))

    def test_socket_localhost_url_bounded_reads_writes_disconnect(self):
        urls = ("socket://localhost:1234", "socket://192.0.2.1:1234", "socket://127.0.0.1:1234/path",
                "socket://user@127.0.0.1:1234", "socket://127.0.0.1:1234?x=1")
        for url in urls:
            with self.subTest(url=url), mock.patch.object(engine.socket, "create_connection") as connect:
                with self.assertRaises(ValueError):
                    SocketTransport(url)
                connect.assert_not_called()
        listener = socket.socket()
        self.addCleanup(listener.close)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        transport = SocketTransport(f"socket://127.0.0.1:{listener.getsockname()[1]}")
        self.addCleanup(transport.close)
        peer, _ = listener.accept()
        self.addCleanup(peer.close)
        self.assertEqual(transport.read(10), b"")
        self.assertEqual(transport.write(b"abc"), 3)
        self.assertEqual(peer.recv(3), b"abc")
        peer.close()
        with self.assertRaises(ConnectionError):
            transport.read(10)

    def test_sequence_never_wraps_into_old_identity(self):
        client, transport, _ = self.client()
        with client._cv:
            client._sequence = 0xFFFF
        with self.assertRaisesRegex(RuntimeError, "sequence space exhausted"):
            client.request(0x50, 1)
        self.assertEqual(transport.frames, [])
        client.set_tx_silence(True)

if __name__ == "__main__":
    unittest.main()
