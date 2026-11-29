"""Headless lifecycle tests for the Tkinter hardware acceptance session."""
from __future__ import annotations

import threading
import time
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

from tests.serial_protocol_assistant.hardware_acceptance_gui import (
    DEFAULT_MODE,
    DEFAULT_SUITE,
    GUI_COMMANDS,
    GUI_SUITES,
    GuiConfig,
    GuiStateModel,
    HardwareAcceptanceSession,
    SESSION_STATE_COMPLETE,
    SESSION_STATE_FAILED,
    SESSION_STATE_RUNNING,
    available_suites,
    command_for,
    list_serial_ports,
    main,
)


class _FakeTransport:
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


class _FakeClient:
    def __init__(self, transport, output_dir, **kwargs):
        self.transport = transport
        self.output_dir = Path(output_dir)
        self.kwargs = kwargs
        self.started = False
        self.closed = False
        self.stop_calls = []
        self.stop_done = threading.Event()
        sink = kwargs.get("event_sink")
        if sink:
            sink({"kind": "fake_client_ready", "source": "test"})

    def start(self):
        self.started = True

    def emergency_stop(self, reason):
        self.stop_calls.append(reason)
        self.stop_done.set()

    def wait_stops(self, timeout):
        return self.stop_done.wait(timeout)

    def close(self):
        self.closed = True


class HardwareAcceptanceGuiHeadlessTests(unittest.TestCase):
    def test_safe_defaults_are_demo_bench_and_no_clear(self):
        config = GuiConfig()
        self.assertTrue(config.demo)
        self.assertIsNone(config.port)
        self.assertEqual(config.suite, DEFAULT_SUITE)
        self.assertEqual(DEFAULT_MODE, "bench")
        self.assertNotIn("clear", " ".join(GUI_COMMANDS).lower())
        with self.assertRaises(ValueError):
            GuiConfig(demo=False)

    def test_gui_main_accepts_explicit_demo_flag_without_opening_tk(self):
        with patch("tests.serial_protocol_assistant.hardware_acceptance_gui.launch") as launch:
            self.assertEqual(main(["--demo", "--suite", "protocol"]), 0)
            config = launch.call_args.kwargs["config"]
            self.assertTrue(config.demo)
            self.assertIsNone(config.port)
            self.assertEqual(config.suite, "protocol")

    def test_gui_main_rejects_demo_and_port_together(self):
        with patch("tests.serial_protocol_assistant.hardware_acceptance_gui.launch") as launch:
            with self.assertRaises(SystemExit) as raised:
                main(["--demo", "--port", "COM5"])
            self.assertEqual(raised.exception.code, 2)
            launch.assert_not_called()

    def test_importable_without_tk_root_and_public_helpers(self):
        self.assertEqual(available_suites(), GUI_SUITES)
        self.assertEqual(command_for("safety_stop"), "emergency_stop")
        self.assertIsNone(command_for("clear_diagnostic"))
        self.assertIsInstance(list_serial_ports(), list)
        model = GuiStateModel()
        model.mark_demo()
        self.assertIn("未打开串口", model.connection_text)
        self.assertIn("不代表", model.heartbeat_text)

    def test_drain_events_requires_positive_limit(self):
        session = HardwareAcceptanceSession(GuiConfig())
        with self.assertRaises(ValueError):
            session.drain_events(0)
        with self.assertRaises(ValueError):
            session.drain_events(-1)

    def test_demo_uses_simulation_only_and_writes_report_in_worker(self):
        calls = []
        report_calls = []

        def simulate(*, suite, output_dir):
            calls.append(("simulate", suite, Path(output_dir)))
            return []

        def report_writer(output_dir, results, manifest):
            report_calls.append((Path(output_dir), results, manifest))
            return {"report_json": str(Path(output_dir) / "report.json")}

        with TemporaryDirectory() as temp:
            session = HardwareAcceptanceSession(
                GuiConfig(output_root=Path(temp)), simulation_runner=simulate,
                report_writer=report_writer,
                transport_factory=lambda *args: (_ for _ in ()).throw(AssertionError("serial in demo")),
                client_factory=lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError("client in demo")),
            )
            run_dir = session.start()
            self.assertTrue(session.wait(3))
            self.assertEqual(session.state, SESSION_STATE_COMPLETE)
            self.assertEqual(calls[0][0], "simulate")
            self.assertEqual(calls[0][1], DEFAULT_SUITE)
            self.assertEqual(calls[0][2], run_dir)
            self.assertEqual(len(report_calls), 1)
            self.assertTrue((run_dir / "session.json").exists())
            messages = [event.message for event in session.drain_events(100)]
            self.assertTrue(any("不打开串口" in message for message in messages))
            self.assertTrue(any("不自动CLEAR" in message for message in messages))

    def test_real_session_is_always_bench_and_closes_client(self):
        transport = _FakeTransport()
        client_box = []
        runner_calls = []

        def client_factory(transport_arg, output_dir, **kwargs):
            client = _FakeClient(transport_arg, output_dir, **kwargs)
            client_box.append(client)
            return client

        def hardware_runner(client, **kwargs):
            runner_calls.append(kwargs)
            return []

        with TemporaryDirectory() as temp:
            session = HardwareAcceptanceSession(
                GuiConfig(demo=False, port="COM_TEST", output_root=Path(temp)),
                transport_factory=lambda port, baud: transport,
                client_factory=client_factory,
                hardware_runner=hardware_runner,
                report_writer=lambda output_dir, results, manifest: {"report_json": "report.json"},
            )
            session.start()
            self.assertTrue(session.wait(3))
            self.assertEqual(session.state, SESSION_STATE_COMPLETE)
            self.assertEqual(runner_calls, [{"suite": DEFAULT_SUITE, "mode": "bench", "safety": None, "confirm": None}])
            self.assertTrue(client_box[0].started)
            self.assertTrue(client_box[0].closed)
            self.assertEqual(len(client_box[0].stop_calls), 1)
            self.assertTrue(transport.closed is False)  # client owns the transport lifecycle
            events = session.drain_events(100)
            self.assertTrue(any(event.kind == "client" for event in events))

    def test_safe_stop_is_nonblocking_and_runs_in_background(self):
        entered = threading.Event()
        release = threading.Event()

        def hardware_runner(client, **kwargs):
            entered.set()
            release.wait(3)
            return []

        with TemporaryDirectory() as temp:
            session = HardwareAcceptanceSession(
                GuiConfig(demo=False, port="COM_TEST", output_root=Path(temp)),
                transport_factory=lambda port, baud: _FakeTransport(),
                client_factory=_FakeClient,
                hardware_runner=hardware_runner,
                report_writer=lambda output_dir, results, manifest: {},
            )
            session.start()
            self.assertTrue(entered.wait(1))
            started = time.monotonic()
            self.assertTrue(session.safe_stop())
            elapsed = time.monotonic() - started
            self.assertLess(elapsed, 0.5)
            self.assertTrue(session.client.stop_done.wait(1))
            self.assertEqual(session.state, "STOPPING")
            release.set()
            self.assertTrue(session.wait(3))
            self.assertEqual(session.state, SESSION_STATE_COMPLETE)
            self.assertEqual(len(session.client.stop_calls), 1)

    def test_idle_safe_stop_does_not_send_a_frame(self):
        session = HardwareAcceptanceSession(GuiConfig())
        self.assertFalse(session.safe_stop())
        event = session.drain_events(10)[-1]
        self.assertEqual(event.kind, "safe_stop")
        self.assertFalse(event.data["sent"])

    def test_runner_failure_is_not_reported_as_pass(self):
        def fail_runner(*args, **kwargs):
            raise RuntimeError("injected failure")

        with TemporaryDirectory() as temp:
            session = HardwareAcceptanceSession(
                GuiConfig(output_root=Path(temp)), simulation_runner=fail_runner,
                report_writer=lambda output_dir, results, manifest: {},
            )
            session.start()
            self.assertTrue(session.wait(3))
            self.assertEqual(session.state, SESSION_STATE_FAILED)
            self.assertIsNotNone(session.error)


if __name__ == "__main__":
    unittest.main()
