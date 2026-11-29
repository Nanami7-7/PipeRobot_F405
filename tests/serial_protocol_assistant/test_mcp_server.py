"""Focused security and lifecycle tests for the local stdio MCP server."""
from __future__ import annotations

import io
import json
import tempfile
import time
import threading
import unittest
from pathlib import Path

from tests.serial_protocol_assistant.mcp_server import MCPServer


class FakeClient:
    def __init__(self, output_dir):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        (self.output_dir / "events.jsonl").write_text('{"kind":"started"}\n', encoding="utf-8")
        (self.output_dir / "raw.jsonl").write_text('{"kind":"tx_raw","data":"00"}\n', encoding="utf-8")
        self.healthy = True
        self.ordinary_unresolved = False
        self.logging_complete = None
        self.events = [{"kind": "started"}]
        self.diagnostics = []
        self.calls = []
        self.closed = False
        self.silence = False
        self.stop_ok = True
        self.stop_entered = threading.Event()

    def emergency_stop(self, reason):
        self.calls.append(("stop", reason))

    def wait_stops(self, timeout=2.0):
        self.calls.append(("wait_stops", timeout))
        self.stop_entered.set()
        return self.stop_ok

    def set_tx_silence(self, enabled):
        self.calls.append(("silence", enabled))
        self.silence = enabled

    def close(self):
        self.calls.append(("close",))
        self.closed = True


class MCPServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.clients = []
        def factory(**kw):
            c = FakeClient(kw["output_dir"])
            self.clients.append(c)
            return c
        self.server = MCPServer(operator_token="secret", client_factory=factory,
                                ports_provider=lambda: {"available": True, "ports": [{"device": "COM7"}]},
                                log_root=self.temp.name)

    def tearDown(self):
        self.server.serve(io.StringIO(""), io.StringIO())
        self.temp.cleanup()

    def call(self, name, arguments=None):
        response = self.server.handle({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                                       "params": {"name": name, "arguments": arguments or {}}})
        return json.loads(response["result"]["content"][0]["text"]), response["result"].get("isError", False)

    def start(self, **kw):
        return self.call("start_session", {"port": "COM7", **kw})

    def test_mcp_protocol_and_tool_surface_has_no_raw_or_clear(self):
        init = self.server.handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        self.assertIn("protocolVersion", init["result"])
        listing = self.server.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        names = {t["name"] for t in listing["result"]["tools"]}
        expected = {"list_ports", "start_session", "session_status", "list_cases", "observe",
                    "continue_observation", "safe_stop", "get_session_logs", "close_session"}
        self.assertEqual(names, expected)
        self.assertFalse(any("raw" in n or "clear" in n or "watchdog" in n or "motion" in n
                             for n in names))
        result, error = self.call("pause_tx_for_watchdog_test", {"duration_s": 1})
        self.assertTrue(error)
        self.assertEqual(result["error"], "UNKNOWN_TOOL")
        self.assertEqual(self.server.handle({"jsonrpc": "2.0", "method": "notifications/initialized"}), None)

    def test_json_rpc_errors(self):
        self.assertEqual(self.server.handle_line("{")["error"]["code"], -32700)
        self.assertEqual(self.server.handle({"jsonrpc": "2.0", "id": 1, "method": "nope"})["error"]["code"], -32601)
        self.assertEqual(self.server.handle({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": []})["error"]["code"], -32602)
        self.assertEqual(self.server.handle({"jsonrpc": "2.0", "method": "ping"}), None)

    def test_list_ports_and_missing_port_fail_closed(self):
        ports, err = self.call("list_ports")
        self.assertTrue(ports["available"])
        self.assertFalse(err)
        result, err = self.call("start_session", {"port": "COM404"})
        self.assertTrue(err)
        self.assertEqual(result["error"], "PORT_NOT_FOUND")
        unavailable = MCPServer(operator_token="secret", ports_provider=lambda: {"available": False, "ports": [], "error": "missing"})
        out = unavailable._tool("list_ports", {})
        self.assertFalse(out["isError"])
        self.assertIn("available", out["content"][0]["text"])
        self.assertTrue(unavailable._tool("start_session", {"port": "COM1"})["isError"])

    def test_bench_default_is_non_motion_and_logs_are_scoped(self):
        result, error = self.start()
        self.assertFalse(error)
        self.assertEqual(result["mode"], "bench")
        self.assertFalse(result["motion_commands_exposed"])
        self.assertFalse(any(c[0] == "motion" for c in self.clients[0].calls))
        logs, error = self.call("get_session_logs", {"max_lines": 5})
        self.assertFalse(error)
        self.assertIn("events.jsonl", logs["files"])
        self.assertNotIn("secret", json.dumps(logs))

    def test_motion_session_is_rejected_and_never_exposes_motion_or_watchdog_tools(self):
        result, error = self.start(mode="motion")
        self.assertTrue(error)
        self.assertEqual(result["error"], "MOTION_NOT_EXPOSED")
        self.assertEqual(self.clients, [])
        names = {t["name"] for t in self.server.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})["result"]["tools"]}
        self.assertFalse(any(x in names for x in ("run_motion", "move", "send_command", "pause_tx_for_watchdog_test")))

    def test_watchdog_pause_dispatch_is_disabled_even_with_legacy_arguments(self):
        self.start()
        result, error = self.call("pause_tx_for_watchdog_test", {"confirmation_token": "secret", "duration_s": 1})
        self.assertTrue(error)
        self.assertEqual(result["error"], "UNKNOWN_TOOL")
        self.assertFalse(self.clients[0].silence)
        self.assertFalse(any(call[0] == "silence" for call in self.clients[0].calls))


    def test_list_cases_is_bounded_and_does_not_execute(self):
        cases, error = self.call("list_cases", {"suite": "full", "limit": 1})
        self.assertFalse(error)
        self.assertEqual(len(cases["cases"]), 1)
        self.assertGreaterEqual(cases["total_cases"], len(cases["cases"]))
        self.assertIn("truncated", cases)
        self.assertEqual(self.clients, [])
        result, error = self.call("list_cases", {"limit": 0})
        self.assertTrue(error)
        self.assertEqual(result["error"], "INVALID_LIMIT")
        result, error = self.call("list_cases", {"limit": 201})
        self.assertTrue(error)
        self.assertEqual(result["error"], "INVALID_LIMIT")

    def test_safe_stop_reports_protocol_not_physical_confirmation(self):
        self.start()
        result, _ = self.call("safe_stop")
        self.assertTrue(result["protocol_stop_confirmed"])
        self.assertFalse(result["physical_stop_verified"])
        self.clients[0].stop_ok = False
        result, _ = self.call("safe_stop")
        self.assertFalse(result["ok"])

    def test_observation_wait_is_bounded_and_does_not_block_safe_stop(self):
        self.start()
        outputs = []
        thread = threading.Thread(target=lambda: outputs.append(self.call("continue_observation", {"cursor": 1, "timeout_s": 1})))
        thread.start()
        time.sleep(.05)
        stopped, error = self.call("safe_stop")
        thread.join(1.5)
        self.assertFalse(error)
        self.assertTrue(stopped["protocol_stop_confirmed"])
        self.assertFalse(thread.is_alive())

    def test_close_stops_and_cleans_client_and_session(self):
        self.start()
        result, error = self.call("close_session")
        self.assertFalse(error)
        self.assertTrue(result["closed"])
        self.assertIsNone(self.server._session)
        self.assertTrue(self.clients[0].closed)
        self.assertTrue(any(call[0] == "stop" for call in self.clients[0].calls))
        self.assertFalse(any(call[0] == "silence" for call in self.clients[0].calls))

    def test_close_reports_unconfirmed_stop_and_requires_emergency_stop(self):
        self.start()
        self.clients[0].stop_ok = False
        result, error = self.call("close_session")
        self.assertFalse(error)
        self.assertTrue(result["closed"])
        self.assertFalse(result["ok"])
        self.assertFalse(result["protocol_stop_confirmed"])
        self.assertFalse(result["physical_stop_verified"])
        self.assertTrue(result["requires_emergency_stop"])
        self.assertTrue(any("not confirmed" in item for item in result["errors"]))
        self.assertTrue(self.clients[0].closed)

    def test_concurrent_start_creates_exactly_one_session(self):
        barrier = threading.Barrier(3)
        outcomes = []
        def runner():
            barrier.wait()
            outcomes.append(self.start())
        a = threading.Thread(target=runner)
        b = threading.Thread(target=runner)
        a.start(); b.start(); barrier.wait(); a.join(); b.join()
        self.assertEqual(len(self.clients), 1)
        self.assertEqual(sum(not error for _, error in outcomes), 1)

    def test_serve_uses_one_json_rpc_response_per_line_and_closes(self):
        incoming = io.StringIO('{"jsonrpc":"2.0","id":1,"method":"ping"}\n')
        outgoing = io.StringIO()
        self.server.serve(incoming, outgoing)
        self.assertEqual(json.loads(outgoing.getvalue())["result"], {})


if __name__ == "__main__":
    unittest.main()
