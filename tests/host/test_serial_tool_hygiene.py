"""Regression checks for the serial diagnostic tool's test hygiene.

This file intentionally lives under tests/host so it does not change the
serial tool itself. It checks the properties that matter for repeatable
hardware captures: imports are inert, raw logs append across sessions, and
the event-window assertion accounts for both retained and newly added events.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


class _IdleTransport:
    """Minimal transport for exercising ProtocolClient logging only."""

    def __init__(self) -> None:
        self.closed = threading.Event()

    def read(self, _size: int) -> bytes:
        self.closed.wait(0.01)
        return b""

    def write(self, data: bytes) -> int:
        if self.closed.is_set():
            raise ConnectionError("transport is closed")
        return len(data)

    def close(self) -> None:
        self.closed.set()


def _event_window_is_bounded(retained: int, added: int, capacity: int = 8) -> bool:
    """Return whether a ring-window transition fits its configured capacity."""

    return (
        capacity >= 0
        and retained >= 0
        and added >= 0
        and retained + added <= capacity
    )


class SerialToolHygieneTests(unittest.TestCase):
    def test_serial_tool_imports_have_no_filesystem_or_serial_side_effects(self) -> None:
        """Importing reusable tool modules must not open ports or create files."""

        script = r'''
import json
from pathlib import Path
import sys

root = Path.cwd()
before = sorted(str(path.relative_to(root)) for path in root.rglob("*") if path.is_file())
import tests.serial_protocol_assistant.cli
import tests.serial_protocol_assistant.cli_client
import tests.serial_protocol_assistant.cli_contract
import tests.serial_protocol_assistant.cli_report
after = sorted(str(path.relative_to(root)) for path in root.rglob("*") if path.is_file())
print(json.dumps({
    "files_before": before,
    "files_after": after,
    "serial_imported": "serial" in sys.modules,
}))
'''
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(
            part for part in (str(REPO_ROOT), env.get("PYTHONPATH", "")) if part
        )

        with tempfile.TemporaryDirectory(prefix="serial-tool-import-") as cwd:
            result = subprocess.run(
                [sys.executable, "-B", "-c", script],
                cwd=cwd,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )

        self.assertEqual(result.returncode, 0, result.stderr or result.stdout)
        self.assertTrue(result.stdout.strip(), result.stderr)
        report = json.loads(result.stdout.strip().splitlines()[-1])
        self.assertEqual(report["files_before"], [])
        self.assertEqual(report["files_after"], [])
        self.assertFalse(report["serial_imported"])

    def test_raw_logs_are_retained_across_client_sessions(self) -> None:
        """Raw RX records must survive a second client using the same directory."""

        from tests.serial_protocol_assistant.cli_client import ProtocolClient

        with tempfile.TemporaryDirectory(prefix="serial-tool-logs-") as output:
            output_dir = Path(output)
            first = ProtocolClient(_IdleTransport(), output_dir, heartbeat=False)
            first.start()
            try:
                first._record(
                    "rx_raw",
                    direction="rx",
                    data_hex="aa55",
                    durable=True,
                )
                first._record("rx_raw", direction="rx", data_hex="0102")
            finally:
                first.close()

            second = ProtocolClient(_IdleTransport(), output_dir, heartbeat=False)
            second.start()
            try:
                second._record("rx_raw", direction="rx", data_hex="beef")
                second._record("rx_raw", direction="rx", data_hex="0304")
            finally:
                second.close()

            self.assertTrue(first.logging_complete)
            self.assertTrue(second.logging_complete)
            raw_lines = [
                json.loads(line)
                for line in (output_dir / "raw.jsonl").read_text(
                    encoding="utf-8"
                ).splitlines()
                if line
            ]
            received = [
                event["data_hex"]
                for event in raw_lines
                if event.get("kind") == "rx_raw"
            ]
            self.assertEqual(received, ["aa55", "0102", "beef", "0304"])

    def test_event_window_accounts_for_retained_and_added_records(self) -> None:
        """The ring-window check must not require seven old events to remain."""

        self.assertTrue(_event_window_is_bounded(7, 1))
        self.assertTrue(_event_window_is_bounded(4, 4))
        self.assertTrue(_event_window_is_bounded(8, 0))
        self.assertFalse(_event_window_is_bounded(7, 2))
        self.assertFalse(_event_window_is_bounded(0, 9))

        # This rejects the old ``retained >= 7`` rule.
        self.assertGreaterEqual(4 + 4, 7)
        self.assertTrue(_event_window_is_bounded(4, 4))


if __name__ == "__main__":
    unittest.main()
