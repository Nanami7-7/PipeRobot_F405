from __future__ import annotations

import unittest
from pathlib import Path

from tools.pipe_robot_serial_assistant.app.protocol_core import (
    find_matching_frame,
    load_protocol,
)


REPO_ROOT = Path(__file__).resolve().parents[2]
PROTOCOL_PATH = REPO_ROOT / "tests" / "serial_protocol_assistant" / "pipe_robot_protocol.json"


class SerialProtocolAssetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        protocol = load_protocol(PROTOCOL_PATH)
        cls.frames = protocol["frames"]

    def frame(self, frame_id):
        return next(frame for frame in self.frames if frame["id"] == frame_id)

    @staticmethod
    def wire(prefix: bytes, payload_length: int) -> bytes:
        return prefix + bytes(payload_length) + b"\x00\x00"

    def test_motor_status_match_uses_type_command_and_variable_sequence(self):
        frame = self.frame("status_0x82")
        received = self.wire(bytes.fromhex("A5 5A 01 82 34 12 40 02 28 00"), 40)
        self.assertIs(find_matching_frame(received, [frame]), frame)

        wrong_type = self.wire(bytes.fromhex("A5 5A 01 81 34 12 40 02 28 00"), 40)
        self.assertIsNone(find_matching_frame(wrong_type, [frame]))

    def test_axis4_status_match_requires_axis_four(self):
        frame = self.frame("status_0x82_axis4")
        received = self.wire(bytes.fromhex("A5 5A 01 82 78 56 40 04 1C 00"), 28)
        self.assertIs(find_matching_frame(received, [frame]), frame)

        wrong_axis = self.wire(bytes.fromhex("A5 5A 01 82 78 56 40 03 1C 00"), 28)
        self.assertIsNone(find_matching_frame(wrong_axis, [frame]))

    def test_set_dc_output_fields_encode_mode_and_little_endian_duty(self):
        from tools.pipe_robot_serial_assistant.app.protocol_core import encode_frame

        command = next(item for item in load_protocol(PROTOCOL_PATH)["commands"]
                       if item["id"] == "set_dc_output")
        request = command["request"]
        self.assertEqual(request["variables"][1]["choices"], {
            "1": "正转 FORWARD",
            "2": "反转 REVERSE", "3": "刹车 BRAKE",
        })
        self.assertEqual(request["variables"][2]["max"], 1000)
        request = dict(request)
        request["data"] = "A5 5A 01 01 34 12 75 04 03 00 02 E8 03"
        request["variables"] = [dict(item) for item in request["variables"]]
        request["variables"][1]["default"] = 2
        request["variables"][2]["default"] = 1000
        encoded = encode_frame(request)
        self.assertEqual(encoded[10:13], bytes((2, 0xE8, 0x03)))

    def test_assistant_and_test_protocol_assets_match(self):
        assistant = load_protocol(REPO_ROOT / "tools" / "pipe_robot_serial_assistant" /
                                  "app" / "pipe_robot_protocol.json")
        test_asset = load_protocol(PROTOCOL_PATH)
        self.assertEqual(assistant, test_asset)

    def test_diagnostic_match_accepts_runtime_sequence(self):
        frame = self.frame("diagnostic_0x83")
        received = self.wire(bytes.fromhex("A5 5A 01 83 9A BC 00 00 0A 00"), 10)
        self.assertIs(find_matching_frame(received, [frame]), frame)


if __name__ == "__main__":
    unittest.main()
