"""Current PWM wire regressions; no serial port or motor is accessed."""
import struct
import unittest
from pathlib import Path

from tests.serial_protocol_assistant.cli_contract import (
    decode_vehicle_status, decode_status, decode_stop_all, response_result,
)
from tests.serial_protocol_assistant.cli_simulator import ScenarioDevice, NOT_SUPPORTED
from tests.serial_protocol_assistant.pipe_robot_serial_harness_stage2 import (
    Frame, TYPE_REQUEST, TYPE_RESPONSE, TYPE_STATUS, encode_frame as wire_encode,
)
from tools.pipe_robot_serial_assistant.app.protocol_core import (
    load_protocol, encode_frame, find_matching_frame, find_matching_command,
)


class VehiclePWMContractTests(unittest.TestCase):
    def frame(self, payload, **kwargs):
        return Frame(kwargs.get("frame_type", TYPE_RESPONSE), 0x1234,
                     kwargs.get("command", 0x78), kwargs.get("axis", 0), payload)

    def test_vehicle_status_reports_commanded_outputs_and_faults(self):
        status = decode_vehicle_status(self.frame(struct.pack("<HBHHBB", 0, 2, 1000, 350, 1, 3)))
        self.assertEqual((status["target_direction"], status["target_duty_permille"],
                          status["applied_duty_permille"]), (2, 1000, 350))
        self.assertTrue(status["fault"] and status["watchdog_latched"])
        self.assertNotIn("rpm", status)
        failed = decode_vehicle_status(self.frame(struct.pack("<H", 20)))
        self.assertIsNone(failed["applied_duty_permille"])
        self.assertIsNone(failed["fault"])

    def test_vehicle_status_rejects_bad_routing_lengths_ranges_and_reserved_flags(self):
        valid = struct.pack("<HBHHBB", 0, 1, 0, 0, 2, 0)
        for changes in ({"axis": 4}, {"command": 0x77}, {"frame_type": TYPE_STATUS}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                decode_vehicle_status(self.frame(valid, **changes))
        invalid = [b"\0\0", valid[:-1], valid + b"\0", struct.pack("<H", 20) + valid[2:]]
        for direction, target, applied, state, flags in (
            (0, 0, 0, 2, 0), (3, 0, 0, 2, 0), (1, 1001, 0, 2, 0),
            (1, 0, 1001, 2, 0), (1, 0, 0, 4, 0), (1, 0, 0, 2, 4),
        ):
            invalid.append(struct.pack("<HBHHBB", 0, direction, target, applied, state, flags))
        for payload in invalid:
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                decode_vehicle_status(self.frame(payload))

    def test_grinder_status_rejects_rpm_validity_and_failed_feedback(self):
        valid = [0, 0x0C, 0x1F, 4, 0, 0, 24000, 0, 3, 0, 0]
        payload = struct.pack("<HHHHIIIIBHB", *valid)
        self.assertEqual(decode_status(self.frame(payload, command=0x40, axis=4))["output_mode"], 3)
        invalid = valid.copy()
        invalid[1] |= 1  # The historical RPM slot is never valid in the PWM backend.
        with self.assertRaises(ValueError):
            decode_status(self.frame(struct.pack("<HHHHIIIIBHB", *invalid), command=0x40, axis=4))
        for index in (1, 2, 3, 6, 7, 8, 9):
            invalid = [20] + [0] * 10
            invalid[index] = 1
            with self.subTest(index=index), self.assertRaises(ValueError):
                decode_status(self.frame(struct.pack("<HHHHIIIIBHB", *invalid), command=0x40, axis=4))

    def test_simulator_rejects_old_grinder_rpm_and_zero_direction_brakes(self):
        d = ScenarioDevice(announce_on_heartbeat=False)
        d.handle(Frame(TYPE_REQUEST, 1, 2, 0, b""))
        for cmd, payload in ((0x10, b""), (0x22, struct.pack("<i", 500))):
            response = d.handle(Frame(TYPE_REQUEST, 2, cmd, 4, payload))[0]
            self.assertEqual(response_result(response), NOT_SUPPORTED)
        self.assertEqual(decode_status(d._status(4, 2))["data_valid"] & 1, 0)
        for mode, duty, expected in ((1, 800, 1), (2, 0, 3)):
            self.assertEqual(response_result(d.handle(Frame(TYPE_REQUEST, 3, 0x75, 4,
                             struct.pack("<BH", mode, duty)))[0]), 0)
            self.assertEqual(decode_status(d._status(4, 3))["output_mode"], expected)
        self.assertNotEqual(response_result(d.handle(Frame(TYPE_REQUEST, 4, 0x75, 4,
                            struct.pack("<BH", 0, 0)))[0]), 0)

    def test_vehicle_set_status_stop_all_and_watchdog_wire(self):
        d = ScenarioDevice(announce_on_heartbeat=False)
        def send(cmd, payload=b""):
            return d.handle(Frame(TYPE_REQUEST, 1, cmd, 0, payload))
        send(2)
        self.assertEqual(response_result(send(0x76, struct.pack("<BH", 2, 1000))[0]), 0)
        self.assertEqual(decode_vehicle_status(send(0x78)[0])["target_duty_permille"], 1000)
        aggregate = decode_stop_all(send(0x31)[0])
        self.assertEqual(aggregate["vehicle_result"], 0)
        self.assertEqual(decode_vehicle_status(send(0x78)[0])["applied_duty_permille"], 0)
        send(0x76, struct.pack("<BH", 1, 200))
        d.advance(500)
        status = decode_vehicle_status(send(0x78)[0])
        self.assertTrue(status["watchdog_latched"])
        self.assertEqual(status["applied_duty_permille"], 0)

    def test_gui_vehicle_encoding_and_response_routing_ignore_sequence_and_values(self):
        root = Path(__file__).resolve().parents[2]
        protocol = load_protocol(root / "tools/pipe_robot_serial_assistant/app/pipe_robot_protocol.json")
        command = next(c for c in protocol["commands"] if c["id"] == "set_vehicle")
        request = encode_frame(command["request"], {"direction": 2, "duty_permille": 1000, "sequence": 0x1234})
        self.assertEqual(request[7:13], bytes.fromhex("00 03 00 02 E8 03"))
        self.assertIs(find_matching_command(request, [command]), command)
        fields = {v["name"]: v for v in command["request"]["variables"]}
        self.assertEqual((fields["duty_permille"]["min"], fields["duty_permille"]["max"]), (0, 1000))
        for cmd, payload, expected in ((0x76, b"\x14\0", "set_vehicle_response"),
                (0x78, struct.pack("<HBHHBB", 0, 2, 1000, 350, 1, 0), "get_vehicle_status_response"),
                (0x78, b"\x14\0", "get_vehicle_status_error_response")):
            raw = wire_encode(self.frame(payload, command=cmd))
            self.assertEqual(find_matching_frame(raw, protocol["frames"])["id"], expected)
            wrong_axis = wire_encode(self.frame(payload, command=cmd, axis=4))
            self.assertIsNone(find_matching_frame(wrong_axis, protocol["frames"]))
        response = next(f for f in protocol["frames"] if f["id"] == "get_vehicle_status_response")
        offsets = {f["name"]: f["offset"] for f in response["decode"]}
        self.assertEqual((offsets["target_duty_permille"], offsets["applied_duty_permille"], offsets["flags"]), (13, 15, 18))


if __name__ == "__main__":
    unittest.main()
