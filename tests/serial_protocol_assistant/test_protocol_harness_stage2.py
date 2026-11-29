"""Unittest coverage for the independent PipeRobot serial protocol harness."""
from __future__ import annotations

import struct
import unittest

from pipe_robot_serial_harness_stage2 import (
    ACK_ABORT, ACK_COMPLETE, ACK_NACK, ACK_NEXT, ALL_FRAGMENTS,
    ACK_TIMEOUT_MS, CANCEL_CLEAR, CLEAR_TRANSFER, COMMANDS, CONFIRM_CLEAR,
    DIAG_DATA_MAX, DiagnosticAck, DiagnosticReassembler, DiagnosticTransferSender,
    Frame, ProtocolError, REQUEST_CLEAR, StreamingParser, TYPE_DIAGNOSTIC,
    TYPE_REQUEST, TYPE_STATUS, VERSION, crc16_modbus, decode_frame,
    encode_frame, expected_response, make_clear_request, make_diagnostic_frame, make_request,
    pack_i64, unpack_i64, validate_diagnostic, validate_request,
)


class FrameCodecTests(unittest.TestCase):
    def test_crc_modbus_known_vector_and_round_trip(self):
        self.assertEqual(crc16_modbus(b"123456789"), 0x4B37)
        frame = make_request(COMMANDS["CAMERA_LIGHT_SET"], 0, b"\x01", 0x1234)
        raw = encode_frame(frame)
        self.assertEqual(raw[:2], b"\xA5\x5A")
        self.assertEqual(decode_frame(raw), frame)

    def test_all_26_commands_are_represented(self):
        self.assertEqual(len(COMMANDS), 26)
        self.assertEqual(len(set(COMMANDS.values())), 26)

    def test_every_command_accepts_its_contract(self):
        c = COMMANDS
        cases = {
            "GET_DEVICE_INFO": (0, b""),
            "HEARTBEAT": (0, b""),
            "CLEAR_WATCHDOG": (0, b""),
            "ENABLE": (1, b""), "DISABLE": (2, b""),
            "MOVE_RELATIVE": (3, pack_i64(-1)),
            "MOVE_ABSOLUTE": (1, pack_i64((1 << 63) - 1)),
            "SET_VELOCITY": (2, struct.pack("<i", -100)),
            "STOP": (3, b""), "STOP_ALL": (0, b""),
            "GET_STATUS": (1, b""), "GET_MODE": (2, b""),
            "SET_MODE": (3, b"\x05"),
            "AUX_FORWARD": (0, b""), "AUX_REVERSE": (0, b""),
            "AUX_STOP": (0, b""), "CAMERA_LIGHT_SET": (0, b"\x00"),
            "GET_AUX_STATUS": (0, b""),
            "SET_DC_OUTPUT": (4, struct.pack("<BH", 2, 1000)),
            "SET_VEHICLE": (0, struct.pack("<BH", 1, 1000)),
            "STOP_VEHICLE": (0, b""),
            "GET_VEHICLE_STATUS": (0, b""),
            "CLEAR_VEHICLE_FAULT": (0, b""),
            "GET_REBOOT_DIAGNOSTIC": (0, b"\x00\x00"),
            "ACK_REBOOT_DIAGNOSTIC": (0, struct.pack("<HBH", 7, ACK_NEXT, 0)),
            "CLEAR_REBOOT_DIAGNOSTIC": (0, b"\x00\x01\x00"),
        }
        self.assertEqual(set(cases), set(COMMANDS))
        for name, (axis, payload) in cases.items():
            with self.subTest(command=name):
                frame = make_request(c[name], axis, payload)
                self.assertEqual(frame.payload, payload)

    def test_every_command_rejects_wrong_payload_length(self):
        for name, command in COMMANDS.items():
            legal = make_request_for_test(command)
            wrong = legal.payload + b"\x00"
            with self.subTest(command=name):
                with self.assertRaises(ProtocolError):
                    validate_request(Frame(TYPE_REQUEST, 1, command, legal.axis, wrong))

    def test_single_axis_commands_cover_axes_1_2_3(self):
        for name in ("ENABLE", "DISABLE", "STOP", "GET_STATUS", "GET_MODE",
                     "MOVE_RELATIVE", "MOVE_ABSOLUTE", "SET_VELOCITY", "SET_MODE"):
            for axis in (1, 2, 3):
                payload = {
                    "MOVE_RELATIVE": pack_i64(0), "MOVE_ABSOLUTE": pack_i64(0),
                    "SET_VELOCITY": b"\x00\x00\x00\x00", "SET_MODE": b"\x00",
                }.get(name, b"")
                with self.subTest(command=name, axis=axis):
                    validate_request(make_request(COMMANDS[name], axis, payload))

    def test_illegal_axes_for_global_and_single_axis_commands(self):
        global_commands = ("HEARTBEAT", "CLEAR_WATCHDOG", "STOP_ALL",
                           "AUX_FORWARD", "AUX_REVERSE", "AUX_STOP",
                           "CAMERA_LIGHT_SET", "GET_AUX_STATUS",
                           "GET_REBOOT_DIAGNOSTIC", "ACK_REBOOT_DIAGNOSTIC",
                           "CLEAR_REBOOT_DIAGNOSTIC")
        for name in global_commands:
            payload = {
                "CAMERA_LIGHT_SET": b"\x00",
                "GET_REBOOT_DIAGNOSTIC": b"\x00\x00",
                "ACK_REBOOT_DIAGNOSTIC": struct.pack("<HBH", 1, ACK_NEXT, 0),
                "CLEAR_REBOOT_DIAGNOSTIC": b"\x00\x01\x00",
            }.get(name, b"")
            with self.subTest(command=name):
                with self.assertRaises(ProtocolError):
                    validate_request(Frame(TYPE_REQUEST, 1, COMMANDS[name], 1, payload))
        for name in ("ENABLE", "DISABLE", "STOP", "GET_STATUS", "GET_MODE",
                     "MOVE_RELATIVE", "MOVE_ABSOLUTE", "SET_VELOCITY", "SET_MODE"):
            payload = {"MOVE_RELATIVE": pack_i64(0), "MOVE_ABSOLUTE": pack_i64(0),
                       "SET_VELOCITY": b"\x00" * 4, "SET_MODE": b"\x00"}.get(name, b"")
            with self.subTest(command=name):
                with self.assertRaises(ProtocolError):
                    validate_request(Frame(TYPE_REQUEST, 1, COMMANDS[name], 0, payload))

    def test_heartbeat_is_explicitly_one_way(self):
        self.assertFalse(expected_response(COMMANDS["HEARTBEAT"]))
        for name, command in COMMANDS.items():
            if name != "HEARTBEAT":
                self.assertTrue(expected_response(command), name)
        with self.assertRaises(ProtocolError):
            validate_request(Frame(TYPE_REQUEST, 1, COMMANDS["HEARTBEAT"], 0, b"\x00"))

    def test_dynamic_signed_int64_boundaries(self):
        values = [-(1 << 63), -1, 0, 1, (1 << 63) - 1]
        for value in values:
            with self.subTest(value=value):
                payload = pack_i64(value)
                self.assertEqual(unpack_i64(payload), value)
                frame = make_request(COMMANDS["MOVE_ABSOLUTE"], 1, payload)
                self.assertEqual(unpack_i64(decode_frame(encode_frame(frame)).payload), value)
        with self.assertRaises(ProtocolError):
            pack_i64(1 << 63)
        with self.assertRaises(ProtocolError):
            pack_i64(-(1 << 63) - 1)

    def test_crc_length_and_header_failures(self):
        raw = bytearray(encode_frame(make_request(COMMANDS["HEARTBEAT"])))
        raw[-1] ^= 0x01
        with self.assertRaises(ProtocolError):
            decode_frame(bytes(raw))
        with self.assertRaises(ProtocolError):
            decode_frame(bytes(raw[:-1]))
        raw = bytearray(encode_frame(make_request(COMMANDS["HEARTBEAT"])))
        raw[0] = 0x00
        with self.assertRaises(ProtocolError):
            decode_frame(bytes(raw))

    def test_status_and_diagnostic_are_not_request_frames(self):
        status = Frame(TYPE_STATUS, 1, COMMANDS["GET_STATUS"], 1, b"\x00" * 40)
        self.assertEqual(decode_frame(encode_frame(status)), status)
        data = b"event"
        diagnostic = make_diagnostic_frame(9, 0, 1, data)
        self.assertEqual(diagnostic.frame_type, TYPE_DIAGNOSTIC)
        validate_diagnostic(diagnostic)
        with self.assertRaises(ProtocolError):
            validate_request(diagnostic)


class StreamingTests(unittest.TestCase):
    def test_split_frame_and_multiple_frames_in_one_chunk(self):
        frames = [make_request(COMMANDS["HEARTBEAT"], sequence=1),
                  make_request(COMMANDS["GET_AUX_STATUS"], sequence=2)]
        stream = b"".join(encode_frame(f) for f in frames)
        parser = StreamingParser()
        result = []
        for byte in stream:
            result.extend(parser.feed(bytes([byte])))
        self.assertEqual(result, frames)
        self.assertEqual(parser.buffer, bytearray())

    def test_garbage_bad_crc_then_valid_frame_resynchronizes(self):
        valid = encode_frame(make_request(COMMANDS["HEARTBEAT"], sequence=4))
        bad = bytearray(valid)
        bad[-2] ^= 0x80
        parser = StreamingParser()
        result = parser.feed(b"garbage" + bytes(bad) + valid)
        self.assertEqual(result, [decode_frame(valid)])
        self.assertGreaterEqual(parser.invalid_frames, 1)
        self.assertGreaterEqual(parser.discarded_bytes, 1)

    def test_bad_length_does_not_block_following_frame(self):
        valid = encode_frame(make_request(COMMANDS["HEARTBEAT"], sequence=5))
        malformed = bytearray(valid)
        malformed[8:10] = struct.pack("<H", 0xFFFF)
        parser = StreamingParser()
        result = parser.feed(bytes(malformed) + valid)
        self.assertEqual(result, [decode_frame(valid)])


class DiagnosticTests(unittest.TestCase):
    def test_reassembly_ack_next_nack_complete_and_payload(self):
        data = bytes(range(DIAG_DATA_MAX * 2 + 3))
        sender = DiagnosticTransferSender(17, data)
        receiver = DiagnosticReassembler()
        first = sender.current_frame(0)
        ack = receiver.accept(first)
        self.assertEqual(ack, DiagnosticAck(17, ACK_NEXT, 1))
        second = sender.ack(ack, 10)
        self.assertIsNotNone(second)
        # An out-of-order fragment causes a NACK for the missing index.
        self.assertEqual(receiver.accept(make_diagnostic_frame(17, 2, sender.total, sender.fragments[2])),
                         DiagnosticAck(17, ACK_NACK, 1))
        ack = receiver.accept(second)
        self.assertEqual(ack, DiagnosticAck(17, ACK_NEXT, 2))
        third = sender.ack(ack, 20)
        self.assertIsNotNone(third)
        ack = receiver.accept(third)
        self.assertEqual(ack.kind, ACK_COMPLETE)
        self.assertEqual(ack.fragment_index, ALL_FRAGMENTS)
        sender.ack(ack, 30)
        self.assertEqual(sender.state, "COMPLETE")
        self.assertEqual(receiver.payload(), data)

    def test_nack_and_timeout_have_three_retries_per_fragment(self):
        sender = DiagnosticTransferSender(2, b"hello")
        sender.current_frame(0)
        self.assertIsNotNone(sender.tick(ACK_TIMEOUT_MS))
        self.assertIsNotNone(sender.tick(2 * ACK_TIMEOUT_MS))
        self.assertIsNotNone(sender.tick(3 * ACK_TIMEOUT_MS))
        with self.assertRaises(TimeoutError):
            sender.tick(4 * ACK_TIMEOUT_MS)
        self.assertEqual(sender.state, "ABORTED")
        sender = DiagnosticTransferSender(3, b"hello")
        sender.current_frame(0)
        for now in (1, 2, 3):
            self.assertIsNotNone(sender.ack(DiagnosticAck(3, ACK_NACK, 0), now))
        with self.assertRaises(TimeoutError):
            sender.ack(DiagnosticAck(3, ACK_NACK, 0), 4)

    def test_timeout_is_strictly_one_second(self):
        sender = DiagnosticTransferSender(4, b"hello")
        sender.current_frame(0)
        self.assertIsNone(sender.tick(ACK_TIMEOUT_MS - 1))
        self.assertIsNotNone(sender.tick(ACK_TIMEOUT_MS))

    def test_clear_actions_are_wire_valid_and_round_trip(self):
        for action in (CLEAR_TRANSFER, REQUEST_CLEAR, CONFIRM_CLEAR, CANCEL_CLEAR):
            with self.subTest(action=action):
                frame = make_clear_request(0 if action != CLEAR_TRANSFER else 12, action)
                self.assertEqual(decode_frame(encode_frame(frame)), frame)
                validate_request(frame)

    def test_abort_and_clear_lifecycle(self):
        receiver = DiagnosticReassembler()
        frame = make_diagnostic_frame(8, 0, 1, b"fault")
        self.assertEqual(receiver.accept(frame).kind, ACK_COMPLETE)
        receiver.request_clear()
        self.assertTrue(receiver.clear_pending)
        receiver.cancel_clear()
        self.assertFalse(receiver.clear_pending)
        receiver.request_clear()
        receiver.confirm_clear()
        self.assertFalse(receiver.complete)
        sender = DiagnosticTransferSender(5, b"x")
        sender.current_frame(0)
        self.assertIsNone(sender.ack(DiagnosticAck(5, ACK_ABORT, ALL_FRAGMENTS), 1))
        self.assertEqual(sender.state, "ABORTED")

    def test_invalid_fragment_flags_and_data_length_are_rejected(self):
        frame = make_diagnostic_frame(1, 0, 1, b"x")
        payload = bytearray(frame.payload)
        payload[1] |= 0x04
        with self.assertRaises(ProtocolError):
            validate_diagnostic(Frame(TYPE_DIAGNOSTIC, 1, 0, 0, bytes(payload)))
        payload = bytearray(frame.payload)
        payload[9] = 2
        with self.assertRaises(ProtocolError):
            validate_diagnostic(Frame(TYPE_DIAGNOSTIC, 1, 0, 0, bytes(payload)))


def make_request_for_test(command):
    payload = {
        COMMANDS["MOVE_RELATIVE"]: b"\x00" * 8,
        COMMANDS["MOVE_ABSOLUTE"]: b"\x00" * 8,
        COMMANDS["SET_VELOCITY"]: b"\x00" * 4,
        COMMANDS["SET_DC_OUTPUT"]: struct.pack("<BH", 1, 0),
        COMMANDS["SET_VEHICLE"]: struct.pack("<BH", 1, 0),
        COMMANDS["SET_MODE"]: b"\x00",
        COMMANDS["CAMERA_LIGHT_SET"]: b"\x00",
        COMMANDS["GET_REBOOT_DIAGNOSTIC"]: b"\x00\x00",
        COMMANDS["ACK_REBOOT_DIAGNOSTIC"]: struct.pack("<HBH", 1, ACK_NEXT, 0),
        COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"]: b"\x00\x01\x00",
    }.get(command, b"")
    axis = 4 if command == COMMANDS["SET_DC_OUTPUT"] else (1 if command in {
        COMMANDS["ENABLE"], COMMANDS["DISABLE"], COMMANDS["STOP"],
        COMMANDS["GET_STATUS"], COMMANDS["GET_MODE"], COMMANDS["MOVE_RELATIVE"],
        COMMANDS["MOVE_ABSOLUTE"], COMMANDS["SET_VELOCITY"], COMMANDS["SET_MODE"],
        COMMANDS["SET_DC_OUTPUT"],
    } else 0)
    return make_request(command, axis, payload)


if __name__ == "__main__":
    unittest.main()
