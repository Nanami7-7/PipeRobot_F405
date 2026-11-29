"""End-to-end stream tests for the Serial Protocol Assistant transport path."""
from __future__ import annotations

import socket
import struct
import unittest

try:
    from .pipe_robot_serial_harness_stage2 import (
        ACK_COMPLETE,
        ACK_NACK,
        ACK_NEXT,
        COMMANDS,
        DIAG_DATA_MAX,
        DIAG_RECORD_EVENT,
        Frame,
        TYPE_DIAGNOSTIC,
        TYPE_RESPONSE,
        TYPE_STATUS,
        StreamingParser,
        ack_frame,
        decode_frame,
        encode_frame,
        make_clear_request,
        make_request,
        validate_frame,
    )
    from .cli_contract import decode_device_info, decode_stop_all
    from .virtual_link import (
        RESULT_MULTI_AXIS_NOT_ALL_OK, RESULT_NOT_CONFIGURED,
        VirtualPipeRobot, VirtualTcpDevice,
    )
except ImportError:  # Allow unittest discovery with this directory as the start dir.
    from pipe_robot_serial_harness_stage2 import (
        ACK_COMPLETE,
        ACK_NACK,
        ACK_NEXT,
        COMMANDS,
        DIAG_DATA_MAX,
        DIAG_RECORD_EVENT,
        Frame,
        TYPE_DIAGNOSTIC,
        TYPE_RESPONSE,
        TYPE_STATUS,
        StreamingParser,
        ack_frame,
        decode_frame,
        encode_frame,
        make_clear_request,
        make_request,
        validate_frame,
    )
    from cli_contract import decode_device_info, decode_stop_all
    from virtual_link import (
        RESULT_MULTI_AXIS_NOT_ALL_OK, RESULT_NOT_CONFIGURED,
        VirtualPipeRobot, VirtualTcpDevice,
    )


class VirtualDeviceContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.device = VirtualPipeRobot()
        self.sequence = 1

    def request(self, command: int, axis: int = 0, payload: bytes = b""):
        frame = make_request(command, axis, payload, self.sequence)
        self.sequence += 1
        replies = self.device.process(frame)
        for reply in replies:
            validate_frame(reply)
        return replies

    def test_every_command_has_a_virtual_device_path(self):
        payloads = {
            COMMANDS["GET_DEVICE_INFO"]: (0, b""),
            COMMANDS["HEARTBEAT"]: (0, b""),
            COMMANDS["CLEAR_WATCHDOG"]: (0, b""),
            COMMANDS["ENABLE"]: (1, b""),
            COMMANDS["DISABLE"]: (1, b""),
            COMMANDS["MOVE_RELATIVE"]: (1, struct.pack("<q", 12)),
            COMMANDS["MOVE_ABSOLUTE"]: (1, struct.pack("<q", -5)),
            COMMANDS["SET_VELOCITY"]: (1, struct.pack("<i", 30)),
            COMMANDS["STOP"]: (1, b""),
            COMMANDS["STOP_ALL"]: (0, b""),
            COMMANDS["GET_STATUS"]: (1, b""),
            COMMANDS["GET_MODE"]: (1, b""),
            COMMANDS["SET_MODE"]: (1, b"\x01"),
            COMMANDS["AUX_FORWARD"]: (0, b""),
            COMMANDS["AUX_REVERSE"]: (0, b""),
            COMMANDS["AUX_STOP"]: (0, b""),
            COMMANDS["CAMERA_LIGHT_SET"]: (0, b"\x01"),
            COMMANDS["GET_AUX_STATUS"]: (0, b""),
            COMMANDS["GET_REBOOT_DIAGNOSTIC"]: (0, bytes((DIAG_RECORD_EVENT, 0))),
            COMMANDS["ACK_REBOOT_DIAGNOSTIC"]: (0, struct.pack("<HBH", 17, ACK_NEXT, 1)),
            COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"]: (0, struct.pack("<HB", 17, 2)),
        }
        for command, (axis, payload) in payloads.items():
            replies = self.request(command, axis, payload)
            if command == COMMANDS["HEARTBEAT"]:
                self.assertEqual(replies, [], hex(command))
            else:
                self.assertTrue(replies, hex(command))
                self.assertEqual(replies[0].frame_type, TYPE_RESPONSE, hex(command))

    def test_three_axes_are_exercised_and_status_isolated(self):
        for axis, target in ((1, 100), (2, -200), (3, 300)):
            self.request(COMMANDS["ENABLE"], axis)
            self.request(COMMANDS["MOVE_ABSOLUTE"], axis, struct.pack("<q", target))
            replies = self.request(COMMANDS["GET_STATUS"], axis)
            self.assertEqual(replies[0].payload[:2], b"\x00\x00")
            self.assertEqual(len(replies[0].payload), 40)
        self.assertEqual(self.device.motors.state(1).position, 100)
        self.assertEqual(self.device.motors.state(2).position, -200)
        self.assertEqual(self.device.motors.state(3).position, 300)

    def test_device_info_reports_formal_four_axis_inventory(self):
        broadcast = self.request(COMMANDS["GET_DEVICE_INFO"], 0)
        decoded = decode_device_info(broadcast[0])
        self.assertEqual([record["axis"] for record in decoded["records"]], [1, 2, 3, 4])
        self.assertEqual(decoded["records"][-1], {
            "axis": 4, "driver": 3, "position_unit": 0, "velocity_unit": 3,
        })

        single = self.request(COMMANDS["GET_DEVICE_INFO"], 4)
        self.assertEqual(decode_device_info(single[0])["records"], [{
            "axis": 4, "driver": 3, "position_unit": 0, "velocity_unit": 3,
        }])

    def test_axis4_control_is_explicitly_not_configured(self):
        for command, payload in (
            (COMMANDS["SET_VELOCITY"], struct.pack("<i", 1200)),
            (COMMANDS["ENABLE"], b""),
            (COMMANDS["STOP"], b""),
            (COMMANDS["DISABLE"], b""),
        ):
            replies = self.request(command, 4, payload)
            self.assertEqual(replies[0].axis, 4)
            self.assertEqual(replies[0].payload, struct.pack("<H", RESULT_NOT_CONFIGURED))

    def test_stop_all_is_four_axis_and_exposes_axis4_failure(self):
        frame = self.request(COMMANDS["STOP_ALL"], 0)[0]
        decoded = decode_stop_all(frame)
        self.assertEqual(decoded["result"], RESULT_MULTI_AXIS_NOT_ALL_OK)
        self.assertEqual(decoded["axis_results"], {1: 0, 2: 0, 3: 0, 4: RESULT_NOT_CONFIGURED})
        self.assertEqual(len(frame.payload), 10)

    def test_axis4_periodic_status_is_unconfigured_and_has_no_fake_rpm(self):
        frame = self.device.axis4_status_frame(sequence=0x55AA)
        validate_frame(frame)
        self.assertEqual((frame.frame_type, frame.sequence, frame.command, frame.axis),
                         (TYPE_STATUS, 0x55AA, COMMANDS["GET_STATUS"], 4))
        self.assertEqual(
            struct.unpack("<HHHHIIII", frame.payload),
            (RESULT_NOT_CONFIGURED, 0, 0, 0, 0, 0, 0, 0),
        )

    def test_diagnostic_fragments_ack_nack_and_clear(self):
        replies = self.request(COMMANDS["GET_REBOOT_DIAGNOSTIC"], 0,
                               bytes((DIAG_RECORD_EVENT, 0)))
        self.assertEqual(len(replies), 2)
        self.assertEqual(replies[1].frame_type, TYPE_DIAGNOSTIC)
        first = replies[1]
        stream_id = struct.unpack("<H", replies[0].payload[2:4])[0]
        total = struct.unpack("<H", replies[0].payload[4:6])[0]
        self.assertGreater(total, 1)

        nack_replies = self.request(COMMANDS["ACK_REBOOT_DIAGNOSTIC"], 0,
                                    struct.pack("<HBH", stream_id, ACK_NACK, 0))
        self.assertEqual(nack_replies[1].payload, first.payload)
        for index in range(1, total):
            ack_replies = self.request(COMMANDS["ACK_REBOOT_DIAGNOSTIC"], 0,
                                       struct.pack("<HBH", stream_id, ACK_NEXT, index))
            if index < total - 1:
                self.assertEqual(ack_replies[1].frame_type, TYPE_DIAGNOSTIC)
        complete = self.request(COMMANDS["ACK_REBOOT_DIAGNOSTIC"], 0,
                                struct.pack("<HBH", stream_id, ACK_COMPLETE, 0xFFFF))
        self.assertEqual(complete[0].frame_type, TYPE_RESPONSE)
        self.request(COMMANDS["CLEAR_REBOOT_DIAGNOSTIC"], 0,
                     struct.pack("<HB", stream_id, 2))
        self.assertTrue(self.device.diagnostic_cleared)


class VirtualTcpTransportTests(unittest.TestCase):
    def _receive_frames(self, sock: socket.socket, expected: int):
        parser = StreamingParser()
        frames = []
        sock.settimeout(2.0)
        while len(frames) < expected:
            chunk = sock.recv(4096)
            self.assertTrue(chunk)
            frames.extend(parser.feed(chunk))
        return frames

    def test_tcp_stream_split_and_heartbeat_is_one_way(self):
        with VirtualTcpDevice() as server:
            with socket.create_connection((server.host, server.endpoint.port), timeout=2.0) as sock:
                heartbeat = encode_frame(make_request(COMMANDS["HEARTBEAT"], sequence=1))
                status_request = encode_frame(
                    make_request(COMMANDS["GET_STATUS"], axis=3, sequence=2)
                )
                wire = heartbeat + status_request
                for start, end in ((0, 3), (3, 11), (11, len(wire))):
                    sock.sendall(wire[start:end])

                frames = self._receive_frames(sock, 1)
                self.assertEqual(len(frames), 1)
                self.assertEqual(frames[0].frame_type, TYPE_RESPONSE)
                self.assertEqual(frames[0].command, COMMANDS["GET_STATUS"])
                self.assertEqual(frames[0].sequence, 2)
                self.assertEqual(len(frames[0].payload), 40)
                validate_frame(frames[0])
            self.assertIsNone(server.error)

    def test_socket_url_equivalent_carries_motor_aux_and_diagnostic_frames(self):
        with VirtualTcpDevice() as server:
            self.assertTrue(server.endpoint.url.startswith("socket://"))
            with socket.create_connection((server.host, server.endpoint.port), timeout=2.0) as sock:
                sequence = 100
                requests = [
                    make_request(COMMANDS["ENABLE"], 1, sequence=sequence),
                    make_request(COMMANDS["MOVE_RELATIVE"], 1, struct.pack("<q", 25), sequence=sequence + 1),
                    make_request(COMMANDS["GET_STATUS"], 1, sequence=sequence + 2),
                    make_request(COMMANDS["AUX_REVERSE"], sequence=sequence + 3),
                    make_request(COMMANDS["CAMERA_LIGHT_SET"], payload=b"\x01", sequence=sequence + 4),
                    make_request(COMMANDS["GET_AUX_STATUS"], sequence=sequence + 5),
                ]
                for request in requests:
                    sock.sendall(encode_frame(request))
                frames = self._receive_frames(sock, len(requests))
                for frame in frames:
                    validate_frame(frame)
                self.assertEqual(sum(frame.frame_type == TYPE_RESPONSE for frame in frames), len(requests))
                status = [frame for frame in frames if frame.command == COMMANDS["GET_STATUS"]][0]
                self.assertEqual(len(status.payload), 40)
                aux = [frame for frame in frames if frame.command == COMMANDS["GET_AUX_STATUS"]][0]
                self.assertEqual(len(aux.payload), 19)

                get_diag = make_request(COMMANDS["GET_REBOOT_DIAGNOSTIC"],
                                        payload=bytes((DIAG_RECORD_EVENT, 0)),
                                        sequence=sequence + 6)
                sock.sendall(encode_frame(get_diag))
                replies = self._receive_frames(sock, 2)
                response = next(frame for frame in replies if frame.frame_type == TYPE_RESPONSE)
                fragment = next(frame for frame in replies if frame.frame_type == TYPE_DIAGNOSTIC)
                stream_id, total = struct.unpack("<HH", response.payload[2:6])
                self.assertGreaterEqual(total, 2)
                self.assertEqual(fragment.frame_type, TYPE_DIAGNOSTIC)
                sock.sendall(encode_frame(ack_frame(stream_id, ACK_NEXT, 1, sequence + 7)))
                next_replies = self._receive_frames(sock, 2)
                self.assertTrue(any(frame.frame_type == TYPE_RESPONSE for frame in next_replies))
                self.assertTrue(any(frame.frame_type == TYPE_DIAGNOSTIC for frame in next_replies))
            self.assertIsNone(server.error)


if __name__ == "__main__":
    unittest.main()
