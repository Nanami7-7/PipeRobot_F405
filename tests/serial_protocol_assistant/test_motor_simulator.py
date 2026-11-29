"""Unit tests for the local three-axis motor simulator."""

import unittest

from motor_simulator import (
    BROADCAST_AXIS,
    INT64_MAX,
    INT64_MIN,
    Command,
    MotorSimulator,
    Result,
)


class MotorSimulatorTests(unittest.TestCase):
    def test_three_axes_are_isolated(self) -> None:
        sim = MotorSimulator()
        sim.enable(1)
        sim.set_velocity(2, 250)
        sim.move_absolute(3, 123456)
        responses = sim.run_until_idle()

        self.assertEqual([response.result for response in responses], [Result.OK] * 3)
        self.assertTrue(sim.state(1).enabled)
        self.assertFalse(sim.state(1).moving)
        self.assertEqual(sim.state(1).position, 0)
        self.assertFalse(sim.state(2).enabled)
        self.assertEqual(sim.state(2).velocity, 250)
        self.assertFalse(sim.state(3).enabled)
        self.assertEqual(sim.state(3).position, 123456)
        self.assertEqual(sim.state(3).target_position, 123456)

    def test_enable_disable_move_velocity_stop_and_mode(self) -> None:
        sim = MotorSimulator()
        sim.enable(1)
        sim.set_velocity(1, 100)
        sim.move_relative(1, 50)
        sim.set_mode(1, 0x12345678)
        responses = sim.run_until_idle()
        self.assertEqual([response.result for response in responses], [Result.OK] * 4)

        state = sim.state(1)
        self.assertTrue(state.enabled)
        self.assertEqual(state.position, 50)
        self.assertEqual(state.target_position, 50)
        self.assertEqual(state.velocity, 100)
        self.assertEqual(state.mode, 0x12345678)

        self.assertEqual(sim.run_until_idle(), [])
        sim.get_mode(1)
        sim.get_status(1)
        query_responses = sim.run_until_idle()
        self.assertEqual(query_responses[0].mode, 0x12345678)
        self.assertEqual(query_responses[1].status.position, 50)

        sim.stop(1)
        sim.disable(1)
        sim.run_until_idle()
        state = sim.state(1)
        self.assertFalse(state.enabled)
        self.assertFalse(state.moving)
        self.assertEqual(state.velocity, 0)

    def test_status_contains_position_velocity_current_voltage_and_alarm(self) -> None:
        sim = MotorSimulator()
        sim.set_feedback(2, current=37, voltage=24100, alarm=5)
        sim.set_position(2, -700)
        sim.enable(2)
        sim.set_velocity(2, -12)
        sim.get_status(2)
        response = sim.run_until_idle()[-1]

        self.assertEqual(response.result, Result.OK)
        self.assertIsNotNone(response.status)
        status = response.status
        assert status is not None
        self.assertEqual(status.axis, 2)
        self.assertEqual(status.position, -700)
        self.assertEqual(status.velocity, -12)
        self.assertEqual(status.current, 37)
        self.assertEqual(status.voltage, 24100)
        self.assertEqual(status.alarm, 5)
        self.assertTrue(status.enabled)

    def test_response_delay_is_deterministic(self) -> None:
        sim = MotorSimulator(response_delay_ms=25)
        sim.enable(1, now_ms=10)
        self.assertEqual(sim.advance(34), [])
        responses = sim.advance(35)
        self.assertEqual(len(responses), 1)
        self.assertEqual(responses[0].due_ms, 35)
        self.assertTrue(sim.state(1).enabled)

    def test_stop_all_completions_can_arrive_out_of_order(self) -> None:
        sim = MotorSimulator()
        sim.set_response_delay(1, 30)
        sim.set_response_delay(2, 10)
        sim.set_response_delay(3, 20)
        for axis in (1, 2, 3):
            sim.enable(axis)
            sim.set_velocity(axis, 100)
        sim.run_until_idle()

        request_id = sim.stop_all(now_ms=100)
        self.assertEqual(sim.advance(109), [])
        responses = sim.advance(120)
        self.assertEqual([response.axis for response in responses], [2, 3])
        responses += sim.advance(130)

        self.assertEqual([response.axis for response in responses], [2, 3, 1])
        self.assertTrue(all(response.request_id == request_id for response in responses))
        self.assertTrue(all(response.batch_id == request_id for response in responses))
        self.assertEqual(
            [response.completion.axis for response in responses], [2, 3, 1]
        )
        self.assertEqual(
            [response.completion.motor_result for response in responses],
            [Result.OK, Result.OK, Result.OK],
        )
        self.assertEqual(MotorSimulator.aggregate_result(responses), Result.OK)
        self.assertTrue(all(not sim.state(axis).moving for axis in (1, 2, 3)))

    def test_stop_all_partial_failure_reports_only_failed_axis(self) -> None:
        sim = MotorSimulator()
        for axis in (1, 2, 3):
            sim.enable(axis)
            sim.set_velocity(axis, 100)
        sim.run_until_idle()
        sim.inject_faults(2, stop_result=Result.TIMEOUT)

        self.assertEqual(sim.run_until_idle(), [])
        sim.stop_all()
        responses = sim.run_until_idle()

        by_axis = {response.axis: response for response in responses}
        self.assertEqual(by_axis[1].result, Result.OK)
        self.assertEqual(by_axis[2].result, Result.TIMEOUT)
        self.assertEqual(by_axis[3].result, Result.OK)
        self.assertEqual(by_axis[2].completion.motor_result, Result.TIMEOUT)
        self.assertEqual(
            MotorSimulator.aggregate_result(responses), Result.MULTI_AXIS_NOT_ALL_OK
        )
        self.assertFalse(sim.state(1).moving)
        self.assertTrue(sim.state(2).moving)
        self.assertFalse(sim.state(3).moving)

    def test_axis_command_fault_does_not_mutate_or_leak_to_other_axis(self) -> None:
        sim = MotorSimulator()
        sim.inject_faults(1, command_results={Command.MOVE_ABSOLUTE: Result.DEVICE_REJECTED})
        sim.move_absolute(1, 100)
        sim.move_absolute(2, 200)
        responses = sim.run_until_idle()

        self.assertEqual(responses[0].axis, 1)
        self.assertEqual(responses[0].result, Result.DEVICE_REJECTED)
        self.assertEqual(responses[1].axis, 2)
        self.assertEqual(responses[1].result, Result.OK)
        self.assertEqual(sim.state(1).position, 0)
        self.assertFalse(sim.state(1).moving)
        self.assertEqual(sim.state(2).position, 200)

    def test_feedback_timeout_and_feedback_error_are_distinct(self) -> None:
        sim = MotorSimulator()
        sim.inject_faults(1, feedback_timeout=True)
        sim.inject_faults(2, feedback_result=Result.COMMUNICATION)
        sim.get_status(1)
        sim.get_status(2)
        responses = sim.run_until_idle()

        self.assertEqual(responses[0].axis, 1)
        self.assertEqual(responses[0].result, Result.TIMEOUT)
        self.assertIsNone(responses[0].status)
        self.assertEqual(responses[1].axis, 2)
        self.assertEqual(responses[1].result, Result.COMMUNICATION)
        self.assertIsNone(responses[1].status)

    def test_int64_boundaries_and_relative_overflow(self) -> None:
        sim = MotorSimulator()

        # INT64_MIN + INT64_MAX is -1 and is a valid relative move.
        sim.move_absolute(1, INT64_MIN)
        self.assertEqual(sim.run_until_idle()[0].result, Result.OK)
        sim.move_relative(1, INT64_MAX)
        self.assertEqual(sim.run_until_idle()[0].result, Result.OK)
        self.assertEqual(sim.state(1).position, -1)

        # From zero, INT64_MAX is valid; adding one must be rejected.
        sim.set_position(2, 0)
        sim.move_relative(2, INT64_MAX)
        self.assertEqual(sim.run_until_idle()[0].result, Result.OK)
        sim.move_relative(2, 1)
        self.assertEqual(sim.run_until_idle()[0].result, Result.RANGE)
        self.assertEqual(sim.state(2).position, INT64_MAX)

        # From zero, INT64_MIN is valid; subtracting one must be rejected.
        sim.set_position(3, 0)
        sim.move_relative(3, INT64_MIN)
        self.assertEqual(sim.run_until_idle()[0].result, Result.OK)
        sim.move_relative(3, -1)
        self.assertEqual(sim.run_until_idle()[0].result, Result.RANGE)
        self.assertEqual(sim.state(3).position, INT64_MIN)

    def test_invalid_axis_and_stop_all_broadcast_axis(self) -> None:
        sim = MotorSimulator()
        sim.submit(Command.ENABLE, axis=0)
        response = sim.run_until_idle()[0]
        self.assertEqual(response.result, Result.INVALID_AXIS)

        sim.submit(Command.STOP_ALL, axis=1)
        response = sim.run_until_idle()[0]
        self.assertEqual(response.result, Result.INVALID_AXIS)

        sim.stop_all()
        responses = sim.run_until_idle()
        self.assertEqual({response.axis for response in responses}, {1, 2, 3})
        self.assertEqual(BROADCAST_AXIS, 0)


if __name__ == "__main__":
    unittest.main()
