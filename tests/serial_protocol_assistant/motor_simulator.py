"""Deterministic three-axis motor simulator for local protocol tests.

This module has no serial-port dependency and does not import production code.
It models three isolated axes, delayed responses, asynchronous STOP_ALL
completions, feedback, and per-axis fault injection.

It is a behavioral test double rather than a physical motor model. A movement
command commits its position when its completion is delivered so ordering and
delay tests remain deterministic.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import heapq
from typing import Callable, Dict, Iterable, List, Optional, Tuple, Union


AXIS_COUNT = 3
BROADCAST_AXIS = 0
INT64_MIN = -(1 << 63)
INT64_MAX = (1 << 63) - 1
INT32_MIN = -(1 << 31)
INT32_MAX = (1 << 31) - 1
UINT32_MAX = (1 << 32) - 1


class Command(IntEnum):
    ENABLE = 0x10
    DISABLE = 0x11
    MOVE_RELATIVE = 0x20
    MOVE_ABSOLUTE = 0x21
    SET_VELOCITY = 0x22
    STOP = 0x30
    STOP_ALL = 0x31
    GET_STATUS = 0x40
    GET_MODE = 0x50
    SET_MODE = 0x51


class Result(IntEnum):
    OK = 0x0000
    INVALID_PARAMETER = 0x0001
    UNKNOWN_COMMAND = 0x0003
    INVALID_AXIS = 0x0004
    INVALID_LENGTH = 0x0005
    BUSY = 0x0006
    NOT_SUPPORTED = 0x0007
    RANGE = 0x0008
    TIMEOUT = 0x0009
    COMMUNICATION = 0x000A
    DEVICE_REJECTED = 0x000C
    MULTI_AXIS_NOT_ALL_OK = 0x000D
    FAULT = 0x000F


@dataclass
class AxisFaults:
    stop_result: Optional[Result] = None
    feedback_timeout: bool = False
    feedback_result: Optional[Result] = None
    command_results: Dict[int, Result] = field(default_factory=dict)

    def copy(self) -> "AxisFaults":
        return AxisFaults(
            stop_result=self.stop_result,
            feedback_timeout=self.feedback_timeout,
            feedback_result=self.feedback_result,
            command_results=dict(self.command_results),
        )


@dataclass
class MotorState:
    axis: int
    enabled: bool = False
    moving: bool = False
    mode: int = 0
    position: int = 0
    target_position: int = 0
    velocity: int = 0
    current: int = 0
    voltage: int = 0
    alarm: int = 0
    response_delay_ms: int = 0
    faults: AxisFaults = field(default_factory=AxisFaults)

    def copy(self) -> "MotorState":
        return MotorState(
            axis=self.axis,
            enabled=self.enabled,
            moving=self.moving,
            mode=self.mode,
            position=self.position,
            target_position=self.target_position,
            velocity=self.velocity,
            current=self.current,
            voltage=self.voltage,
            alarm=self.alarm,
            response_delay_ms=self.response_delay_ms,
            faults=self.faults.copy(),
        )


@dataclass(frozen=True)
class MotorStatus:
    axis: int
    enabled: bool
    moving: bool
    mode: int
    position: int
    target_position: int
    velocity: int
    current: int
    voltage: int
    alarm: int


@dataclass(frozen=True)
class MotorCompletion:
    axis: int
    motor_result: Result


@dataclass(frozen=True)
class MotorResponse:
    request_id: int
    command: int
    axis: int
    result: Result
    due_ms: int
    status: Optional[MotorStatus] = None
    mode: Optional[int] = None
    completion: Optional[MotorCompletion] = None
    batch_id: Optional[int] = None


@dataclass
class _PendingResponse:
    due_ms: int
    order: int
    request_id: int
    command: int
    axis: int
    result: Result
    apply: Optional[Callable[[], Tuple[Optional[MotorStatus], Optional[int]]]]
    completion: Optional[MotorCompletion] = None
    batch_id: Optional[int] = None


CommandValue = Union[int, Command]


class MotorSimulator:
    """Deterministic local simulator for protocol axes 1, 2, and 3.

    Requests are queued and become observable through advance or
    run_until_idle. STOP_ALL emits one completion per axis; all completions
    share the request id and carry the actual completed axis in completion.
    """

    axis_count = AXIS_COUNT
    broadcast_axis = BROADCAST_AXIS

    def __init__(self, *, response_delay_ms: int = 0) -> None:
        self._validate_delay(response_delay_ms)
        self._states = {
            axis: MotorState(axis=axis, response_delay_ms=response_delay_ms)
            for axis in range(1, AXIS_COUNT + 1)
        }
        self._pending: List[Tuple[int, int, _PendingResponse]] = []
        self._next_request_id = 1
        self._next_order = 1
        self._now_ms = 0

    # Public state and fault configuration.
    def state(self, axis: int) -> MotorState:
        return self._states[self._require_axis(axis)].copy()

    def states(self) -> Dict[int, MotorState]:
        return {axis: state.copy() for axis, state in self._states.items()}

    def set_response_delay(self, axis: int, delay_ms: int) -> None:
        self._validate_delay(delay_ms)
        self._states[self._require_axis(axis)].response_delay_ms = delay_ms

    def set_feedback(
        self,
        axis: int,
        *,
        current: Optional[int] = None,
        voltage: Optional[int] = None,
        alarm: Optional[int] = None,
    ) -> None:
        state = self._states[self._require_axis(axis)]
        if current is not None:
            state.current = self._require_int(current, "current")
        if voltage is not None:
            state.voltage = self._require_int(voltage, "voltage")
        if alarm is not None:
            state.alarm = self._require_int(alarm, "alarm")

    def set_position(self, axis: int, position: int) -> None:
        self._validate_int64(position, "position")
        state = self._states[self._require_axis(axis)]
        state.position = position
        state.target_position = position

    def inject_faults(
        self,
        axis: int,
        *,
        stop_result: Optional[Result] = None,
        feedback_timeout: bool = False,
        feedback_result: Optional[Result] = None,
        command_results: Optional[Dict[CommandValue, Result]] = None,
    ) -> None:
        """Replace one axis fault configuration.

        Feedback timeout takes precedence over feedback_result. command_results
        can override arbitrary command results for targeted failures. STOP and
        STOP_ALL use stop_result.
        """
        axis = self._require_axis(axis)
        converted: Dict[int, Result] = {}
        if command_results:
            for command, result in command_results.items():
                converted[int(command)] = self._as_result(result)
        self._states[axis].faults = AxisFaults(
            stop_result=None if stop_result is None else self._as_result(stop_result),
            feedback_timeout=bool(feedback_timeout),
            feedback_result=(
                None if feedback_result is None else self._as_result(feedback_result)
            ),
            command_results=converted,
        )

    def clear_faults(self, axis: int) -> None:
        self._states[self._require_axis(axis)].faults = AxisFaults()

    def fault_config(self, axis: int) -> AxisFaults:
        return self._states[self._require_axis(axis)].faults.copy()

    # Request submission and time progression.
    def submit(
        self,
        command: CommandValue,
        *,
        axis: int,
        value: Optional[int] = None,
        now_ms: Optional[int] = None,
    ) -> int:
        """Queue a command and return its request id.

        STOP_ALL requires axis 0 and emits three per-axis completions. Other
        commands require an axis in 1..3.
        """
        now = self._resolve_now(now_ms)
        command_int = int(command)
        try:
            command_enum = Command(command_int)
        except ValueError:
            return self._queue_error(
                command=command_int,
                axis=axis,
                result=Result.UNKNOWN_COMMAND,
                now_ms=now,
            )

        request_id = self._allocate_request_id()
        if command_enum == Command.STOP_ALL:
            if axis != BROADCAST_AXIS:
                self._queue_pending(
                    request_id=request_id,
                    command=command_int,
                    axis=axis,
                    result=Result.INVALID_AXIS,
                    now_ms=now,
                )
                return request_id
            for motor_axis in range(1, AXIS_COUNT + 1):
                self._queue_stop_completion(
                    request_id=request_id,
                    axis=motor_axis,
                    now_ms=now,
                )
            return request_id

        if not 1 <= axis <= AXIS_COUNT:
            self._queue_pending(
                request_id=request_id,
                command=command_int,
                axis=axis,
                result=Result.INVALID_AXIS,
                now_ms=now,
            )
            return request_id

        state = self._states[axis]
        result, apply = self._prepare_command(command_enum, state, value)
        if command_enum == Command.GET_STATUS and result == Result.OK:
            if state.faults.feedback_timeout:
                result, apply = Result.TIMEOUT, None
            elif state.faults.feedback_result is not None:
                result, apply = state.faults.feedback_result, None

        injected = state.faults.command_results.get(command_int)
        if injected is not None:
            result = injected
            if injected != Result.OK:
                apply = None

        # A successful move is visible as moving while its delayed completion
        # is pending. Failed/injected commands must not mutate motor state.
        if result == Result.OK and command_enum in (
            Command.MOVE_RELATIVE, Command.MOVE_ABSOLUTE
        ):
            state.moving = True

        self._queue_pending(
            request_id=request_id,
            command=command_int,
            axis=axis,
            result=result,
            apply=apply,
            now_ms=now,
        )
        return request_id

    def advance(self, now_ms: int) -> List[MotorResponse]:
        """Deliver every response whose due time is at or before now_ms."""
        if not isinstance(now_ms, int) or isinstance(now_ms, bool):
            raise TypeError("now_ms must be an integer")
        if now_ms < self._now_ms:
            raise ValueError("simulated time cannot move backwards")
        self._now_ms = now_ms
        delivered: List[MotorResponse] = []
        while self._pending and self._pending[0][0] <= now_ms:
            _, _, pending = heapq.heappop(self._pending)
            status: Optional[MotorStatus] = None
            mode: Optional[int] = None
            if pending.apply is not None and pending.result == Result.OK:
                status, mode = pending.apply()
            delivered.append(
                MotorResponse(
                    request_id=pending.request_id,
                    command=pending.command,
                    axis=pending.axis,
                    result=pending.result,
                    due_ms=pending.due_ms,
                    status=status,
                    mode=mode,
                    completion=pending.completion,
                    batch_id=pending.batch_id,
                )
            )
        return delivered

    def run_until_idle(self) -> List[MotorResponse]:
        delivered: List[MotorResponse] = []
        while self._pending:
            delivered.extend(self.advance(self._pending[0][0]))
        return delivered

    def pending_count(self) -> int:
        return len(self._pending)

    @property
    def now_ms(self) -> int:
        return self._now_ms

    # Convenience command methods.
    def enable(self, axis: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.ENABLE, axis=axis, now_ms=now_ms)

    def disable(self, axis: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.DISABLE, axis=axis, now_ms=now_ms)

    def move_relative(self, axis: int, position: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.MOVE_RELATIVE, axis=axis, value=position, now_ms=now_ms)

    def move_absolute(self, axis: int, position: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.MOVE_ABSOLUTE, axis=axis, value=position, now_ms=now_ms)

    def set_velocity(self, axis: int, velocity: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.SET_VELOCITY, axis=axis, value=velocity, now_ms=now_ms)

    def stop(self, axis: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.STOP, axis=axis, now_ms=now_ms)

    def stop_all(self, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.STOP_ALL, axis=BROADCAST_AXIS, now_ms=now_ms)

    def get_status(self, axis: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.GET_STATUS, axis=axis, now_ms=now_ms)

    def get_mode(self, axis: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.GET_MODE, axis=axis, now_ms=now_ms)

    def set_mode(self, axis: int, mode: int, *, now_ms: Optional[int] = None) -> int:
        return self.submit(Command.SET_MODE, axis=axis, value=mode, now_ms=now_ms)

    @staticmethod
    def aggregate_result(completions: Iterable[MotorResponse]) -> Result:
        return (
            Result.OK
            if all(response.result == Result.OK for response in completions)
            else Result.MULTI_AXIS_NOT_ALL_OK
        )

    # Internal command behavior.
    def _prepare_command(
        self,
        command: Command,
        state: MotorState,
        value: Optional[int],
    ) -> Tuple[Result, Optional[Callable[[], Tuple[Optional[MotorStatus], Optional[int]]]]]:
        if command in (Command.ENABLE, Command.DISABLE, Command.STOP, Command.GET_STATUS, Command.GET_MODE):
            if value is not None:
                return Result.INVALID_PARAMETER, None
        elif command in (Command.MOVE_RELATIVE, Command.MOVE_ABSOLUTE, Command.SET_VELOCITY, Command.SET_MODE):
            if value is None or not isinstance(value, int) or isinstance(value, bool):
                return Result.INVALID_PARAMETER, None
        else:
            return Result.UNKNOWN_COMMAND, None

        if command == Command.MOVE_RELATIVE:
            assert value is not None
            if not INT64_MIN <= value <= INT64_MAX:
                return Result.RANGE, None
            target = state.position + value
            if not INT64_MIN <= target <= INT64_MAX:
                return Result.RANGE, None

            def apply_relative() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.position = target
                state.target_position = target
                state.moving = False
                return None, None

            return Result.OK, apply_relative

        if command == Command.MOVE_ABSOLUTE:
            assert value is not None
            if not INT64_MIN <= value <= INT64_MAX:
                return Result.RANGE, None
            target = value

            def apply_absolute() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.position = target
                state.target_position = target
                state.moving = False
                return None, None

            return Result.OK, apply_absolute

        if command == Command.SET_VELOCITY:
            assert value is not None
            if not INT32_MIN <= value <= INT32_MAX:
                return Result.RANGE, None

            def apply_velocity() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.velocity = value
                state.moving = state.enabled and value != 0
                return None, None

            return Result.OK, apply_velocity

        if command == Command.SET_MODE:
            assert value is not None
            if not 0 <= value <= UINT32_MAX:
                return Result.RANGE, None

            def apply_set_mode() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.mode = value
                return None, None

            return Result.OK, apply_set_mode

        if command == Command.ENABLE:
            def apply_enable() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.enabled = True
                return None, None

            return Result.OK, apply_enable

        if command == Command.DISABLE:
            def apply_disable() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.enabled = False
                state.moving = False
                state.velocity = 0
                return None, None

            return Result.OK, apply_disable

        if command == Command.STOP:
            if state.faults.stop_result is not None:
                return state.faults.stop_result, None

            def apply_stop() -> Tuple[Optional[MotorStatus], Optional[int]]:
                state.moving = False
                state.velocity = 0
                return None, None

            return Result.OK, apply_stop

        if command == Command.GET_STATUS:
            def apply_status() -> Tuple[Optional[MotorStatus], Optional[int]]:
                return self._snapshot(state), None

            return Result.OK, apply_status

        if command == Command.GET_MODE:
            def apply_get_mode() -> Tuple[Optional[MotorStatus], Optional[int]]:
                return None, state.mode

            return Result.OK, apply_get_mode

        return Result.UNKNOWN_COMMAND, None

    def _queue_stop_completion(self, *, request_id: int, axis: int, now_ms: int) -> None:
        state = self._states[axis]
        result = (
            state.faults.stop_result
            if state.faults.stop_result is not None
            else state.faults.command_results.get(int(Command.STOP_ALL), Result.OK)
        )
        completion = MotorCompletion(axis=axis, motor_result=result)

        def apply_stop() -> Tuple[Optional[MotorStatus], Optional[int]]:
            state.moving = False
            state.velocity = 0
            return None, None

        self._queue_pending(
            request_id=request_id,
            command=int(Command.STOP_ALL),
            axis=axis,
            result=result,
            apply=apply_stop,
            now_ms=now_ms,
            completion=completion,
            batch_id=request_id,
        )

    def _queue_error(self, *, command: int, axis: int, result: Result, now_ms: int) -> int:
        request_id = self._allocate_request_id()
        self._queue_pending(
            request_id=request_id,
            command=command,
            axis=axis,
            result=result,
            now_ms=now_ms,
        )
        return request_id

    def _queue_pending(
        self,
        *,
        request_id: int,
        command: int,
        axis: int,
        result: Result,
        now_ms: int,
        apply: Optional[Callable[[], Tuple[Optional[MotorStatus], Optional[int]]]] = None,
        completion: Optional[MotorCompletion] = None,
        batch_id: Optional[int] = None,
    ) -> None:
        delay_axis = axis if 1 <= axis <= AXIS_COUNT else 1
        due_ms = now_ms + self._states[delay_axis].response_delay_ms
        pending = _PendingResponse(
            due_ms=due_ms,
            order=self._next_order,
            request_id=request_id,
            command=command,
            axis=axis,
            result=result,
            apply=apply,
            completion=completion,
            batch_id=batch_id,
        )
        self._next_order += 1
        heapq.heappush(self._pending, (due_ms, pending.order, pending))

    @staticmethod
    def _snapshot(state: MotorState) -> MotorStatus:
        return MotorStatus(
            axis=state.axis,
            enabled=state.enabled,
            moving=state.moving,
            mode=state.mode,
            position=state.position,
            target_position=state.target_position,
            velocity=state.velocity,
            current=state.current,
            voltage=state.voltage,
            alarm=state.alarm,
        )

    def _resolve_now(self, now_ms: Optional[int]) -> int:
        if now_ms is None:
            return self._now_ms
        if not isinstance(now_ms, int) or isinstance(now_ms, bool):
            raise TypeError("now_ms must be an integer")
        if now_ms < self._now_ms:
            raise ValueError("simulated time cannot move backwards")
        self._now_ms = now_ms
        return now_ms

    def _allocate_request_id(self) -> int:
        request_id = self._next_request_id
        self._next_request_id += 1
        return request_id

    @staticmethod
    def _require_axis(axis: int) -> int:
        if not isinstance(axis, int) or isinstance(axis, bool) or not 1 <= axis <= AXIS_COUNT:
            raise ValueError(f"axis must be one of 1..{AXIS_COUNT}")
        return axis

    @staticmethod
    def _validate_delay(delay_ms: int) -> None:
        if not isinstance(delay_ms, int) or isinstance(delay_ms, bool) or delay_ms < 0:
            raise ValueError("delay_ms must be a non-negative integer")

    @staticmethod
    def _require_int(value: int, name: str) -> int:
        if not isinstance(value, int) or isinstance(value, bool):
            raise TypeError(f"{name} must be an integer")
        return value

    @classmethod
    def _validate_int64(cls, value: int, name: str) -> None:
        cls._require_int(value, name)
        if not INT64_MIN <= value <= INT64_MAX:
            raise ValueError(f"{name} is outside signed int64 range")

    @staticmethod
    def _as_result(result: Result) -> Result:
        try:
            return Result(int(result))
        except (TypeError, ValueError) as exc:
            raise ValueError(f"unsupported simulated result: {result!r}") from exc
