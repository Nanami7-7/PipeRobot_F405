"""Fail-closed host-side authorization; never a substitute for physical E-stop."""
from __future__ import annotations

import hashlib
import json
import struct
import threading
from contextlib import contextmanager
import time
from pathlib import Path
from typing import Any

from .cli_contract import MOTION_COMMANDS, SAFETY_COMMANDS
from .pipe_robot_serial_harness_stage2 import Frame, TYPE_REQUEST, validate_request


class SafetyError(ValueError):
    pass


def _integer(value: Any, name: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise SafetyError(f"{name} 必须是 {low}..{high} 范围的整数，不能留空")
    return value


def validate_profile(profile: dict) -> dict:
    if not isinstance(profile, dict) or type(profile.get("schema_version")) is not int or profile.get("schema_version") != 1:
        raise SafetyError("安全配置 schema_version 必须为 1")
    for key in ("device_id", "operator"):
        if not isinstance(profile.get(key), str) or not profile[key].strip():
            raise SafetyError(f"安全配置 {key} 未填写")
    if profile.get("emergency_stop_confirmed") is not True:
        raise SafetyError("必须确认现场硬件急停可用")
    axes = profile.get("axes")
    if not isinstance(axes, dict) or set(axes) != {"1", "2", "3"}:
        raise SafetyError("必须明确配置三轴限制，不能推测默认值")
    for key, entry in axes.items():
        if not isinstance(entry, dict):
            raise SafetyError(f"轴 {key} 配置不是对象")
        if entry.get("position_unit") != "counts" or entry.get("velocity_unit") != ("rpm" if key == "3" else "pps"):
            raise SafetyError(f"轴 {key} 原生单位必须为 counts/{'rpm' if key == '3' else 'pps'}")
        for field in ("test_velocity", "max_run_ms", "stop_timeout_ms", "stable_observation_ms"):
            _integer(entry.get(field), f"轴 {key} {field}", 1, 0x7FFFFFFF)
        _integer(entry.get("max_relative_displacement"), f"轴 {key} max_relative_displacement", 1, (1 << 63) - 1)
        for field in ("absolute_min", "absolute_max"):
            _integer(entry.get(field), f"轴 {key} {field}", -(1 << 63), (1 << 63) - 1)
        if entry["absolute_min"] >= entry["absolute_max"]:
            raise SafetyError(f"轴 {key} 位置上下限必须递增")
        for field in ("zero_velocity_tolerance", "position_stability_tolerance"):
            _integer(entry.get(field), f"轴 {key} {field}", 0, (1 << 63) - 1)
        if entry["stable_observation_ms"] > entry["stop_timeout_ms"]:
            raise SafetyError(f"轴 {key} 稳定观察时间不能超过停车期限")
        feedback = entry.get("required_feedback")
        if not isinstance(feedback, list) or not {"position", "velocity", "running"} <= set(feedback) or not set(feedback) <= {"position", "velocity", "running", "enabled", "busy", "fault", "watchdog_latched", "target_reached", "encoder_position", "current_raw", "temperature_raw", "alarm_code"}:
            raise SafetyError(f"轴 {key} 必须要求有效 position/velocity/running 反馈")
    aux = profile.get("aux")
    if not isinstance(aux, dict):
        raise SafetyError("缺少辅助行走限制")
    for field in ("max_run_ms", "stop_timeout_ms"):
        _integer(aux.get(field), f"aux {field}", 1, 0x7FFFFFFF)
    if aux.get("stop_verification") != "manual_hil":
        raise SafetyError("辅助行走停车必须现场/HIL确认，GPIO状态不是机械停车证据")
    requirements = profile.get("required_evidence")
    if not isinstance(requirements, list) or not requirements or any(not isinstance(v, str) or not v.strip() for v in requirements):
        raise SafetyError("必须列出本次 required_evidence")
    # Detach from caller-owned mutable dictionaries, so bounds cannot change mid-run.
    return json.loads(json.dumps(profile, allow_nan=False))


def load_profile(path: str | Path) -> tuple[dict, str]:
    raw = Path(path).read_bytes()
    profile = validate_profile(json.loads(raw.decode("utf-8-sig")))
    return profile, hashlib.sha256(raw).hexdigest()


class SafetyGate:
    """A single-axis/aux lease. Validation is pure; record_sent advances projections."""
    def __init__(self, profile=None, mode="bench", clock=time.monotonic):
        if mode not in ("bench", "motion"):
            raise SafetyError("mode 必须为 bench 或 motion")
        self.profile = validate_profile(profile) if profile is not None else None
        if mode == "motion" and self.profile is None:
            raise SafetyError("运动模式必须提供已填写的安全配置")
        self.mode, self.clock = mode, clock
        self._lock = threading.RLock()
        self._axis = None
        self._aux = False
        self._deadline = None
        self._projected = None
        self._status: dict[int, tuple[dict, float]] = {}
        self._stop_required = False
        self.reason = "尚未现场授权"
        self.log_healthy = True

    def authorize_axis(self, axis, baseline_position):
        with self._lock:
            if self.mode != "motion" or not self.profile or not self.log_healthy:
                raise SafetyError("未启用可记录证据的运动模式")
            if axis == 4:
                raise SafetyError("Axis 4 hardware motion BLOCKED: no validated safety profile or actual-speed feedback")
            _integer(axis, "axis", 1, 3)
            _integer(baseline_position, "当前位置", -(1 << 63), (1 << 63) - 1)
            limits = self.profile["axes"][str(axis)]
            entry = self._status.get(axis)
            if entry is None or self.clock() - entry[1] > 0.5 or entry[0].get("result") != 0 or any(entry[0].get(k) is None for k in limits["required_feedback"]):
                raise SafetyError("授权前必须取得新鲜有效反馈")
            if entry[0].get("position") != baseline_position:
                raise SafetyError("授权基线与当前有效位置反馈不一致")
            if entry[0].get("running") is not False or entry[0].get("busy") is True or abs(entry[0]["velocity"]) > limits["zero_velocity_tolerance"]:
                raise SafetyError("授权前必须确认当前驱动器已停止")
            if self._stop_required:
                raise SafetyError("异常反馈的停止要求尚未处理")
            if not limits["absolute_min"] <= baseline_position <= limits["absolute_max"]:
                raise SafetyError("当前位置超出配置范围")
            if self._axis is not None or self._aux:
                raise SafetyError("已有轴/辅助行走授权；请先停止并撤销，禁止同时运动")
            self._axis, self._projected = axis, baseline_position
            self._deadline = self.clock() + limits["max_run_ms"] / 1000
            self.reason = "现场单轴授权"

    def authorize_aux(self):
        with self._lock:
            if self.mode != "motion" or not self.profile or not self.log_healthy:
                raise SafetyError("缺少辅助行走现场授权配置")
            if self._stop_required:
                raise SafetyError("异常反馈的停止要求尚未处理")
            if self._axis is not None or self._aux:
                raise SafetyError("禁止同时授权电机与辅助行走")
            self._aux = True
            self._deadline = self.clock() + self.profile["aux"]["max_run_ms"] / 1000
            self.reason = "现场辅助行走授权"

    def revoke(self, reason):
        with self._lock:
            self._axis, self._aux, self._deadline, self._projected = None, False, None, None
            self.reason = str(reason)

    def try_revoke(self, reason):
        """Revoke immediately when the gate is not held by a bounded write."""
        if not self._lock.acquire(blocking=False):
            return False
        try:
            self._axis, self._aux, self._deadline, self._projected = None, False, None, None
            self.reason = str(reason)
            return True
        finally:
            self._lock.release()

    def refresh_status(self, decoded_status: dict):
        with self._lock:
            axis = decoded_status.get("axis")
            if axis == 4:
                return  # read-only DC observation; never seed a motion authorization
            if axis not in (1, 2, 3):
                raise SafetyError("反馈轴号无效")
            self._status[axis] = (dict(decoded_status), self.clock())
            if axis == self._axis:
                limits = self.profile["axes"][str(axis)]
                invalid = decoded_status.get("result") != 0 or any(decoded_status.get(k) is None for k in limits["required_feedback"])
                danger = decoded_status.get("fault") is True or decoded_status.get("watchdog_latched") is True
                pos = decoded_status.get("position")
                outside = pos is not None and not limits["absolute_min"] <= pos <= limits["absolute_max"]
                speed = decoded_status.get("velocity")
                overspeed = speed is not None and abs(speed) > limits["test_velocity"]
                if invalid or danger or outside or overspeed:
                    self._stop_required = True
                    self.revoke("有效反馈缺失/故障/位置或速度越限，运动授权撤销")

    def check_deadline(self) -> bool:
        with self._lock:
            if self._stop_required:
                self._stop_required = False
                return True
            if self._deadline is None:
                return False
            expired = self.clock() >= self._deadline
            if self._axis is not None:
                status = self._status.get(self._axis)
                expired = expired or status is None or self.clock() - status[1] > 0.5
            if expired:
                self.revoke("运动时间上限或反馈新鲜度超时")
            return expired

    @contextmanager
    def state_guard(self):
        """Hold the gate lock while a caller snapshots or refreshes safety state."""
        with self._lock:
            yield

    @contextmanager
    def send_guard(self, command, axis=0, payload=b""):
        """Linearize final authorization, bounded transport write, and bookkeeping.

        The client must keep this context around its one bounded write.  The
        same re-entrant gate lock protects authorization/revocation/status
        updates, so a revoke either wins before submission or observes the
        already-submitted command; a second, separated check is insufficient.
        Emergency STOP must not use this guard.
        """
        with self._lock:
            self.check_request(command, axis, payload)
            try:
                yield
            except BaseException:
                raise
            else:
                self.record_sent(command, axis, payload)

    def check_request(self, command, axis=0, payload=b""):
        validate_request(Frame(TYPE_REQUEST, 0, command, axis, payload))
        if command not in MOTION_COMMANDS:
            return
        with self._lock:
            if self._stop_required:
                raise SafetyError("异常反馈的停止要求尚未处理，禁止发送运动")
            if not self.log_healthy or self.mode != "motion" or self._deadline is None or self.clock() >= self._deadline:
                raise SafetyError("运动禁止：没有有效现场授权或日志不可用")
            if command in (0x70, 0x71):
                if not self._aux:
                    raise SafetyError("辅助行走未授权")
                return
            if axis != self._axis:
                raise SafetyError("只能控制本次授权的单轴")
            limits = self.profile["axes"][str(axis)]
            status_entry = self._status.get(axis)
            if status_entry is None or self.clock() - status_entry[1] > 0.5:
                raise SafetyError("没有新鲜有效的驱动器反馈，禁止运动")
            status = status_entry[0]
            if status.get("result") != 0 or any(status.get(k) is None for k in limits["required_feedback"]) or status.get("fault") is True or status.get("watchdog_latched") is True:
                raise SafetyError("驱动器反馈不足或故障，禁止运动")
            if command == 0x22:
                speed = struct.unpack("<i", payload)[0]
                if not 0 <= speed <= limits["test_velocity"]:
                    raise SafetyError("速度超过配置测试速度")
            if command in (0x20, 0x21):
                if status.get("running") is not False or status.get("busy") is True or abs(status["velocity"]) > limits["zero_velocity_tolerance"]:
                    raise SafetyError("前一动作尚未停止；禁止追加位置动作")
                value = struct.unpack("<q", payload)[0]
                if command == 0x20 and abs(value) > limits["max_relative_displacement"]:
                    raise SafetyError("相对位移超过配置限制")
                target = self._projected + value if command == 0x20 else value
                actual_target = status["position"] + value if command == 0x20 else value
                if not limits["absolute_min"] <= actual_target <= limits["absolute_max"]:
                    raise SafetyError("当前实际位置计算的目标越限")
                if not limits["absolute_min"] <= target <= limits["absolute_max"]:
                    raise SafetyError("预计目标越过绝对位置限制")
                velocity = status.get("velocity")
                if velocity is None or abs(velocity) > limits["test_velocity"]:
                    raise SafetyError("当前速度反馈不满足安全上限")

    def record_sent(self, command, axis, payload):
        with self._lock:
            if command in (0x20, 0x21) and self._axis == axis:
                value = struct.unpack("<q", payload)[0]
                self._projected = self._projected + value if command == 0x20 else value
            # The authorization deadline is never extended by another command.
            if command in SAFETY_COMMANDS:
                self.revoke("安全停止已发送；后续运动必须重新现场授权")