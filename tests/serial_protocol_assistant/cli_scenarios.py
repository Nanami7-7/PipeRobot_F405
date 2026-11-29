"""Assertion-backed CLI scenarios with deliberately separated evidence stages.

Simulation is a deterministic portable model, never MCU/physical acceptance.
Hardware accepts an already-open caller-owned client; this module opens nothing.
Bench is query/stop only. Destructive history clearing is NEVER automatic.
"""
from __future__ import annotations

import json
import struct
import time
from pathlib import Path

from . import pipe_robot_serial_harness_stage2 as wire
from .cli_contract import (SUITES, CaseSpec, CaseResult, Verdict, MOTION_COMMANDS,
                           decode_status, decode_aux_status, decode_diagnostic_blob,
                           decode_stop_all, response_result)
from .cli_simulator import (ScenarioDevice, ScenarioStorage, ManualClock, MemoryTransport,
                            ModelScheduler, REQUEST_SHAPES, MODEL_BOUNDARY, OK,
                            NOT_SUPPORTED, NOT_CONFIGURED, WATCHDOG_NOT_READY,
                            WATCHDOG_LATCHED, INVALID_AXIS, INVALID_LENGTH,
                            INVALID_PARAMETER, RANGE, COMMUNICATION, MULTI_AXIS,
                            CLEAR_PENDING, STORAGE_ERROR)

# Literal vectors independently specified by the current wire/header/CRC contract. The
# diagnostic layout follows diagnostics.h and host_diagnostic_service.c:
# 3 x 32-byte axes + 24-byte diagnostic DC record, 0 motions, 1 reset event with DIAGNOSTICS_AXIS_NONE=0xFF.
# No runtime encoder/model is used to produce expected bytes.
STATUS_REQUEST = bytes.fromhex("a55a01013412400200009970")
HEARTBEAT_REQUEST = bytes.fromhex("a55a0101010002000000916e")
RELATIVE_REQUEST = bytes.fromhex("a55a0101070020030800fbfffffffffffffff7c1")
STATUS_RESPONSE = bytes.fromhex(
    "a55a018134124002280000003f003f00100000000000fbffffffffffffff"
    "fbfffffffffffffff9ffffff0000000019000000bf49")
# Schema 1 is retained only as an explicit migration fixture. It is never
# accepted by the current transfer/replay path without legacy_migration=True.
DIAGNOSTIC_SCHEMA1_LEGACY = bytes.fromhex(
    "01000000030100001f000000100000000000000000000000000000000000000000000000190000001f00000010000000"
    "0000000000000000000000000000000000000000190000001f0000001000000000000000000000000000000000000000"
    "00000000190000000000000000000000000000000001010000000000000002ff00000100000000000000474149440100"
    "9600921610f5"
)
DIAGNOSTIC_SCHEMA2 = bytes.fromhex(
    "01000000040100001f00000010000000000000000000000000000000000000000000000019000000"
    "1f000000100000000000000000000000000000000000000000000000190000001f00000010000000"
    "0000000000000000000000000000000000000000190000000d0000000000000000000000c05d0000"
    "00000000000000000000000000000000000000000001010000000000000002ff0000010000000000"
    "0000474149440200ae00892185b1"
)
BENCH_COMMANDS = frozenset((0x01, 0x30, 0x31, 0x40, 0x50, 0x72, 0x74, 0x80, 0x81))


# User-facing catalogue guidance; technical assertion/log messages remain English.
_ZH_GUIDANCE = {
    "protocol.fixed_vectors": ("独立 V1 帧与校验向量", "逐字节比对固定请求、响应、负数和 CRC16；不得用编码器自身生成预期值。"),
    "protocol.command_shapes": ("全部 21 条命令格式", "核验每条命令的轴号、载荷长度及非法格式拒绝；此处不证明实机执行。"),
    "protocol.command_execution": ("全部 21 条命令的软件分派", "在进程内实际调用全部命令并断言响应路由；心跳单向，无伪造应答。实机覆盖另计。"),
    "protocol.stream_recovery": ("噪声与分片后的帧恢复", "注入噪声、错误校验、拆分和连续帧，检查解析器只交付有效帧。"),
    "protocol.device_info": ("四轴设备与原生单位", "只查询设备信息；轴 1/2 使用 counts、pps，轴 3 使用 counts、rpm，轴 4 报告 target/voltage/fault 原生字段，禁止臆造换算。"),
    "protocol.response_routing": ("响应轴号与序号匹配", "验证请求与响应身份；不能将旧版响应轴号 0 的错误行为作为正确预期。"),
    "protocol.status_axes": ("四轴反馈有效性", "轴 4 只接受周期状态；检查有效位，NOT_CONFIGURED 或无效字段按未知处理，不能填零通过。"),
    "protocol.mode_queries": ("模式能力只读查询", "只执行 GET_MODE；轴 1/2 合法模式为 0、1、4、5，轴 3 明确返回不支持。"),
    "protocol.stop_ack": ("逐轴与全轴停止应答", "核验 STOP 与 STOP_ALL 应答及逐轴结果；应答成功不是驱动器稳定停止或机械停止证明。"),
    "protocol.safety_bench": ("台架模式拒绝运动", "逐项验证只读安全门拒绝运动、模式修改和灯光副作用。"),
    "protocol.safety_profile": ("无安全配置时拒绝动作", "缺少用户提供的有效 profile 必须阻止运动，不采用猜测的速度、行程或超时。"),
    "protocol.safety_lease": ("纯预检与发送后累计计账", "重复预检不能消耗位移预算；完整发送后只累计一次目标，授权只限单轴。"),
    "protocol.safety_feedback": ("新鲜反馈与固定授权期限", "每次动作前刷新有效反馈；核验 500ms 新鲜度和不能被命令续期的有限租约。"),
    "motor.modes": ("模式枚举与能力边界", "软件检查模式 0、1、4、5，拒绝 2、3 等非法枚举。实机不自动 SET_MODE，须另行人工验证。"),
    "motor.int64": ("有符号 64 位位置边界", "断言相对位移溢出拒绝；轴 3 可到绝对零，PMC 轴 1/2 拒绝绝对零。仅软件边界注入。"),
    "motor.partial_stop": ("全轴停止中的部分失败", "注入单轴停止失败，检查总结果不能伪报全轴成功。实机需独立故障注入。"),
    "motor.stop_feedback": ("停止应答与反馈分离", "模型断言速度归零和运行结束；实机只有有效稳定反馈及现场证据才可证明相应阶段。"),
    "aux.status": ("辅助输出配置与状态", "只查询配置、方向、灯光及互锁状态；未配置不得算通过。"),
    "aux.direction_deadtime": ("正反转 100ms 互锁", "模型检查两个换向方向在 99ms 均低、100ms 才启动；实机精确时序须示波器或固件测试。"),
    "aux.reverse_priority": ("同组请求的反转优先级", "断言同组优先级为停止高于反转、反转高于正转；CLI 无法证明内部组调度。"),
    "aux.stop_interrupt": ("停止打断待启动换向", "死区期间发出停止后不得重新启动；实机串口状态不替代机械停止验收。"),
    "aux.light": ("相机灯显式开关与关闭清理", "仅在明确确认后开灯、关灯并检查状态；清理 OFF 失败必须判为不确定，台架不自动操作灯。"),
    "aux.not_configured": ("辅助硬件缺失不可通过", "模型验证未配置拒绝路径；实机必需能力返回 NOT_CONFIGURED 必须阻塞，不能冒充通过。"),
    "diagnostic.proactive_no_get": ("首次心跳后无 GET 主动诊断", "确认有效心跳触发未确认事件流；完整会话审计不得包含 GET，校验并持久化合法 Schema2，复位全局事件轴号为 FF。"),
    "diagnostic.empty": ("已初始化的空诊断存储", "检查成功的空元数据：流号、片数和长度均为零，存储状态为 EMPTY(2)，无诊断片；禁止 CLEAR 制造空库。"),
    "diagnostic.snapshot": ("合法独立 V1 诊断快照", "验证固定合法样本的 schema、计数、长度、独立 CRC32 和全局复位轴 FF，不使用无效旧样本。"),
    "diagnostic.transfer": ("诊断停等累计确认传输", "核验 NEXT、COMPLETE、重复片、NACK 与不可变快照；实际客户端并发和落盘故障需另跑客户端自测。"),
    "diagnostic.abort": ("中止传输但保留历史", "检查 FFFF 哨兵与仅取消传输；实机不自动取消或清除诊断。"),
    "diagnostic.retry": ("诊断重传与耗尽", "模型检查 1000ms 重传、最多三次重传后中止；串口观察不等于内部调度验收。"),
    "diagnostic.corruption": ("诊断损坏必须拒绝", "注入校验、版本、截断等损坏，确认不会把无效诊断判为合法。"),
    "diagnostic.clear": ("诊断清除的请求与确认生命周期", "模型检查请求、取消、确认及历史保留；实机默认不发 CLEAR，清除须单独人工计划。"),
    "watchdog.before_heartbeat": ("首次心跳前看门狗未武装", "断言未武装时不超时，提前运动或 CLEAR 被拒绝；实机内部门控需独立证据。"),
    "watchdog.expiry_latch": ("500ms 超时与持续锁存", "模型检查 499ms 尚可用、500ms 停止并锁存，恢复心跳不能自动解锁。"),
    "watchdog.clear_recent": ("新鲜心跳才允许清锁存", "模型检查过期心跳拒绝 CLEAR，新鲜心跳允许清除并重置重试状态；实机不自动 CLEAR。"),
    "watchdog.failed_axis_retry": ("只对失败轴执行 100ms 重试", "检查初次停止后仅失败轴在 100ms 重试，每轴每轮合计最多两次；实机须固件测试或 HIL。"),
    "watchdog.tx_silence": ("仅静默发送并保留接收", "固定台架并明确确认后停止全部 TX，保留 RX 观察锁存；恢复 TX 后检查锁存仍在，不自动 CLEAR。"),
    "reboot.outputs_safe": ("复位后不恢复运动与灯光", "模型检查复位关闭使能、辅助输出及相机灯，保留历史；实机只允许安全条件下人工复位。"),
    "reboot.manual_reset": ("人工复位与独立证据", "模型检查 reset、IWDG 全局事件轴 FF；实机人工操作并关联前后状态，不自动切电或切 RTS/DTR。"),
    "storage.rings": ("两条运动与八条事件环", "断言保留最近两条运动、八条事件，恢复后仍满足顺序和容量；模型不等同真实 NOR。"),
    "storage.write_failure": ("写失败不发布候选状态", "模拟写失败后 RAM 和恢复状态均保持旧版本；实机故障注入必须单独确认。"),
    "storage.crc": ("损坏 CRC 的恢复拒绝", "破坏最新记录校验，检查恢复使用较早有效提交而非损坏记录。"),
    "storage.half_commit": ("半提交与中断恢复", "模拟未完成提交，检查候选不被恢复；不执行真实断电，不证明 NOR 时序。"),
    "storage.not_configured": ("诊断存储缺失不可通过", "模型检查 NOT_CONFIGURED；实机诊断必需能力缺失必须阻塞。"),
    "firmware.rx_budget": ("接收预算的固件证据边界", "软件检查有限批次排空策略；ISR、DMA 与真实 RX 预算须 firmware_ctest 或 HIL，不能给实机假通过。"),
    "firmware.response_reservation": ("响应预留的固件证据边界", "软件检查单预留策略；真实队列预留必须提供独立固件测试或 HIL 证据。"),
    "firmware.fifo": ("先进先出的固件证据边界", "软件检查请求含心跳的先进先出策略；RTOS 内部调度顺序须独立验证。"),
    "firmware.max_retry": ("最大重试次数的固件证据边界", "软件检查有限重试策略；实际失败轴调度和重试上限须固件测试或 HIL。"),
}
for _axis in (1, 2, 3):
    _ZH_GUIDANCE[f"motor.axis{_axis}"] = (
        f"轴 {_axis} 的受限运动与反馈",
        "仿真验证使能、速度、相对与绝对位置、禁用和停止；实机先设 profile 速度、停止，再单次一计数相对运动并检查稳定反馈。0x11 禁用、0x21 绝对运动及模式修改不自动执行，须另行人工验收。")

_ZH_PRECONDITIONS = {
    "protocol": "离线检查无需硬件；实机 bench 仅允许查询、停止和诊断，禁止默认 CLEAR、使能、禁用、模式修改或灯光副作用。",
    "motor": "实机 motion 必须提供完整 profile、急停及固定台架；每次动作前需新鲜有效且停止的实际反馈，匹配基线并分阶段明确确认。无配置或无反馈即阻塞。",
    "aux": "状态查询无需运动授权；方向和灯光必须提供 profile 并明确确认。未配置阻塞，机械停止及 100ms 时序另需现场证据。",
    "diagnostic": "客户端需健康且日志可持久化；只查询或接收诊断，不默认清除。未确认事件与空库条件不能由自动 CLEAR 或复位制造。",
    "watchdog": "离线使用可控时钟；实机静默故障前必须提供 profile、验证所有轴已安全停止并确认，RX 保留，不自动解锁。",
    "reboot": "模型复位不影响真实硬件；实机由操作者在安全台架上手动复位，禁止自动切电，须保存关联证据。",
    "storage": "离线使用独立候选日志模型；实机不可自动损坏存储或断电，故障注入须独立固件测试或经确认的 HIL。",
}

def _spec(case_id, suite, title, commands, purpose, *, risk="none", stage="sim",
          preconditions="in-process deterministic model", evidence="asserted model behavior only"):
    title, purpose = _ZH_GUIDANCE[case_id]
    preconditions = _ZH_PRECONDITIONS[suite]
    if case_id == "diagnostic.proactive_no_get":
        preconditions += " 本会话未发过 GET，保留完整起始审计；需存在可主动公告的未确认事件。"
    elif case_id == "diagnostic.empty":
        preconditions += " 设备已初始化且历史为空；非空则跳过，不通过清除来制造前提。"
    evidence = "仿真 PASS 仅指已执行的软件断言，不证明固件等价或物理验收；实机命令覆盖仅计实际发送并核验的命令。"
    if case_id.startswith("firmware.") or suite in ("storage", "watchdog", "reboot", "aux"):
        evidence += " 内部时序、存储和现场安全另需 firmware_ctest/HIL 独立证据。"
    if suite == "motor":
        evidence += " 0x11、0x21 及 SET_MODE 未执行的实机能力保持 MANUAL_REQUIRED；STOP OK 不代表机械已停止。"
        if case_id.startswith("motor.axis"):
            preconditions += " 固定 ±1 count 测试位移必须大于位置容差，不自动放大；STOP 应答与稳定反馈必须在同一停止时限内。"
    return CaseSpec(case_id, suite, title, risk, stage, tuple(commands), purpose,
                    preconditions, evidence)


_CASES = (
    _spec("protocol.fixed_vectors", "protocol", "Independent V1 wire vectors", (2, 0x20, 0x40), "Literal requests/responses, signed values and CRC16/MODBUS"),
    _spec("protocol.command_shapes", "protocol", "All 26 request contracts", tuple(REQUEST_SHAPES), "Every legal axis/size plus invalid axis/size rejection"),
    _spec("protocol.command_execution", "protocol", "All 26 commands executed", tuple(REQUEST_SHAPES), "Actual dispatch and routing, including one-way heartbeat", risk="model_side_effect"),
    _spec("protocol.stream_recovery", "protocol", "Noise, CRC, split and concatenated frames", (0x40,), "Parser recovers valid literal frames after bad CRC"),
    _spec("protocol.device_info", "protocol", "Four-axis native-unit information", (1,), "Axis 1/2 counts/pps, axis 3 counts/rpm, axis 4 PWM/voltage/fault units"),
    _spec("protocol.response_routing", "protocol", "Response axis and sequence identity", (2, 0x40), "No legacy axis-zero response oracle"),
    _spec("protocol.status_axes", "protocol", "Four-axis feedback validity", (0x40,), "Axis 4 is periodic-only; invalid data means unknown, not invented zero"),
    _spec("protocol.mode_queries", "protocol", "Mode capability queries", (0x50,), "Axis 3 explicitly NOT_SUPPORTED; 1/2 bounded mode"),
    _spec("protocol.stop_ack", "protocol", "Per-axis and aggregate stop acknowledgement", (0x30, 0x31), "STOP OK is protocol evidence, never physical acceptance"),
    _spec("protocol.safety_bench", "protocol", "Bench denies motion policy", tuple(sorted(MOTION_COMMANDS)), "Read-only gate rejects every motion command"),
    _spec("protocol.safety_profile", "protocol", "Missing profile fails closed", (0x10,), "No guessed defaults or motion without configured limits"),
    _spec("protocol.safety_lease", "protocol", "Pure preflight and cumulative accounting", (0x20, 0x22), "Projected movement recorded once after TX, exclusive axis lease"),
    _spec("protocol.safety_feedback", "protocol", "Fresh feedback and fixed finite lease", (0x20,), "500ms feedback freshness, no deadline renewal"),
    *(_spec(f"motor.axis{axis}", "motor", f"Axis {axis} portable motion", (0x10, 0x11, 0x20, 0x21, 0x22, 0x30, 0x40), "Independent axis movement, speed, signed position and stop feedback", risk="motion", preconditions="hardware: supplied profile, fresh feedback and operator confirmation") for axis in (1, 2, 3)),
    _spec("motor.modes", "motor", "Mode changes and unsupported capability", (0x50, 0x51), "Modes 0/1/4/5 and rejected unsupported enum; no bench SET_MODE", risk="motion"),
    _spec("motor.int64", "motor", "Signed 64-bit boundaries", (0x20, 0x21), "Overflow rejected, axis 3 zero supported, PMC zero rejected", risk="model_side_effect"),
    _spec("motor.partial_stop", "motor", "Aggregate partial-stop failure", (0x31,), "Failed axis cannot become aggregate OK"),
    _spec("motor.stop_feedback", "motor", "Stop requires valid feedback", (0x22, 0x30, 0x40), "Model velocity/running stop assertions separate from ACK", risk="motion"),
    _spec("aux.status", "aux", "Configured auxiliary status", (0x74,), "Mutually exclusive outputs and valid status fields"),
    _spec("aux.direction_deadtime", "aux", "100ms direction interlock", (0x70, 0x71, 0x74), "Both outputs low at 99ms; switch at 100ms in both directions", risk="motion"),
    _spec("aux.reverse_priority", "aux", "Reverse wins grouped direction requests", (0x70, 0x71, 0x72), "Portable grouped STOP > REVERSE > FORWARD policy", risk="model_side_effect"),
    _spec("aux.stop_interrupt", "aux", "Stop interrupts pending reversal", (0x70, 0x71, 0x72), "A pending deadtime may never restart after STOP", risk="motion"),
    _spec("aux.light", "aux", "Camera light explicit control", (0x73, 0x74), "ON/OFF and invalid argument; no default bench side effect", risk="light"),
    _spec("aux.not_configured", "aux", "Missing auxiliary hardware is not PASS", (0x70, 0x72, 0x74), "NOT_CONFIGURED behavior; hardware mandatory capability blocks"),
    _spec("diagnostic.proactive_no_get", "diagnostic", "Unsolicited diagnostic after first heartbeat", (2, 0x81), "Legal unconfirmed V1 transfer without any inbound GET"),
    _spec("diagnostic.empty", "diagnostic", "Initialized empty diagnostic store", (0x80,), "Exact empty metadata and no fragment; never CLEAR to manufacture preconditions"),
    _spec("diagnostic.snapshot", "diagnostic", "Legal independent diagnostic Schema2 fixture", (0x80,), "Literal axisFF reset, Schema2, count, length and independent CRC32"),
    _spec("diagnostic.transfer", "diagnostic", "Cumulative stop-and-wait transfer", (0x80, 0x81), "ACK NEXT/COMPLETE, duplicate, NACK and immutable snapshot"),
    _spec("diagnostic.abort", "diagnostic", "Transfer abort without history clearing", (0x80, 0x81, 0x82), "Sentinel validation and transfer-only cancellation"),
    _spec("diagnostic.retry", "diagnostic", "Diagnostic retries and exhaustion", (0x80, 0x81), "1000ms timer, maximum three retransmissions"),
    _spec("diagnostic.corruption", "diagnostic", "Malformed diagnostic is rejected", (0x80,), "CRC/schema/truncation cannot be accepted as valid data"),
    _spec("diagnostic.clear", "diagnostic", "Request/cancel/confirm history flags", (0x82,), "No history destruction in the model; never auto-clear hardware", risk="destructive"),
    _spec("watchdog.before_heartbeat", "watchdog", "Watchdog gated before first heartbeat", (2, 3, 0x10), "Unarmed clock never times out; early motion/CLEAR rejected"),
    _spec("watchdog.expiry_latch", "watchdog", "500ms expiry with persistent latch", (2, 0x10, 0x22), "499ms live, 500ms stopped; heartbeat does not clear latch"),
    _spec("watchdog.clear_recent", "watchdog", "CLEAR requires recent heartbeat", (2, 3), "Clear rejects stale heartbeat and resets retry episode", risk="model_side_effect"),
    _spec("watchdog.failed_axis_retry", "watchdog", "100ms retry only on failed axes", (2, 0x31), "At most two total attempts per axis per latch episode"),
    _spec("watchdog.tx_silence", "watchdog", "TX silence retains receive observation", (2, 0x40), "Model timeout; hardware fault requires secured rig confirmation", risk="fault"),
    _spec("reboot.outputs_safe", "reboot", "No output/light restoration on reboot", (2, 0x10, 0x70, 0x73, 0x74), "Reset clears enables, aux and light but retains diagnostic history", risk="model_side_effect"),
    _spec("reboot.manual_reset", "reboot", "Manual reset evidence boundary", (0x40, 0x74, 0x80), "Model reset/IWDG events; physical reset is manual only"),
    _spec("storage.rings", "storage", "Two motion and eight event slots", (0x80,), "Newest-first bounded retention survives model recovery"),
    _spec("storage.write_failure", "storage", "Write failure preserves published state", (0x80,), "Failed candidate must not publish RAM or recovered state"),
    _spec("storage.crc", "storage", "Recovery rejects corrupted CRC", (0x80,), "Use earlier valid committed record rather than corrupt newest"),
    _spec("storage.half_commit", "storage", "Recovery rejects half-committed record", (0x80,), "Power interruption policy without physical NOR equivalence"),
    _spec("storage.not_configured", "storage", "Missing diagnostic store is not PASS", (0x80,), "NOT_CONFIGURED gets BLOCKED on mandatory hardware"),
    *(_spec(f"firmware.{name}", suite, title, commands, purpose, stage="firmware_ctest", evidence="firmware_ctest/HIL required independently; simulation tests only portable policy") for name, suite, title, commands, purpose in (
        ("rx_budget", "protocol", "RX budget policy boundary", (0x40,), "Portable bounded drain is not ISR/DMA scheduler evidence"),
        ("response_reservation", "protocol", "Response reservation boundary", (0x40,), "Portable single reservation is not MCU queue evidence"),
        ("fifo", "protocol", "FIFO policy boundary", (2, 0x40), "Portable FIFO does not prove priority ordering on RTOS"),
        ("max_retry", "watchdog", "Firmware retry limit boundary", (2, 0x31), "Portable retry count requires separate native CTest/HIL evidence"))),
)


def get_cases(suite="full") -> list[CaseSpec]:
    if suite not in SUITES:
        raise ValueError(f"unknown suite {suite!r}; choose {SUITES}")
    return [case for case in _CASES if suite == "full" or case.suite == suite]


class _Checks:
    """Non-elidable assertions: Python -O cannot silently manufacture PASS."""
    def __init__(self):
        self.count = 0

    def check(self, condition, message):
        self.count += 1
        if not condition:
            raise AssertionError(message)

    def rejects(self, call, exception=ValueError):
        self.count += 1
        try:
            call()
        except exception:
            return
        raise AssertionError(f"expected {exception.__name__}")


def _request(device, command, axis=0, payload=b"", sequence=1):
    return device.handle(wire.Frame(wire.TYPE_REQUEST, sequence, command, axis, payload))


def _reply(device, command, axis=0, payload=b"", sequence=1):
    emitted = _request(device, command, axis, payload, sequence)
    return next(frame for frame in emitted if frame.frame_type == wire.TYPE_RESPONSE)


def _arm(device):
    _request(device, 2)


def _profile_fixture():
    """Synthetic software-only fixture. NEVER used as a hardware default."""
    return dict(schema_version=1, device_id="MODEL_ONLY", operator="unit-test",
                emergency_stop_confirmed=True, required_evidence=["sim"], axes={
                    str(a): dict(position_unit="counts", velocity_unit="rpm" if a == 3 else "pps",
                                 test_velocity=2, max_relative_displacement=2, absolute_min=-10,
                                 absolute_max=10, max_run_ms=800, stop_timeout_ms=100,
                                 stable_observation_ms=20, zero_velocity_tolerance=0,
                                 position_stability_tolerance=0,
                                 required_feedback=["position", "velocity", "running", "busy", "fault", "watchdog_latched"])
                    for a in (1, 2, 3)},
                aux=dict(max_run_ms=200, stop_timeout_ms=100, stop_verification="manual_hil"))


def _crc32_independent(data):
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def _simulate(case, checks):
    c, d = checks, ScenarioDevice(announce_on_heartbeat=False)
    cid = case.case_id
    def ok(cmd, axis=0, payload=b"", expected=OK):
        frame = _reply(d, cmd, axis, payload)
        c.check(response_result(frame) == expected, f"{cmd:#x} result != {expected}")
        c.check(frame.command == cmd and frame.axis == axis, "response routing")
        return frame

    if cid == "protocol.fixed_vectors":
        c.check(wire.crc16_modbus(b"123456789") == 0x4B37, "standard MODBUS check value")
        for raw, expected in ((STATUS_REQUEST, wire.Frame(1, 0x1234, 0x40, 2)),
                              (HEARTBEAT_REQUEST, wire.Frame(1, 1, 2, 0)),
                              (RELATIVE_REQUEST, wire.Frame(1, 7, 0x20, 3, struct.pack("<q", -5)))):
            c.check(wire.decode_frame(raw) == expected, "literal decode mismatch")
            c.check(wire.encode_frame(expected) == raw, "encoder must match independent literal")
        decoded = decode_status(wire.decode_frame(STATUS_RESPONSE))
        c.check(decoded["axis"] == 2 and decoded["position"] == -5 and decoded["velocity"] == -7,
                "signed status literal/axis identity")
    elif cid == "protocol.command_shapes":
        c.check(set(REQUEST_SHAPES) == set(wire.COMMANDS.values()) and len(REQUEST_SHAPES) == 26, "26 independent commands")
        for cmd, (axes, size) in REQUEST_SHAPES.items():
            c.check(wire.command_contract(cmd) == (axes, size), f"shape {cmd:#x}")
            for axis in axes:
                wire.validate_request(wire.Frame(1, 1, cmd, axis, bytes(size)))
                c.check(response_result(_reply(d, cmd, axis, bytes(size + 1))) == INVALID_LENGTH, "wrong size rejected")
            c.rejects(lambda cmd=cmd: wire.validate_request(wire.Frame(1, 1, cmd, 0xFF, b"")))
            c.check(response_result(_reply(d, cmd, 0xFF)) == INVALID_AXIS, "invalid axis rejected")
    elif cid == "protocol.command_execution":
        payloads = {0x20: struct.pack("<q", 1), 0x21: struct.pack("<q", 10),
                    0x22: struct.pack("<i", 2), 0x51: b"\x01", 0x73: b"\x01",
                    0x75: struct.pack("<BH", 1, 0), 0x76: struct.pack("<BH", 1, 0),
                    0x80: b"\x02\x00", 0x81: b"\x01\x00\x03\xff\xff", 0x82: b"\x00\x00\x03"}
        seen = set()
        for cmd in (2, 1, 3, 0x10, 0x11, 0x20, 0x21, 0x22, 0x30, 0x31, 0x40,
                    0x50, 0x51, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x80, 0x81, 0x82):
            axis = (4 if cmd == 0x75 else
                    1 if 1 in REQUEST_SHAPES[cmd][0] and 0 not in REQUEST_SHAPES[cmd][0] else 0)
            frames = _request(d, cmd, axis, payloads.get(cmd, b""))
            if cmd == 2:
                c.check(frames == [] and d.last_heartbeat_ms == 0, "one-way heartbeat applied")
            else:
                response = next(f for f in frames if f.frame_type == wire.TYPE_RESPONSE)
                c.check(response_result(response) == OK, f"executed {cmd:#x}")
                c.check(response.axis == axis and response.command == cmd, "all commands route correctly")
            seen.add(cmd)
        c.check(seen == set(REQUEST_SHAPES) == {f.command for f in d.history}, "actually executed all26")
        c.check(d.axes[1].position == 10 and d.light_on and d.stream_state == "ABORTED", "side effects, not shape-only")
        c.check(len(d.store.state["motions"]) == 2 and d.store.state["clear_requested"] == 0, "history and cancel action")
    elif cid == "protocol.stream_recovery":
        parser = wire.StreamingParser()
        bad = bytearray(STATUS_REQUEST); bad[-1] ^= 0x80
        c.check(parser.feed(b"noise" + bytes(bad) + STATUS_REQUEST[:5]) == [], "partial/noise not accepted")
        c.check(parser.feed(STATUS_REQUEST[5:] + HEARTBEAT_REQUEST) ==
                [wire.decode_frame(STATUS_REQUEST), wire.decode_frame(HEARTBEAT_REQUEST)], "recover concatenated frames")
    elif cid == "protocol.device_info":
        c.check(ok(1).payload == bytes.fromhex("00000401010101020101010302020204030003"), "independent axis/native units fixture")
        for axis in (1, 2, 3, 4):
            c.check(ok(1, axis).payload[2:4] == bytes((1, axis)), "per-axis info count/axis")
    elif cid in ("protocol.response_routing", "protocol.status_axes"):
        for axis in (1, 2, 3):
            d.axes[axis].position, d.axes[axis].velocity = -axis, -axis * 7
            f = _reply(d, 0x40, axis, sequence=0xAA + axis)
            c.check(f.axis == axis and f.sequence == 0xAA + axis, "axis and sequence echoed")
            status = decode_status(f)
            c.check(status["position"] == -axis and status["velocity"] == -7 * axis, "signed feedback")
            d.axes[axis].data_valid = d.axes[axis].state_valid = 0
            masked = decode_status(_reply(d, 0x40, axis))
            c.check(masked["position"] is None and masked["running"] is None, "invalid feedback unknown")
        c.check(_request(d, 2) == [], "heartbeat has no ordinary response")
        c.check(response_result(_reply(d, 0x40, 0)) == INVALID_AXIS, "axis0 status forbidden")
    elif cid == "protocol.mode_queries":
        for axis in (1, 2):
            c.check(ok(0x50, axis).payload == b"\x00\x00\x00", "bounded current mode")
        ok(0x50, 3, expected=NOT_SUPPORTED)
    elif cid in ("protocol.stop_ack", "motor.partial_stop"):
        if cid == "motor.partial_stop":
            d.stop_results[2] = (COMMUNICATION,)
        for axis in (1, 2, 3):
            ok(0x30, axis, expected=COMMUNICATION if axis == 2 and cid == "motor.partial_stop" else OK)
        f = ok(0x31, expected=MULTI_AXIS if cid == "motor.partial_stop" else OK)
        c.check(f.payload[2:] == struct.pack("<HHHHH", 0, COMMUNICATION if cid == "motor.partial_stop" else 0, 0, 0, 0), "per-axis aggregate stop evidence")
    elif cid.startswith("protocol.safety_"):
        _safety_simulation(cid, c, d)
    elif cid.startswith("motor.axis"):
        axis = int(cid[-1]); _arm(d)
        ok(0x22, axis, struct.pack("<i", 2)); ok(0x10, axis)
        ok(0x20, axis, struct.pack("<q", -5)); ok(0x21, axis, struct.pack("<q", 12))
        status = decode_status(ok(0x40, axis))
        c.check(status["position"] == 12 and status["velocity"] == 2 and status["enabled"] is True, "model action feedback")
        c.check(all(s.position == 0 and not s.enabled for a, s in d.axes.items() if a != axis), "axis isolation")
        ok(0x30, axis); ok(0x11, axis)
        status = decode_status(ok(0x40, axis))
        c.check(status["velocity"] == 0 and status["running"] is False and status["enabled"] is False, "model stop and disable state")
    elif cid == "motor.modes":
        _arm(d)
        for axis in (1, 2):
            for mode in (0, 1, 4, 5):
                ok(0x51, axis, bytes((mode,)))
                c.check(ok(0x50, axis).payload[-1] == mode, "mode round trip")
            ok(0x51, axis, b"\xff", RANGE)
        ok(0x51, 3, b"\x00", NOT_SUPPORTED)
    elif cid == "motor.int64":
        _arm(d)
        for target in (-(1 << 63), (1 << 63) - 1, 0):
            ok(0x21, 3, struct.pack("<q", target))
            c.check(d.axes[3].position == target, "int64 retained")
        ok(0x21, 3, struct.pack("<q", (1 << 63) - 1))
        ok(0x20, 3, struct.pack("<q", 1), RANGE)
        c.check(d.axes[3].position == (1 << 63) - 1, "overflow did not publish")
        ok(0x21, 1, bytes(8), RANGE)
    elif cid == "motor.stop_feedback":
        _arm(d); ok(0x10, 1); ok(0x22, 1, struct.pack("<i", 2))
        c.check(decode_status(ok(0x40, 1))["running"] is True, "before stop actually running in model")
        ok(0x30, 1)
        status = decode_status(ok(0x40, 1))
        c.check(status["velocity"] == 0 and status["running"] is False, "feedback required, not ACK alone")
    elif cid.startswith("aux."):
        _arm(d)
        if cid == "aux.not_configured":
            d.aux_configured = False
            for cmd in (0x70, 0x72, 0x74): ok(cmd, expected=NOT_CONFIGURED)
            c.check(decode_aux_status(_reply(d, 0x74))["configured"] is False, "missing capability explicit")
        elif cid == "aux.status":
            status = decode_aux_status(ok(0x74))
            c.check(status["configured"] and status["state"] == 0 and status["requested_motion"] == 0, "configured idle aux")
        elif cid == "aux.light":
            for value in (1, 0):
                ok(0x73, payload=bytes((value,)))
                c.check(decode_aux_status(ok(0x74))["camera_light_on"] == value, "light feedback")
            ok(0x73, payload=b"\x02", expected=INVALID_PARAMETER)
            c.check(not d.light_on, "invalid argument didn't switch light")
        elif cid == "aux.reverse_priority":
            d.set_aux_group(forward=True, reverse=True)
            c.check(d.aux_motion == 2, "group reverse priority")
            d.set_aux_group(forward=True, reverse=True, stop=True)
            c.check(d.aux_motion == 0, "group STOP priority")
        else:
            ok(0x70); ok(0x71)
            status = decode_aux_status(ok(0x74))
            c.check(status["changing_direction"] and not status["q0_0_level"] and not status["q0_1_level"], "both low during deadtime")
            if cid == "aux.stop_interrupt":
                ok(0x72); d.advance(100)
                c.check(d.aux_motion == 0 and d.aux_requested == 0 and d.aux_deadline is None, "STOP canceled pending start")
            else:
                d.advance(99); c.check(d.aux_motion == 0, "no reverse before 100ms")
                d.advance(1); c.check(d.aux_motion == 2, "reverse at100ms")
                ok(0x70); d.advance(99); c.check(d.aux_motion == 0, "reverse-to-forward deadtime")
                d.advance(1); c.check(d.aux_motion == 1, "forward at100ms")
    elif cid.startswith("diagnostic."):
        _diagnostic_simulation(cid, c, d)
    elif cid.startswith("watchdog.") or cid == "firmware.max_retry":
        _watchdog_simulation(cid, c, d)
    elif cid.startswith("reboot."):
        _arm(d); ok(0x10, 1); ok(0x70); ok(0x73, payload=b"\x01")
        before = d.store.state["sequence"]
        d.reboot(3 if cid.endswith("manual_reset") else 2); _arm(d)
        c.check(all(not state.enabled and state.velocity == 0 for state in d.axes.values()), "motor output not restored")
        c.check(not d.light_on and d.aux_motion == 0, "aux and light never auto-restored")
        blob = decode_diagnostic_blob(d.diagnostic_blob())
        c.check(blob["state_sequence"] > before and blob["events"][0]["axis"] == 0xFF,
                "global reset/IWDG event new sequence, axisFF")
        c.check(blob["events"][0]["type"] == (3 if cid.endswith("manual_reset") else 2), "reset event type")
    elif cid.startswith("storage."):
        _storage_simulation(cid, c, d)
    elif cid.startswith("firmware."):
        q = ModelScheduler(rx_budget=2, capacity=3)
        if cid.endswith("rx_budget"):
            c.check(all(q.enqueue(x) for x in (1, 2, 3)) and not q.enqueue(4), "model capacity")
            c.check(q.drain() == [1, 2] and q.drain() == [3], "model bounded drain")
        elif cid.endswith("response_reservation"):
            c.check(q.reserve_response() and not q.reserve_response(), "no double reservation")
            q.release_response(); c.check(q.reserve_response(), "reservation returns after release")
        else:
            frames = [wire.Frame(1, n, cmd, 0 if cmd == 2 else 1) for n, cmd in ((1, 0x40), (2, 2), (3, 0x40))]
            for f in frames: q.enqueue(f)
            c.check(q.drain() + q.drain() == frames, "model FIFO includes heartbeat order")
    else:
        raise AssertionError("case has no executable assertion handler")


def _safety_simulation(cid, c, d):
    from .cli_safety import SafetyGate, SafetyError
    if cid == "protocol.safety_bench":
        gate = SafetyGate(mode="bench", clock=d.clock)
        for cmd in MOTION_COMMANDS:
            axis = 4 if cmd == 0x75 else (0 if cmd in (0x70, 0x71, 0x76, 0x79) else 1)
            c.rejects(lambda cmd=cmd, axis=axis: gate.check_request(cmd, axis, bytes(REQUEST_SHAPES[cmd][1])), SafetyError)
        gate.check_request(0x30, 1); c.check(True, "bench stop permitted")
        return
    if cid == "protocol.safety_profile":
        c.rejects(lambda: SafetyGate(mode="motion", clock=d.clock), SafetyError)
        gate = SafetyGate(mode="bench", clock=d.clock)
        c.rejects(lambda: gate.authorize_axis(1, 0), SafetyError)
        c.rejects(lambda: gate.authorize_aux(), SafetyError)
        c.rejects(lambda: gate.check_request(0x10, 1), SafetyError)
        return
    gate = SafetyGate(_profile_fixture(), mode="motion", clock=d.clock)
    gate.refresh_status(decode_status(_reply(d, 0x40, 1)))
    gate.authorize_axis(1, 0)
    delta = struct.pack("<q", 2)
    if cid == "protocol.safety_lease":
        for _ in range(6): gate.check_request(0x20, 1, delta)
        # Same target remains legal after repeated preflights; account only TX.
        for _ in range(5):
            gate.check_request(0x20, 1, delta); gate.record_sent(0x20, 1, delta)
        c.rejects(lambda: gate.check_request(0x20, 1, delta), SafetyError)
        c.rejects(lambda: gate.authorize_axis(2, 0), SafetyError)
        c.rejects(lambda: gate.check_request(0x22, 1, struct.pack("<i", -9999)), SafetyError)
        c.check(True, "pure preflight does not consume displacement budget")
    else:
        d.clock.advance(500); gate.check_request(0x20, 1, delta)
        c.check(True, "exact500ms feedback still fresh")
        d.clock.advance(1); c.rejects(lambda: gate.check_request(0x20, 1, delta), SafetyError)
        gate.refresh_status(decode_status(_reply(d, 0x40, 1)))
        gate.check_request(0x20, 1, delta); c.check(True, "fresh valid refresh permits remaining lease")
        d.clock.advance(299); gate.refresh_status(decode_status(_reply(d, 0x40, 1)))
        c.rejects(lambda: gate.check_request(0x20, 1, delta), SafetyError)


def _diagnostic_simulation(cid, c, d):
    if cid == "diagnostic.proactive_no_get":
        d.announce_on_heartbeat = True
        invalid = _request(d, 2, payload=b"\x00")
        c.check(response_result(invalid[0]) == INVALID_LENGTH
                and d.last_heartbeat_ms is None and not d._announcement_sent,
                "invalid heartbeat never arms/announces")
        frames = _request(d, 2)
        c.check(d.now_ms == 0 and len(frames) == 1
                and frames[0].frame_type == wire.TYPE_DIAGNOSTIC,
                "first valid HB immediately starts unsolicited stream, no ordinary response")
        assembly = wire.DiagnosticReassembler()
        ack = assembly.accept(frames[0])
        while not assembly.complete:
            frames = _request(d, 0x81, payload=struct.pack("<HBH", ack.stream_id, ack.kind, ack.fragment_index))
            c.check(len(frames) == 2 and response_result(frames[0]) == OK,
                    "unsolicited NEXT acknowledged")
            ack = assembly.accept(frames[1])
        terminal = _reply(d, 0x81, payload=struct.pack("<HBH", ack.stream_id, ack.kind, ack.fragment_index))
        c.check(response_result(terminal) == OK and d.stream_state == "COMPLETE", "unsolicited COMPLETE terminal")
        c.check(assembly.payload() == DIAGNOSTIC_SCHEMA2, "noGET stream matches independent legal Schema2 fixture")
        c.check(decode_diagnostic_blob(assembly.payload())["events"][0]["axis"] == 0xFF,
                "global reset uses legal axisFF")
        c.check(not any(f.command == 0x80 for f in d.history), "no inbound GET anywhere in device history")
        c.check(_request(d, 2) == [], "heartbeat cannot duplicate the same announcement")
        confirmed = ScenarioDevice()
        c.check(confirmed.store.clear(1) == CLEAR_PENDING and confirmed.store.clear(2) == OK,
                "confirmed history prepared in model only")
        c.check(bool(confirmed.store.state["events"]) and _request(confirmed, 2) == [],
                "retained but confirmed history is ineligible for proactive stream")
        return
    if cid == "diagnostic.empty":
        d.store = ScenarioStorage()
        d.announce_on_heartbeat = True
        c.check(_request(d, 2) == [] and d.stream_state != "WAITING_ACK",
                "empty store never produces unsolicited fragments")
        frames = _request(d, 0x80, payload=b"\x02\x00")
        c.check(len(frames) == 1 and frames[0].frame_type == wire.TYPE_RESPONSE,
                "empty GET has ordinary metadata only")
        c.check(frames[0].payload == bytes.fromhex("000000000000000002"),
                "independent empty metadata result0/id0/count0/length0/storageEMPTY2")
        emitted = []
        for _ in range(4):
            emitted.extend(d.advance(250))
            c.check(_request(d, 2) == [], "empty history remains ineligible after live heartbeat")
        c.check(not d.stream_blob and d.stream_state != "WAITING_ACK"
                and not any(f.frame_type == wire.TYPE_DIAGNOSTIC for f in emitted)
                and not d.store.state["events"],
                "no active empty stream or diagnostic retry; ordinary status is allowed")
        return
    if cid == "diagnostic.snapshot":
        c.check(len(DIAGNOSTIC_SCHEMA2) == 174 and d.diagnostic_blob() == DIAGNOSTIC_SCHEMA2, "independent legal Schema2 snapshot fixture")
        decoded = decode_diagnostic_blob(DIAGNOSTIC_SCHEMA2)
        c.check(decoded["axis_count"] == 4 and decoded["event_count"] == 1 and decoded["motion_count"] == 0, "Schema2 counts")
        c.check(decoded["events"][0]["axis"] == 0xFF and decoded["events"][0]["type"] == 2, "legal global reset axisFF")
        c.check(_crc32_independent(DIAGNOSTIC_SCHEMA2[:-12]) == 0xb1852189 == decoded["crc32"], "independent CRC32 polynomial check")
        return
    if cid == "diagnostic.corruption":
        bad = bytearray(DIAGNOSTIC_SCHEMA2); bad[10] ^= 1
        c.rejects(lambda: decode_diagnostic_blob(bytes(bad)))
        c.rejects(lambda: decode_diagnostic_blob(DIAGNOSTIC_SCHEMA2[:-1]))
        bad = bytearray(DIAGNOSTIC_SCHEMA2); bad[-8] = 1
        c.rejects(lambda: decode_diagnostic_blob(bytes(bad)))
        c.rejects(lambda: decode_diagnostic_blob(bytes(range(120))))
        return
    if cid == "diagnostic.clear":
        events = list(d.store.state["events"])
        def clear(action): return response_result(_reply(d, 0x82, payload=struct.pack("<HB", 0, action)))
        c.check(clear(2) == INVALID_PARAMETER, "confirm requires request")
        c.check(clear(1) == CLEAR_PENDING and d.store.state["clear_requested"] == 1, "clear request pending")
        c.check(clear(3) == OK and d.store.state["clear_requested"] == 0 and d.store.state["clear_unconfirmed"] == 1, "cancel preserves unconfirmed")
        c.check(clear(1) == CLEAR_PENDING and clear(2) == OK, "request then confirm")
        c.check(d.store.state["events"] == events and d.store.state["clear_confirmed"] == 1 and not d.store.state["clear_unconfirmed"], "history retained after confirmation")
        return
    frames = _request(d, 0x80, payload=b"\x02\x00")
    c.check(len(frames) == 2 and response_result(frames[0]) == 0, "metadata and first fragment")
    sid, count, length, storage = struct.unpack("<HHHB", frames[0].payload[2:])
    c.check(sid == 1 and count == 4 and length == 174 and storage == 1, "metadata independently bounded")
    if cid == "diagnostic.retry":
        c.check(not any(f.frame_type == wire.TYPE_DIAGNOSTIC for f in d.advance(999)), "no retry at999")
        for elapsed in (1, 1000, 1000):
            resends = [f for f in d.advance(elapsed) if f.frame_type == wire.TYPE_DIAGNOSTIC]
            c.check(len(resends) == 1 and resends[0].payload == frames[1].payload, "timeout retransmits same fragment")
        c.check(d.stream_retries == 3, "three retransmissions only")
        c.check(not any(f.frame_type == wire.TYPE_DIAGNOSTIC for f in d.advance(1000)) and d.stream_state == "ABORTED", "exhaustion aborts without fourth resend")
    elif cid == "diagnostic.abort":
        wrong = _reply(d, 0x81, payload=struct.pack("<HBH", sid, 3, 0))
        c.check(response_result(wrong) == INVALID_PARAMETER, "ABORT requiresFFFF sentinel")
        abort = _reply(d, 0x81, payload=struct.pack("<HBH", sid, 3, 0xFFFF))
        c.check(response_result(abort) == OK and d.stream_state == "ABORTED", "stream aborted")
        events = list(d.store.state["events"])
        _request(d, 0x80, payload=b"\x02\x00")
        cancel = _reply(d, 0x82, payload=struct.pack("<HB", d.stream_id, 0))
        c.check(response_result(cancel) == OK and d.stream_state == "ABORTED" and d.store.state["events"] == events, "transfer-only clear retains history")
    else:
        frozen = d.stream_blob
        d.axes[1].position = 77
        assembly = wire.DiagnosticReassembler()
        fragment = frames[1]
        first_ack = assembly.accept(fragment)
        duplicate = assembly.accept(fragment)
        c.check(first_ack == duplicate, "duplicate produces cumulative ACK")
        # ACK index0 is stale and cannot advance the device stream.
        dup = _request(d, 0x81, payload=struct.pack("<HBH", sid, 0, 0))
        c.check(len(dup) == 1 and d.stream_index == 0, "duplicate ACK doesn't restart")
        nack = _request(d, 0x81, payload=struct.pack("<HBH", sid, 1, 0))
        c.check(nack[1].payload == fragment.payload, "NACK retransmits exact snapshot")
        ack = first_ack
        while not assembly.complete:
            emitted = _request(d, 0x81, payload=struct.pack("<HBH", ack.stream_id, ack.kind, ack.fragment_index))
            c.check(response_result(emitted[0]) == 0 and len(emitted) == 2, "NEXT gets next fragment")
            ack = assembly.accept(emitted[1])
        complete = _reply(d, 0x81, payload=struct.pack("<HBH", ack.stream_id, ack.kind, ack.fragment_index))
        c.check(response_result(complete) == OK and d.stream_state == "COMPLETE", "COMPLETE ACK accepted")
        c.check(assembly.payload() == frozen == DIAGNOSTIC_SCHEMA2 and d.diagnostic_blob() != frozen, "immutable independently valid diagnostic stream")
        c.check(decode_diagnostic_blob(assembly.payload())["events"][0]["axis"] == 0xFF, "assembled blob validated")


def _watchdog_simulation(cid, c, d):
    if cid == "watchdog.before_heartbeat":
        d.advance(5000)
        c.check(not d.watchdog_latched and d.stop_attempts == {1: 0, 2: 0, 3: 0, 4: 0}, "watchdog unarmed before first heartbeat")
        c.check(response_result(_reply(d, 0x10, 1)) == WATCHDOG_NOT_READY, "motion blocked before firstheartbeat")
        c.check(response_result(_reply(d, 3)) == WATCHDOG_NOT_READY, "CLEAR blocked without heartbeat")
        _arm(d); c.check(response_result(_reply(d, 0x10, 1)) == OK, "heartbeat arms operation")
        return
    _arm(d)
    if cid in ("watchdog.failed_axis_retry", "firmware.max_retry", "watchdog.clear_recent"):
        d.stop_results = {2: (COMMUNICATION, OK), 3: (COMMUNICATION, COMMUNICATION)}
    _reply(d, 0x10, 1); _reply(d, 0x22, 1, struct.pack("<i", 2))
    d.advance(499); c.check(not d.watchdog_latched, "not expired499")
    reports = d.advance(1)
    c.check(d.watchdog_latched and d.stop_attempts == {1: 1, 2: 1, 3: 1, 4: 1}, "expired500 initialattemptallaxes")
    c.check(d.axes[1].velocity == 0 and len([f for f in reports if f.frame_type == wire.TYPE_STATUS]) == 8, "stop and RX status evidence")
    if cid in ("watchdog.failed_axis_retry", "firmware.max_retry"):
        d.advance(99); c.check(d.stop_attempts == {1: 1, 2: 1, 3: 1, 4: 1}, "no retry before100ms")
        d.advance(1); c.check(d.stop_attempts == {1: 1, 2: 2, 3: 2, 4: 1} and not d.retry_due, "onlyfailedaxes retry at100ms total2")
        d.advance(5000); c.check(d.stop_attempts == {1: 1, 2: 2, 3: 2, 4: 1}, "no thirdattempt even retry fails")
        c.check([x["at_ms"] for x in d.stop_trace] == [500, 500, 500, 500, 600, 600], "independent retry timeline")
    elif cid == "watchdog.clear_recent":
        c.check(response_result(_reply(d, 3)) == WATCHDOG_NOT_READY, "stale heartbeat can't CLEAR")
        _arm(d)
        c.check(d.watchdog_latched, "heartbeat can't clear existing latch")
        c.check(response_result(_reply(d, 3)) == OK and not d.watchdog_latched and not d.retry_due and d.stop_attempts == {1: 0, 2: 0, 3: 0, 4: 0}, "recent heartbeat CLEAR resets retry episode")
        d.advance(500); c.check(d.stop_attempts == {1: 1, 2: 1, 3: 1, 4: 1}, "newlatch starts newepisode")
    else:
        _arm(d)
        c.check(d.watchdog_latched and response_result(_reply(d, 0x10, 1)) == WATCHDOG_LATCHED, "latch persists after heartbeat, motion blocked")
        c.check(all(decode_status(f)["watchdog_latched"] is True for f in d.status_reports()), "RX observes latched state")


def _storage_simulation(cid, c, d):
    store = d.store
    if cid == "storage.not_configured":
        d.storage_configured = False
        c.check(response_result(_reply(d, 0x80, payload=b"\x02\x00")) == NOT_CONFIGURED, "missing store explicit, not fake success")
    elif cid == "storage.rings":
        for n in range(5): c.check(store.record_motion(n, 1, 1, position=n), "persist motion")
        for n in range(12): c.check(store.record_event(n, 1, axis=2, code=n), "persist event")
        c.check([m["position"] for m in store.state["motions"]] == [4, 3], "motionring2 newestfirst")
        c.check([e["code"] for e in store.state["events"]] == list(range(11, 3, -1)), "eventring8 newestfirst")
        before = store.state.copy(); c.check(store.recover() == before, "history survives model recovery")
        blob = decode_diagnostic_blob(d.diagnostic_blob())
        c.check(blob["total_length"] == 386 and blob["motion_count"] == 2 and blob["event_count"] == 8, "full legal Schema2 maximum386")
    else:
        before = json.loads(json.dumps(store.state))
        if cid == "storage.crc":
            c.check(store.record_event(1, 1, axis=1, code=99), "new record committed")
            store.corrupt_latest_crc()
        else:
            store.next_failure = "half_commit" if cid == "storage.half_commit" else "write"
            c.check(not store.record_event(1, 1, axis=1, code=99), "injected write failed")
            c.check(store.state == before, "failed candidate not published")
        c.check(store.recover() == before, "recover previous committed CRC-valid state")
        c.check(store.invalid_records == (0 if cid == "storage.write_failure" else 1), "invalid record recovery accounting")


EXTERNAL_CLIENT_TESTS = (
    "test_entry_lock_prevents_concurrent_requests",
    "test_timeout_retains_slot_and_late_reply_cannot_match_newer",
    "test_internal_ack_pauses_public_query_in_shared_slot",
    "test_internal_ack_timeout_retains_slot_no_complete",
    "test_actual_safety_gate_relative_projection_recorded_once",
    "test_record_sent_exactly_once_after_successful_full_write",
    "test_short_write_retains_ambiguous_slot_without_record_sent",
    "test_silence_suppresses_tx_stops_and_heartbeat_but_not_rx",
    "test_valid_diagnostic_fsync_atomic_replace_before_complete",
    "test_diagnostic_published_only_after_matched_complete_terminal",
    "test_complete_terminal_audit_fsync_failure_never_publishes",
    "test_fsync_or_replace_failure_never_completes",
    "test_late_persistence_invalidated_by_stop_silence_disconnect_close",
    "test_persisted_callback_revocation_prevents_atomic_complete_enqueue",
    "test_unresolved_timeout_blocks_complete_even_after_durable_save",
    "test_rejected_complete_terminal_does_not_publish",
)


def run_simulation(suite="full", output_dir=None) -> list[CaseResult]:
    results = []
    for case in get_cases(suite):
        checks = _Checks()
        evidence = dict(commands=list(case.commands), assertions=0, boundary=MODEL_BOUNDARY,
                        physical_acceptance="NOT_TESTED", firmware_equivalence=False)
        if case.case_id in ("protocol.command_execution", "protocol.safety_lease", "diagnostic.transfer",
                            "diagnostic.proactive_no_get", "watchdog.tx_silence"):
            evidence["client_engine_evidence"] = dict(
                status="REQUIRES_SEPARATE_SELF_TEST_RUN", executed_by_this_runner=False,
                test_module="tests.serial_protocol_assistant.test_cli_client",
                tests=list(EXTERNAL_CLIENT_TESTS),
                boundary="Device model does not prove client lock/slot concurrency, save failures, durable completion or revocation races.")
        if case.case_id.startswith("firmware.") or case.suite in ("storage", "watchdog", "reboot", "aux"):
            evidence["required_external_stage"] = "firmware_ctest/HIL"
        try:
            _simulate(case, checks)
            checks.check(checks.count > 0, "PASS requires executed assertions")
            verdict, detail = Verdict.PASS, "Executed deterministic software assertions only; no hardware/firmware equivalence claimed."
        except Exception as exc:
            verdict, detail = Verdict.FAIL, f"{type(exc).__name__}: {exc}"
        evidence["assertions"] = checks.count
        results.append(CaseResult(case.case_id, case.title, case.suite, verdict, "sim", detail, evidence))
    if output_dir is not None:
        directory = Path(output_dir); directory.mkdir(parents=True, exist_ok=True)
        # Never replace an existing evidence artefact silently.
        with (directory / "simulation_cases.json").open("x", encoding="utf-8") as file:
            json.dump([r.to_dict() for r in results], file, ensure_ascii=False, sort_keys=True, indent=2)
            file.write("\n")
    return results


class _HardwareOutcome(Exception):
    def __init__(self, verdict, detail):
        self.verdict, self.detail = verdict, detail
        super().__init__(detail)


def run_hardware(client, suite="protocol", mode="bench", safety=None, confirm=None, *, axes=None) -> list[CaseResult]:
    """No transport opens; every selected spec produces exactly one evidence row.

    Client alone accounts record_sent after TX. These preflights are pure. STOP
    acknowledgement PASS is only protocol_hw, not driver/physical evidence.
    """
    if mode not in ("bench", "motion"):
        raise ValueError("mode must be bench or motion")
    cases = get_cases(suite)
    if axes is not None:
        if suite != "motor" or not isinstance(axes, (tuple, list)) or not axes:
            raise ValueError("axes requires motor suite and a nonempty explicit tuple/list")
        if any(type(axis) is not int or axis not in (1, 2, 3) for axis in axes) or len(set(axes)) != len(axes):
            raise ValueError("axes must contain distinct integer axes 1/2/3; no inferred selection")
        selected = {f"motor.axis{axis}" for axis in axes}
        cases = [case for case in cases if case.case_id in selected]
    results = []
    for case in cases:
        checks = _Checks()
        evidence = dict(commands=[], case_commands=list(case.commands), executed_commands=[],
                        asserted_commands=[], attempted_commands=[], assertions=0,
                        physical_acceptance="MANUAL_REQUIRED")
        stage = "protocol_hw"
        try:
            stage, detail = _hardware_case(client, case, mode, safety, confirm, checks, evidence)
            checks.check(checks.count > 0, "hardware PASS requires executed assertions")
            verdict = Verdict.PASS
        except _HardwareOutcome as exc:
            verdict, detail = exc.verdict, exc.detail
            stage = evidence.pop("stage", stage)
        except PermissionError as exc:
            verdict, detail = Verdict.BLOCKED, str(exc)
            _revoke_and_stop(client, safety, detail)
        except (TimeoutError, OSError, RuntimeError) as exc:
            verdict, detail = Verdict.INCONCLUSIVE, f"transport/log/unresolved request: {exc}"
            _revoke_and_stop(client, safety, detail)
        except ValueError as exc:
            verdict, detail = Verdict.BLOCKED, f"invalid feedback/profile: {exc}"
            _revoke_and_stop(client, safety, detail)
        except AssertionError as exc:
            verdict, detail = Verdict.FAIL, str(exc)
            _revoke_and_stop(client, safety, detail)
        except Exception as exc:
            # A malformed caller-owned client must not erase remaining mandatory rows.
            verdict, detail = Verdict.INCONCLUSIVE, f"Unexpected client evidence error {type(exc).__name__}: {exc}"
            _revoke_and_stop(client, safety, detail)
        evidence["assertions"] = checks.count
        evidence["commands"] = (list(case.commands) if stage == "sim"
                                else list(dict.fromkeys(evidence["asserted_commands"])))
        if case.case_id.startswith("motor.axis") or case.case_id == "motor.modes":
            evidence["required_manual_commands"] = [0x11, 0x21] if case.case_id.startswith("motor.axis") else [0x51]
            evidence["manual_command_verdict"] = "MANUAL_REQUIRED"
            evidence["manual_guidance"] = "本用例不自动发送 DISABLE(0x11)、绝对运动(0x21)或 SET_MODE(0x51)；另行确认方案并取得独立现场证据。"
        results.append(CaseResult(case.case_id, case.title, case.suite, verdict, stage, detail, evidence))
    return results


def _revoke_and_stop(client, safety, reason):
    if safety is not None:
        try:
            safety.revoke(reason)
        except Exception:
            pass  # failing external cleanup must not erase mandatory result rows
    try:
        client.emergency_stop(reason)
    except Exception:
        pass  # best effort is not proof that physical motion stopped



def _blocked(detail):
    raise _HardwareOutcome(Verdict.BLOCKED, detail)


def _manual(evidence, detail, stage="physical_hil"):
    evidence["stage"] = stage
    evidence["required_external_stage"] = "firmware_ctest/HIL" if stage == "firmware_ctest" else "physical_hil"
    raise _HardwareOutcome(Verdict.MANUAL_REQUIRED, detail)


def _send(client, cmd, axis, payload, mode, safety, c, evidence, *, allowed=(OK,), fresh=False, deadline=None):
    if not getattr(client, "healthy", False):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Client/logging is unhealthy; no ordinary request sent.")
    occupied = getattr(client, "ordinary_unresolved", None)
    if type(occupied) is not bool:
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Ordinary-slot state API is unavailable; no ordinary request sent.")
    # Occupied is not timed out: a timely diagnostic ACK uses the same slot.
    # request() is the frozen client arbiter. It queues behind an active ACK,
    # rejects an unresolved business/expired ACK reservation without TX, and
    # owns the finite wait. Never retry it or bypass/release its reservation.
    if occupied:
        evidence.setdefault("ordinary_slot_occupied_before_request", []).append(cmd)
    if mode == "bench" and cmd not in BENCH_COMMANDS:
        _blocked(f"Bench whitelist rejects {cmd:#x}; no CLEAR, ENABLE/DISABLE, SET_MODE or light change.")
    if cmd in MOTION_COMMANDS or cmd == 0x73:
        if mode != "motion" or safety is None or not getattr(safety, "profile", None):
            _blocked("Motion/light requires an explicitly supplied validated profile; no guessed defaults.")
        bound = getattr(client, "safety", safety)
        if bound is not safety:
            _blocked("The authorized SafetyGate is not the client's TX gate.")
    if fresh:
        status = decode_status(_send(client, 0x40, axis, b"", mode, safety, c, evidence))
        safety.refresh_status(status)
        evidence.setdefault("pre_action_status", []).append(status)
    if safety is not None:
        safety.check_request(cmd, axis, payload)  # pure; client owns record_sent after TX
    request_options = {}
    timing = None
    if deadline is not None:
        # Compute after pure preflights, so the request's queue/response wait
        # cannot extend the caller's absolute stop-verification deadline.
        started_at = time.monotonic()
        remaining = deadline - started_at
        if remaining <= 0:
            raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Stop-verification deadline expired before request; no new request sent.")
        request_options["timeout"] = remaining
        timing = dict(command=cmd, axis=axis, started_at=started_at,
                      deadline=deadline, timeout_s=remaining)
        evidence.setdefault("deadline_requests", []).append(timing)
    evidence["attempted_commands"].append(cmd)
    try:
        response = client.request(cmd, axis, payload, **request_options)
    except Exception as exc:
        evidence.setdefault("request_errors", []).append(dict(command=cmd, axis=axis,
            payload_hex=payload.hex(), error=f"{type(exc).__name__}: {exc}", tx_outcome="UNKNOWN"))
        raise
    evidence["executed_commands"].append(cmd)
    if timing is not None:
        timing["returned_at"] = time.monotonic()
        timing["expired"] = timing["returned_at"] >= deadline
        if timing["expired"]:
            raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Stop-verification response arrived at/after deadline; late feedback cannot prove a bounded stable stop.")
    c.check(isinstance(response, wire.Frame), "client returned no ordinary Frame")
    c.check(response.frame_type == wire.TYPE_RESPONSE and response.command == cmd and response.axis == axis,
            "ordinary response routing mismatch")
    result = response_result(response)
    if result == NOT_CONFIGURED and result not in allowed:
        _blocked(f"Mandatory hardware capability {cmd:#x} is NOT_CONFIGURED.")
    if result in (WATCHDOG_NOT_READY, WATCHDOG_LATCHED):
        _blocked("Watchdog is not ready/latched; no automatic CLEAR is permitted.")
    if result == NOT_SUPPORTED and result not in allowed:
        _blocked(f"Required hardware operation {cmd:#x} is NOT_SUPPORTED.")
    if result not in allowed:
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, f"Device rejected {cmd:#x}, result={result}; operation not proven.")
    c.check(result in allowed, "response result accepted only against explicit expectation")
    evidence["asserted_commands"].append(cmd)
    return response


def _feedback(client, axis, mode, safety, c, evidence, *, deadline=None):
    status = decode_status(_send(client, 0x40, axis, b"", mode, safety, c, evidence, deadline=deadline))
    if safety is not None:
        safety.refresh_status(status)
    return status


def _require_motion_setup(mode, safety, confirm):
    if mode != "motion":
        _blocked("Bench does not execute this motion/light scenario.")
    if safety is None or not getattr(safety, "profile", None):
        _blocked("Missing supplied safety profile; no automatic bounds, velocity or deadlines.")
    if not callable(confirm):
        _blocked("No operator confirmation callback; no motion/fault injection.")
    from .cli_safety import validate_profile
    validate_profile(safety.profile)


def _confirm(confirm, prompt):
    if confirm(prompt) is not True:
        _blocked("Operator did not explicitly confirm; no automatic motion/fault action.")


def _baseline(status, limits):
    required = set(limits["required_feedback"]) | {"position", "velocity", "running", "fault", "watchdog_latched"}
    if status.get("result") != 0 or any(status.get(k) is None for k in required):
        _blocked("Fresh valid feedback is missing; unknown is not safe/zero.")
    if (status["fault"] is not False or status["watchdog_latched"] is not False or
            status["running"] is not False or status.get("busy") is True or
            abs(status["velocity"]) > limits["zero_velocity_tolerance"]):
        _blocked("Fresh baseline is not stopped/fault-free/unlatched; no automatic CLEAR or mode change.")
    position = status["position"]
    if not isinstance(position, int) or not limits["absolute_min"] <= position <= limits["absolute_max"]:
        _blocked("Actual baseline is outside supplied position limits.")
    return position


def _observe_stopped(client, axis, mode, safety, c, evidence, limits, *, deadline=None):
    """All returned samples and their stability interval must precede deadline.

    A motor scenario supplies the deadline from before STOP TX. Direct callers
    get a finite verification-only window; neither is physical stop evidence.
    """
    if deadline is None:
        deadline = time.monotonic() + limits["stop_timeout_ms"] / 1000
    stable_window = limits["stable_observation_ms"] / 1000
    stable_since = None
    anchor = None
    samples = 0
    while time.monotonic() < deadline:
        status = _feedback(client, axis, mode, safety, c, evidence, deadline=deadline)
        # _send checked response time; decoding/refresh callbacks can consume
        # the remaining window too. Never admit their post-deadline sample.
        now = time.monotonic()
        if now >= deadline:
            break
        valid = (status.get("position") is not None and status.get("velocity") is not None
                 and status.get("running") is False and status.get("busy") is not True
                 and status.get("fault") is False and status.get("watchdog_latched") is False
                 and abs(status["velocity"]) <= limits["zero_velocity_tolerance"])
        if valid and (anchor is None or abs(status["position"] - anchor) <= limits["position_stability_tolerance"]):
            if stable_since is None:
                stable_since, anchor, samples = now, status["position"], 0
            samples += 1
            if samples >= 2 and now - stable_since >= stable_window:
                accepted_at = time.monotonic()
                if accepted_at >= deadline:
                    break
                c.check(valid and samples >= 2, "valid multi-sample stopped feedback")
                c.check(stable_since <= now <= accepted_at < deadline and now - stable_since >= stable_window,
                        "entire observed stability interval precedes the stop deadline")
                evidence.setdefault("stop_feedback", []).append(dict(status, samples=samples,
                    stable_since=stable_since, sampled_at=now, accepted_at=accepted_at, deadline=deadline))
                return status
        else:
            stable_since, anchor, samples = None, None, 0
        # Also permit a configured sub-10ms observation window without an
        # unconditional 10ms sleep consuming its entire remaining deadline.
        time.sleep(min(0.01, stable_window or 0.01, max(0, deadline - time.monotonic())))
    raise _HardwareOutcome(Verdict.INCONCLUSIVE, "STOP ACK received but bounded stable valid driver feedback was not proven; use physical E-stop if uncertain.")


def _select_distinguishable_delta(baseline, limits, evidence):
    """Choose the smallest profile-bounded displacement above the tolerance.

    This deliberately does not invent a larger test move.  A one-count move is
    not evidence when the supplied stability tolerance is also one count (or
    greater), so only the smallest legal magnitude strictly above that
    tolerance is considered.  Positive direction is deterministic when both
    directions fit; the operator confirmation names the selected direction and
    target.
    """
    tolerance = limits["position_stability_tolerance"]
    max_relative = limits["max_relative_displacement"]
    minimum_magnitude = tolerance + 1
    resolution = dict(
        test_displacement_counts=None,
        position_tolerance_counts=tolerance,
        max_relative_displacement=max_relative,
        minimum_distinguishable_counts=minimum_magnitude,
        automatically_enlarged=False,
    )
    evidence["motion_resolution"] = resolution
    if minimum_magnitude > max_relative:
        _blocked("No profile-bounded displacement is strictly above the supplied position tolerance.")
    for delta in (minimum_magnitude, -minimum_magnitude):
        target = baseline + delta
        if limits["absolute_min"] <= target <= limits["absolute_max"]:
            resolution.update(direction="positive" if delta > 0 else "negative",
                              test_displacement_counts=abs(delta), delta=delta,
                              target=target)
            return delta, target
    _blocked("Neither direction has a profile-bounded displacement above the supplied position tolerance.")


def _observe_target(client, axis, mode, safety, c, evidence, limits, target, *, deadline):
    """Bounded pre-STOP observation of a requested target.

    MOVE acknowledgement is transactional only.  This helper waits for fresh
    status feedback within the already-established lease and a deadline that
    reserves the configured stop timeout.  It never sends MOVE again and never
    extends the lease.  Returning false means the caller must still issue the
    single bounded STOP, but the case cannot claim target evidence.
    """
    samples = 0
    while time.monotonic() < deadline:
        status = _feedback(client, axis, mode, safety, c, evidence, deadline=deadline)
        now = time.monotonic()
        if now >= deadline:
            break
        valid = (
            status.get("result") == 0
            and isinstance(status.get("position"), int)
            and status.get("fault") is False
            and status.get("watchdog_latched") is False
        )
        if valid:
            samples += 1
            evidence.setdefault("motion_observation", []).append(
                dict(status, sampled_at=now, target=target, deadline=deadline)
            )
            if abs(status["position"] - target) <= limits["position_stability_tolerance"]:
                c.check(abs(status["position"] - target) <= limits["position_stability_tolerance"],
                        "fresh pre-STOP target feedback within supplied tolerance")
                return True
        else:
            samples = 0
        time.sleep(min(0.01, max(0, deadline - time.monotonic())))
    evidence["motion_observation_summary"] = dict(target=target, samples=samples,
                                                   target_observed=False,
                                                   deadline=deadline,
                                                   observed_at=time.monotonic())
    return False


def _hardware_motor(client, case, mode, safety, confirm, c, evidence):
    _require_motion_setup(mode, safety, confirm)
    axis = int(case.case_id[-1])
    limits = safety.profile["axes"][str(axis)]
    tolerance = limits["position_stability_tolerance"]
    status = _feedback(client, axis, mode, safety, c, evidence)
    _baseline(status, limits)
    _confirm(confirm, f"Confirm secured rig, working E-stop, axis {axis}, existing safe drive mode, profile speed {limits['test_velocity']} {limits['velocity_unit']}; speed first then stop. No automatic SET_MODE/CLEAR/DISABLE.")
    try:
        status = _feedback(client, axis, mode, safety, c, evidence)
        baseline = _baseline(status, limits)
        lease_clock = getattr(safety, "clock", time.monotonic)
        lease_started = lease_clock()
        safety.authorize_axis(axis, baseline)
        delta, target = _select_distinguishable_delta(baseline, limits, evidence)
        _send(client, 0x22, axis, struct.pack("<i", limits["test_velocity"]), mode, safety, c, evidence, fresh=True)
        stop_deadline = min(lease_started + limits["max_run_ms"] / 1000,
                            lease_clock() + limits["stop_timeout_ms"] / 1000)
        _send(client, 0x30, axis, b"", mode, safety, c, evidence, deadline=stop_deadline)
        safety.revoke("Profile-speed setup stopped; explicit new confirmation needed for position motion")
        stopped = _observe_stopped(client, axis, mode, safety, c, evidence, limits, deadline=stop_deadline)
        baseline = _baseline(stopped, limits)
        delta, target = _select_distinguishable_delta(baseline, limits, evidence)
        _confirm(confirm, f"Confirm new single-axis lease: axis {axis}, relative {delta} counts ({'positive' if delta > 0 else 'negative'} direction) from actual {baseline}, target {target}; existing correct position mode. Driver feedback is not physical acceptance.")
        status = _feedback(client, axis, mode, safety, c, evidence)
        if _baseline(status, limits) != baseline:
            _blocked("Actual baseline changed after confirmation; authorization refused.")
        lease_clock = getattr(safety, "clock", time.monotonic)
        lease_started = lease_clock()
        safety.authorize_axis(axis, baseline)
        _send(client, 0x10, axis, b"", mode, safety, c, evidence, fresh=True)
        _send(client, 0x20, axis, struct.pack("<q", delta), mode, safety, c, evidence, fresh=True)

        # Reserve the complete configured stop timeout inside the fixed
        # max_run lease.  If no time remains for observation, no target PASS is
        # possible; the single cleanup STOP will still be attempted.
        now = lease_clock()
        lease_deadline = lease_started + limits["max_run_ms"] / 1000
        stop_timeout_s = limits["stop_timeout_ms"] / 1000
        observation_deadline = min(lease_deadline, now + max(0.0, lease_deadline - now - stop_timeout_s))
        target_observed = _observe_target(client, axis, mode, safety, c, evidence, limits,
                                          target, deadline=observation_deadline)
        stop_deadline = min(lease_deadline, lease_clock() + stop_timeout_s)
        _send(client, 0x30, axis, b"", mode, safety, c, evidence, fresh=True, deadline=stop_deadline)
        safety.revoke("Position test stopped")
        stopped = _observe_stopped(client, axis, mode, safety, c, evidence, limits, deadline=stop_deadline)
        observed_delta = stopped["position"] - baseline
        evidence["motion_feedback"] = dict(baseline=baseline, requested_delta=delta,
            target=target, observed_position=stopped["position"], observed_delta=observed_delta,
            position_tolerance=tolerance, target_observed_before_stop=target_observed,
            lease_deadline=lease_deadline, observation_deadline=observation_deadline)
        if not target_observed:
            raise _HardwareOutcome(Verdict.INCONCLUSIVE, "MOVE was acknowledged but the requested target was not observed before the bounded STOP; no physical target PASS.")
        if abs(observed_delta) <= tolerance or observed_delta * delta <= 0:
            raise _HardwareOutcome(Verdict.INCONCLUSIVE, "No distinguishable driver displacement in the requested direction; MOVE OK alone is insufficient.")
        if abs(stopped["position"] - target) > tolerance:
            raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Stopped feedback does not establish requested target; a truncated MOVE is INCONCLUSIVE.")
        c.check(abs(observed_delta) > tolerance, "nonzero driver displacement exceeds supplied position tolerance")
        c.check(observed_delta * delta > 0, "observed driver displacement has the requested direction")
        c.check(abs(stopped["position"] - target) <= tolerance, "bounded requested target observed in driver feedback")
        evidence.update(axis=axis, baseline=baseline, delta=delta, target=target,
                        unexecuted_motion_commands=[0x11, 0x21],
                        physical_acceptance="MANUAL_REQUIRED")
        return "driver_feedback", "Profile speed set first; fresh target and stopped feedback observed within the fixed lease. Relative target/direction are driver-feedback evidence only; absolute motion, disable and physical acceptance are NOT proven."
    finally:
        _revoke_and_stop(client, safety, "Axis scenario final safe-stop request; physical stop must be verified")

def _hardware_proactive_diagnostic(client, c, evidence):
    # This case intentionally never calls request(GET) or resets/clears the device.
    if not getattr(client, "healthy", False):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "客户端或审计日志不健康，无法证明无 GET 的主动诊断。")
    audit = getattr(client, "events", None)
    if not isinstance(audit, list):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE,
            "客户端未提供完整会话 TX/RX 审计；仅收到诊断不能证明它未由 GET 触发。")
    def tx_events(events):
        return [e for e in events if isinstance(e, dict) and e.get("kind") in ("tx_raw", "tx_frame")]
    if any(e.get("command") == 0x80 for e in tx_events(list(audit))):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "本会话已发送 GET；主动 no-GET 前提不成立，不伪报通过。")
    diagnostic = client.wait_diagnostic(timeout=4.0)
    if not isinstance(diagnostic, dict):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE,
            "有限等待内未取得主动诊断；可能无未确认事件，未自动 GET/CLEAR/复位。")
    audit = list(client.events)
    if (not any(isinstance(e, dict) and e.get("kind") == "started" for e in audit)
            or any(e.get("command") == 0x80 for e in tx_events(audit))):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "会话起始审计缺失或等待期间发送过 GET，不能证明主动来源。")
    c.check(diagnostic.get("persisted") is True and isinstance(diagnostic.get("path"), str),
            "unsolicited stream durably persisted by client")
    decoded = decode_diagnostic_blob(Path(diagnostic["path"]).read_bytes())
    sid = diagnostic.get("stream_id")
    c.check(type(sid) is int and sid > 0 and decoded["schema_version"] == 2
            and decoded["axis_count"] == 4 and 1 <= decoded["event_count"] <= 8,
            "persisted noGET file independently revalidated, bounded legal Schema2")
    received = []
    for e in audit:
        if isinstance(e, dict) and e.get("kind") == "rx_frame" and e.get("frame_type") == wire.TYPE_DIAGNOSTIC:
            payload = bytes.fromhex(e.get("payload_hex", ""))
            if len(payload) >= 10 and struct.unpack_from("<H", payload, 2)[0] == sid:
                received.append(e)
    c.check(bool(received), "RX audit contains this unsolicited stream identity")
    transmitted = tx_events(audit)
    c.check(any(e.get("command") == 2 for e in transmitted), "session audit contains actual one-way heartbeat TX")
    c.check(not any(e.get("command") == 0x80 for e in transmitted), "complete retained session has no GET TX")
    complete_payload = struct.pack("<HBH", sid, 2, 0xFFFF).hex()
    c.check(any(e.get("command") == 0x81 and e.get("payload_hex") == complete_payload for e in transmitted),
            "actual matching COMPLETE ACK TX audited")
    c.check(any(isinstance(e, dict) and e.get("kind") == "diagnostic_complete"
                and e.get("diagnostic", {}).get("stream_id") == sid for e in audit),
            "matched COMPLETE terminal publication audited")
    evidence.update(diagnostic=diagnostic, revalidated=decoded, provenance="SESSION_START_HB_RX_COMPLETE_WITHOUT_GET",
                    execution_source="client TX/RX audit, not runner-inferred intent")
    evidence["executed_commands"].extend((2, 0x81))
    evidence["asserted_commands"].extend((2, 0x81))
    return "protocol_hw", "无 GET 会话审计、实际心跳和完整主动 Schema2 文件已核验；仅为协议与主机持久化证据，不能证明物理复位或 MCU 首次调度时间。"


def _hardware_empty_diagnostic(client, mode, safety, c, evidence):
    frame = _send(client, 0x80, 0, b"\x02\x00", mode, safety, c, evidence)
    c.check(len(frame.payload) == 9, "empty diagnostic metadata shape")
    if frame.payload != bytes.fromhex("000000000000000002"):
        sid, count, length, state = struct.unpack("<HHHB", frame.payload[2:])
        c.check(sid > 0 and state == 1 and 154 <= length <= 386 and count == (length + 53) // 54,
                "nonempty metadata is explicitly distinguished, not accepted as empty")
        # Drain the safely requested stream through the engine, not CLEAR.
        evidence["nonempty_stream_drained"] = isinstance(client.wait_diagnostic(timeout=4.0), dict)
        raise _HardwareOutcome(Verdict.SKIP, "诊断库非空，空库前提不成立；未执行 CLEAR，不计空库通过。")
    c.check(struct.unpack("<HHHB", frame.payload[2:]) == (0, 0, 0, 2), "exact initialized EMPTY state2")
    evidence["metadata_hex"] = frame.payload.hex()
    return "protocol_hw", "已观察成功的空诊断元数据；没有创建、清除或复位历史。仅证明响应语义，不证明无限期无主动片或真实 NOR 内部状态。"


def _hardware_diagnostic(client, mode, safety, c, evidence):
    frame = _send(client, 0x80, 0, b"\x02\x00", mode, safety, c, evidence)
    c.check(len(frame.payload) == 9, "diagnostic metadata size9")
    sid, count, length, state = struct.unpack("<HHHB", frame.payload[2:])
    if (sid, count, length, state) == (0, 0, 0, 2):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Store is initialized but empty; no reboot event to validate, not fabricated diagnostic PASS.")
    c.check(sid > 0 and 154 <= length <= 386 and count == (length + 53) // 54 and state == 1, "bounded Schema2 metadata")
    diagnostic = client.wait_diagnostic(timeout=4.0)
    if not isinstance(diagnostic, dict):
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "No validated diagnostic within finite timeout.")
    c.check(diagnostic.get("schema_version") == 2 and diagnostic.get("total_length") == length
            and diagnostic.get("axis_count") == 4 and diagnostic.get("persisted") is True,
            "client validated and persisted complete V1 diagnostic")
    c.check(diagnostic.get("stream_id") == sid and len(diagnostic.get("axes", [])) == 4,
            "diagnostic stream identity and axes")
    c.check(0 <= diagnostic.get("motion_count", -1) <= 2 and 1 <= diagnostic.get("event_count", -1) <= 8,
            "bounded actual diagnostic history")
    evidence["diagnostic"] = diagnostic
    evidence["ack_handling"] = "client engine owns cumulative ACKs; no automatic CLEAR"
    return "protocol_hw", "Validated persisted diagnostic stream only; internal flash persistence/reset causality requires independent firmware_ctest/HIL."


def _hardware_aux(client, case, mode, safety, confirm, c, evidence):
    _require_motion_setup(mode, safety, confirm)
    _confirm(confirm, "Confirm secured auxiliary rig, functioning E-stop and profile deadlines. Serial GPIO states do not establish mechanical stop/deadtime.")
    if case.case_id == "aux.light":
        try:
            for value in (1, 0):
                _send(client, 0x73, 0, bytes((value,)), mode, safety, c, evidence)
                status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
                c.check(status["camera_light_on"] == value, "light state reported correctly")
            return "protocol_hw", "Operator-confirmed light ON/OFF reported; physical illumination not verified."
        finally:
            # This is the already-confirmed cleanup, not an unsolicited bench side effect.
            try:
                _send(client, 0x73, 0, b"\x00", mode, safety, c, evidence)
                status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
                c.check(status["camera_light_on"] == 0, "cleanup OFF reported by auxiliary status")
                evidence["light_cleanup"] = "OFF_ACK_AND_STATUS_OBSERVED"
            except Exception as exc:
                evidence["light_cleanup"] = "FAILED_OR_UNPROVEN"
                evidence["light_cleanup_error"] = f"{type(exc).__name__}: {exc}"
                _revoke_and_stop(client, safety, "Camera light cleanup OFF failed or unproven")
                raise _HardwareOutcome(Verdict.INCONCLUSIVE,
                    "相机灯 OFF 清理失败或状态未证实；请现场确认关闭。ON/OFF earlier responses cannot prove safe final light state. " + str(exc)) from exc
    start = time.monotonic()
    try:
        status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
        if not status["configured"]:
            _blocked("Auxiliary status says unconfigured.")
        safety.authorize_aux()
        for cmd in (0x70, 0x71):
            if time.monotonic() - start >= safety.profile["aux"]["max_run_ms"] / 1000:
                _blocked("Supplied auxiliary lease deadline reached.")
            _send(client, cmd, 0, b"", mode, safety, c, evidence)
            status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
            c.check(not (status["q0_0_level"] and status["q0_1_level"]), "serial outputs never both high")
        _send(client, 0x72, 0, b"", mode, safety, c, evidence)
        safety.revoke("Auxiliary STOP sent")
        status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
        c.check(status["state"] == 0 and status["requested_motion"] == 0 and not status["q0_0_level"] and not status["q0_1_level"], "idle GPIO report after STOP")
        evidence["serial_stop_status"] = status
        _manual(evidence, "Serial output/STOP reports observed, but CLI cannot resolve exact 100ms interlock or mechanical stopping. Operator/HIL oscilloscope evidence required.")
    finally:
        _revoke_and_stop(client, safety, "Auxiliary scenario cleanup; mechanical stop not automatically proven")


def _hardware_watchdog(client, mode, safety, confirm, c, evidence):
    _require_motion_setup(mode, safety, confirm)
    for axis in (1, 2, 3):
        status = _feedback(client, axis, mode, safety, c, evidence)
        _baseline(status, safety.profile["axes"][str(axis)])
    _confirm(confirm, "Confirm secured stationary fault-test rig and E-stop. Pause all TX for watchdog observation while RX remains active. Latch will NOT be automatically cleared afterwards.")
    safety.revoke("Operator-confirmed TX-silence fault test")
    observed = False
    try:
        client.set_tx_silence(True)
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            statuses = dict(getattr(client, "statuses", {}))
            decoded = [decode_status(statuses[a]) for a in (1, 2, 3) if a in statuses]
            if len(decoded) == 3 and all(s.get("watchdog_latched") is True for s in decoded):
                observed = True; evidence["silent_rx_status"] = decoded; break
            if not getattr(client, "healthy", False):
                break
            time.sleep(0.01)
    finally:
        client.set_tx_silence(False)
    if not observed:
        raise _HardwareOutcome(Verdict.INCONCLUSIVE, "TX paused with RX retained but required latch evidence was not received; no CLEAR or automatic fault retry.")
    c.check(observed, "RX observed allaxes watchdog latch during TX silence")
    resumed = [_feedback(client, a, mode, safety, c, evidence) for a in (1, 2, 3)]
    c.check(all(s["watchdog_latched"] is True for s in resumed), "latch remains after TX resumes")
    evidence["required_external_stage"] = "firmware_ctest/HIL"
    return "driver_feedback", "RX-observed latch persists after TX resumes. Exact 500ms scheduling, failed-axis 100ms retry/count and physical stop are NOT proven by CLI. No auto CLEAR."


def _hardware_case(client, case, mode, safety, confirm, c, evidence):
    cid = case.case_id
    if cid.startswith("firmware."):
        _manual(evidence, "CLI cannot prove RX budget, reservation, FIFO or firmware max-retry scheduler. Require native firmware_ctest/HIL evidence; portable simulation PASS does not promote it.", "firmware_ctest")
    if cid in ("protocol.fixed_vectors", "protocol.command_shapes", "protocol.stream_recovery",
               "protocol.safety_bench", "protocol.safety_profile", "protocol.safety_lease", "protocol.safety_feedback",
               "diagnostic.corruption"):
        _simulate(case, c)
        evidence["boundary"] = "host-only assertions; no hardware capability evidence"
        return "sim", "Independent offline host assertions executed; not hardware evidence."
    if cid == "protocol.device_info":
        f = _send(client, 1, 0, b"", mode, safety, c, evidence)
        c.check(f.payload == bytes.fromhex("00000401010101020101010302020204030003"), "native four-axis info")
        return "protocol_hw", "Four-axis info/native units queried without changing modes."
    if cid in ("protocol.response_routing", "protocol.status_axes"):
        for axis in (1, 2, 3):
            status = _feedback(client, axis, mode, safety, c, evidence)
            c.check(status["axis"] == axis and status["result"] == 0, "valid status identity")
            if cid == "protocol.status_axes" and any(status.get(k) is None for k in ("position", "velocity", "running")):
                raise _HardwareOutcome(Verdict.INCONCLUSIVE, "Position/velocity/running validity is absent, never replace by zero.")
            evidence.setdefault("statuses", []).append(status)
        if cid == "protocol.response_routing":
            evidence["axis4_periodic"] = "not_observed_no_GET_STATUS4_or_fabricated_feedback"
            return "protocol_hw", "Three-axis response routing inspected; no axis-4 GET_STATUS request or physical-stop claim."
        # Axis 4 is inspected only as passive periodic evidence in status_axes.
        # Never query it as GET_STATUS4 or invent feedback when no sample exists.
        periodic = getattr(client, "statuses", {}).get(4)
        if periodic is None:
            evidence["axis4_periodic"] = "not_observed_no_GET_STATUS4_or_fabricated_feedback"
            return "protocol_hw", "Three-axis response routing inspected; axis 4 has no sampled periodic frame and was not queried as GET_STATUS4."
        dc_status = decode_status(periodic)
        if dc_status["result"] == NOT_CONFIGURED:
            c.check(dc_status["axis"] == 4, "axis4 periodic status reports per-axis NOT_CONFIGURED")
        else:
            c.check(dc_status["axis"] == 4 and dc_status["result"] == OK,
                    "axis4 periodic status has a legal result")
        evidence.setdefault("statuses", []).append(dc_status)
        return "protocol_hw", "Status routing/validity inspected; axis 4 used passive periodic status only, no physical motion asserted."
    if cid == "protocol.mode_queries":
        for axis in (1, 2, 3):
            f = _send(client, 0x50, axis, b"", mode, safety, c, evidence, allowed=(OK, NOT_SUPPORTED) if axis == 3 else (OK,))
            if response_result(f) == OK:
                c.check(len(f.payload) == 3 and f.payload[2] in (0, 1, 4, 5), "legal GET_MODE result")
            else:
                c.check(len(f.payload) == 2, "explicit unsupported capability response")
        return "protocol_hw", "Mode queried only; no SET_MODE transmitted."
    if cid == "protocol.stop_ack":
        for axis in (1, 2, 3):
            f = _send(client, 0x30, axis, b"", mode, safety, c, evidence)
            c.check(f.payload == b"\x00\x00", "axis STOP OK shape")
        f = _send(client, 0x30, 4, b"", mode, safety, c, evidence, allowed=(OK, NOT_CONFIGURED))
        c.check(response_result(f) == NOT_CONFIGURED, "axis4 STOP reports per-axis NOT_CONFIGURED")
        aggregate = _send(client, 0x31, 0, b"", mode, safety, c, evidence, allowed=(OK, MULTI_AXIS))
        decoded = decode_stop_all(aggregate)
        c.check(len(aggregate.payload) == 12 and decoded["executed"],
                "STOP_ALL executed with overall, four axis results and vehicle result")
        c.check(decoded["result"] == MULTI_AXIS
                and decoded["axis_results"] == {1: OK, 2: OK, 3: OK, 4: NOT_CONFIGURED},
                "STOP_ALL reports only axis4 NOT_CONFIGURED; aggregate is not all-axis success")
        evidence["stop_all"] = decoded
        evidence.update(protocol_completion="PASS",
                        aggregate_all_axes_success=False,
                        driver_acceptance="MANUAL_REQUIRED",
                        physical_acceptance="MANUAL_REQUIRED")
        return "protocol_hw", "Protocol PASS: STOP/STOP_ALL terminals and per-axis results are valid; aggregate remains MULTI_AXIS because axis 4 is NOT_CONFIGURED. Driver and physical stopping acceptance remain MANUAL_REQUIRED; no physical stop is claimed."
    if cid.startswith("motor.axis"):
        return _hardware_motor(client, case, mode, safety, confirm, c, evidence)
    if cid in ("aux.status", "aux.not_configured"):
        status = decode_aux_status(_send(client, 0x74, 0, b"", mode, safety, c, evidence))
        if not status["configured"]:
            _blocked("Mandatory auxiliary GPIOs are not configured.")
        c.check(not (status["q0_0_level"] and status["q0_1_level"]), "aux output interlock report")
        evidence["aux_status"] = status
        return "protocol_hw", "Configured auxiliary status inspected only; no movement/light side effect."
    if cid in ("aux.direction_deadtime", "aux.stop_interrupt", "aux.light"):
        return _hardware_aux(client, case, mode, safety, confirm, c, evidence)
    if cid == "diagnostic.proactive_no_get":
        return _hardware_proactive_diagnostic(client, c, evidence)
    if cid == "diagnostic.empty":
        return _hardware_empty_diagnostic(client, mode, safety, c, evidence)
    if cid in ("diagnostic.snapshot", "diagnostic.transfer", "storage.not_configured"):
        return _hardware_diagnostic(client, mode, safety, c, evidence)
    if cid == "watchdog.tx_silence":
        return _hardware_watchdog(client, mode, safety, confirm, c, evidence)
    if cid.startswith("reboot."):
        if mode == "motion" and callable(confirm):
            _confirm(confirm, "Manual reset/HIL only: use the physical reset control when the rig is secured. This runner does NOT toggle RTS/DTR, power, clear diagnostics, or restore lights.")
        _manual(evidence, "Manual physical reset/IWDG and before/after correlated event/outputs need independent operator/HIL evidence. No automatic power/reset or light restoration.")
    if cid.startswith("storage.") or cid.startswith("watchdog.") or cid == "aux.reverse_priority":
        _manual(evidence, "Fault injection/internal timing cannot be established by safe CLI bench queries. Require independent firmware_ctest/HIL; no automatic CLEAR or destructive storage fault.", "firmware_ctest")
    _manual(evidence, "Model command/fault/mode coverage does not authorize automatic hardware mutation. Requires separately planned, operator-confirmed HIL; no bench motion or default CLEAR.")
