from __future__ import annotations

import ctypes
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from collections import deque
from pathlib import Path
from typing import Any

import serial
from serial.tools import list_ports
from PySide6.QtCore import QAbstractTableModel, QModelIndex, QSettings, QSignalBlocker, QTimer, Qt, QUrl
from PySide6.QtGui import QColor, QDesktopServices, QDoubleValidator, QFont, QIcon, QIntValidator, QPalette, QPixmap
from PySide6.QtNetwork import QNetworkAccessManager, QNetworkReply, QNetworkRequest
from PySide6.QtWidgets import (
    QApplication,
    QAbstractItemView,
    QAbstractSpinBox,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QSizePolicy,
    QSplitter,
    QStatusBar,
    QStyle,
    QTabWidget,
    QTableView,
    QTableWidget,
    QTableWidgetItem,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from protocol_core import (
    ProtocolError,
    default_variable_values,
    decode_frame_details,
    encode_correlated_response,
    encode_frame,
    find_matching_command,
    find_matching_frame,
    format_hex,
    load_protocol,
    localized_value,
    modbus_crc16,
    resolve_follow_up_frame,
    split_framed_bytes,
)
from virtual_ports import (
    COM0COM_DOWNLOAD_URL,
    VirtualPortError,
    count_unassigned_ports,
    find_setupc,
    launch_elevated_install,
    list_virtual_pairs,
    non_ports_class_names,
    query_com0com_driver_problems,
    virtual_ports_ready,
)
from i18n_extra import EXTRA_UI_TEXT, LANGUAGE_OPTIONS
from themes import ThemeSwitch, apply_theme, direction_color, set_status, theme_colors


def resource_root() -> Path:
    bundled_root = getattr(sys, "_MEIPASS", None)
    if bundled_root:
        return Path(bundled_root)
    return Path(__file__).resolve().parent


ROOT = resource_root()
SAMPLE_PROTOCOL = ROOT / "sample_protocol.json"
ASSETS_DIR = ROOT / "assets"
LOGO_PATH = ASSETS_DIR / "serial-protocol-tester-logo.png"
PROJECT_ROOT = Path(__file__).resolve().parents[3]
# 优先取随包/同目录的协议文件（脚本模式下即 app/pipe_robot_protocol.json，
# PyInstaller 打包后即 _MEIPASS 里的同名文件），这样源码副本与打包 EXE 都能
# 脱离原仓库路径独立运行；找不到时回退到仓库内路径。
PROJECT_PROTOCOL = (ROOT / "pipe_robot_protocol.json"
                    if (ROOT / "pipe_robot_protocol.json").exists()
                    else PROJECT_ROOT / "tests" / "serial_protocol_assistant" / "pipe_robot_protocol.json")


def _default_log_root() -> Path:
    """会话日志根目录。

    打包后写到可执行文件同目录的 logs/；脚本模式写到 app/ 同级目录的 logs/。
    这样两种启动方式的历史日志都持久、可定位，不会像 onefile 打包那样随
    临时解包目录在进程退出后被清理。
    """
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent / "logs"
    return Path(__file__).resolve().parent.parent / "logs"


PROJECT_LOG_ROOT = _default_log_root()
APP_VERSION = "1.4.1"
AUTHOR = "十个核桃 / 10walnut"
PROJECT_URL = "https://github.com/10walnut/serial-protocol-tester-app"
SKILL_PROJECT_URL = "https://github.com/10walnut/serial-protocol-tester-skill"
SKILL_DOWNLOAD_URL = "https://github.com/10walnut/serial-protocol-tester-skill/releases/latest/download/serial-protocol-assistant-skill.zip"
LATEST_RELEASE_API = "https://api.github.com/repos/10walnut/serial-protocol-tester-app/releases/latest"
COMMON_BAUDRATES = (
    300,
    600,
    1200,
    2400,
    4800,
    9600,
    14400,
    19200,
    38400,
    57600,
    115200,
    128000,
    230400,
    256000,
    460800,
    921600,
    1000000,
)
MAX_RX_FRAMES_PER_POLL = 32
MAX_TRAFFIC_ROWS = 2000
TRAFFIC_TRIM_ROWS = 500
TRAFFIC_STATUS_REFRESH_MS = 250
HEARTBEAT_PERIOD_MS = 100
# 位置模式单次移动上限（实测 >约40000 会失败），大行程由上位机自动分段。
SEGMENT_MAX_COUNTS = 40000
# 手册寄存器映射（read_register 批量读用）：地址 -> 名称。
_PUSI_REGISTERS = [
    (0x6000, "错误状态"), (0x6001, "控制器状态"), (0x6002, "方向"),
    (0x6007, "工作模式"), (0x6008, "启动速度"), (0x6009, "停止速度"),
    (0x600A, "加速度档位"), (0x600B, "减速度档位"), (0x600C, "细分数"),
    (0x600D, "最大相电流"), (0x6011, "电机使能"), (0x6015, "传感器类型"),
]
_YZ_AIM_REGISTERS = [
    (0x00, "Modbus使能"), (0x01, "输出使能"), (0x02, "目标速度"),
    (0x03, "加速度"), (0x09, "DIR极性"), (0x0A, "电子齿轮分子"),
    (0x0B, "电子齿轮分母"), (0x0E, "报警代码"), (0x0F, "系统电流"),
    (0x10, "当前速度"), (0x11, "系统电压"), (0x12, "系统温度"),
    (0x13, "PWM"), (0x15, "设备地址"), (0x19, "特殊功能"),
]
AXIS_REGISTER_MAPS = {1: _PUSI_REGISTERS, 2: _PUSI_REGISTERS, 3: _YZ_AIM_REGISTERS}

# 输出角度 = 计数 × 该系数（轴2 10:1 转台、轴3 36:1 打磨；轴1 直线轴无角度）。
AXIS_DEGREES_PER_COUNT = {
    2: 360.0 / (16384.0 * 10.0),
    3: 360.0 / (8192.0 * 36.0),
}
FOLLOW_SCROLL_REFRESH_MS = 100
SESSION_LOG_FLUSH_INTERVAL_MS = 250
SESSION_LOG_FLUSH_RECORDS = 32
DIAGNOSTIC_ACK_NEXT = 0x00
DIAGNOSTIC_ACK_NACK = 0x01
DIAGNOSTIC_ACK_COMPLETE = 0x02
DIAGNOSTIC_ACK_ABORT = 0x03
DIAGNOSTIC_VERSION = 0x01
DIAGNOSTIC_FLAG_FIRST = 0x01
DIAGNOSTIC_FLAG_LAST = 0x02
DIAGNOSTIC_FLAG_FROM_STORAGE = 0x08
DIAGNOSTIC_FLAGS_ALLOWED = (
    DIAGNOSTIC_FLAG_FIRST | DIAGNOSTIC_FLAG_LAST | DIAGNOSTIC_FLAG_FROM_STORAGE
)
DIAGNOSTIC_RECORD_KIND_EVENT = 0x02
DIAGNOSTIC_FRAGMENT_DATA_MAX = 54
DIAGNOSTIC_STREAM_DATA_CAPACITY = 512
DIAGNOSTIC_MAX_FRAGMENTS = (
    DIAGNOSTIC_STREAM_DATA_CAPACITY + DIAGNOSTIC_FRAGMENT_DATA_MAX - 1
) // DIAGNOSTIC_FRAGMENT_DATA_MAX
DIAGNOSTIC_BLOB_TRAILER_LENGTH = 12
DIAGNOSTIC_BLOB_MAGIC = 0x44494147
DIAGNOSTIC_BLOB_SCHEMA_VERSION = 2
DIAGNOSTIC_BLOB_MIN_LENGTH = 154
DIAGNOSTIC_BLOB_MAX_LENGTH = 386
DIAGNOSTIC_ALL_FRAGMENTS = 0xFFFF


def validate_diagnostic_blob(blob: bytes) -> tuple[int, int]:
    """Validate the firmware's Schema 2 diagnostic trailer and body CRC."""
    if not isinstance(blob, bytes):
        raise ValueError("diagnostic blob is not bytes")
    if not DIAGNOSTIC_BLOB_MIN_LENGTH <= len(blob) <= DIAGNOSTIC_BLOB_MAX_LENGTH:
        raise ValueError("diagnostic blob length is outside Schema 2 bounds")

    body = blob[:-DIAGNOSTIC_BLOB_TRAILER_LENGTH]
    magic = int.from_bytes(blob[-12:-8], "little")
    schema = int.from_bytes(blob[-8:-6], "little")
    declared_length = int.from_bytes(blob[-6:-4], "little")
    expected_crc = int.from_bytes(blob[-4:], "little")
    actual_crc = zlib.crc32(body) & 0xFFFFFFFF
    if magic != DIAGNOSTIC_BLOB_MAGIC:
        raise ValueError("diagnostic blob magic mismatch")
    if schema != DIAGNOSTIC_BLOB_SCHEMA_VERSION:
        raise ValueError("unsupported diagnostic blob schema")
    if declared_length != len(blob):
        raise ValueError("diagnostic blob length trailer mismatch")
    if actual_crc != expected_crc:
        raise ValueError("diagnostic blob CRC32 mismatch")
    return schema, actual_crc


def decode_diagnostic_blob(blob: bytes) -> dict[str, Any]:
    """Decode the firmware Schema 2 diagnostic snapshot after CRC validation."""
    schema, crc32 = validate_diagnostic_blob(blob)
    body = blob[:-DIAGNOSTIC_BLOB_TRAILER_LENGTH]
    sequence, axis_count, clear_unconfirmed, clear_confirmed, clear_requested = struct.unpack_from(
        "<IBBBB", body
    )
    if axis_count != 4 or any(value not in (0, 1) for value in (clear_unconfirmed, clear_confirmed, clear_requested)):
        raise ValueError("invalid diagnostic header")

    offset = 8
    axes: list[dict[str, Any]] = []
    for axis in range(1, 4):
        valid, flags, alarm, position, velocity, current, temperature = struct.unpack_from(
            "<IIIqiii", body, offset
        )
        if valid & ~31 or flags & ~31:
            raise ValueError("unknown diagnostic axis bits")
        axes.append(
            {
                "axis": axis,
                "valid_fields": valid,
                "state_flags": flags,
                "position": position if valid & 1 else None,
                "velocity": velocity if valid & 2 else None,
                "current": current if valid & 4 else None,
                "temperature": temperature if valid & 8 else None,
                "alarm_code": alarm if valid & 16 else None,
            }
        )
        offset += 32

    valid, flags, target_rpm, voltage_mv, fault_code, snapshot_age_ms = struct.unpack_from(
        "<IIIIII", body, offset
    )
    if valid & ~0x0F or flags & ~0x1F:
        raise ValueError("unknown diagnostic DC bits")
    axes.append(
        {
            "axis": 4,
            "valid_fields": valid,
            "state_flags": flags if valid & 1 else None,
            "target_rpm": target_rpm if valid & 2 else None,
            "voltage_mV": voltage_mv if valid & 4 else None,
            "fault_code": fault_code if valid & 8 else None,
            "snapshot_age_ms": snapshot_age_ms,
        }
    )
    offset += 24

    aux_input_bits, aux_output_bits, aux_fault_bits = struct.unpack_from("<III", body, offset)
    offset += 12
    motion_count = body[offset]
    offset += 1
    if motion_count > 2 or offset + motion_count * 36 + 1 > len(body):
        raise ValueError("invalid diagnostic motion count")
    motions: list[dict[str, Any]] = []
    for _ in range(motion_count):
        command = struct.unpack_from("<IIBBHqiIIi", body, offset)
        command_sequence, timestamp_ms, axis, kind, reserved, position, velocity, acceleration, deceleration, result = command
        if axis not in (0, 1, 2, 3, 4, 0xFF) or not 1 <= kind <= 15 or reserved:
            raise ValueError("invalid diagnostic motion record")
        motions.append(
            {
                "sequence": command_sequence,
                "timestamp_ms": timestamp_ms,
                "axis": axis,
                "type": kind,
                "position": position,
                "velocity": velocity,
                "acceleration": acceleration,
                "deceleration": deceleration,
                "result": result,
            }
        )
        offset += 36

    event_count = body[offset]
    offset += 1
    if event_count > 8 or offset + event_count * 20 != len(body):
        raise ValueError("invalid diagnostic event count/length")
    events: list[dict[str, Any]] = []
    for _ in range(event_count):
        event_sequence, timestamp_ms, event_type, axis, reserved, code, detail = struct.unpack_from(
            "<IIBBHIi", body, offset
        )
        if axis not in (0, 1, 2, 3, 4, 0xFF) or not 1 <= event_type <= 5 or reserved:
            raise ValueError("invalid diagnostic event")
        events.append(
            {
                "sequence": event_sequence,
                "timestamp_ms": timestamp_ms,
                "type": event_type,
                "axis": axis,
                "code": code,
                "detail": detail,
            }
        )
        offset += 20

    return {
        "schema_version": schema,
        "total_length": len(blob),
        "crc32": crc32,
        "state_sequence": sequence,
        "axis_count": axis_count,
        "clear_unconfirmed": clear_unconfirmed,
        "clear_confirmed": clear_confirmed,
        "clear_requested": clear_requested,
        "axes": axes,
        "aux_input_bits": aux_input_bits,
        "aux_output_bits": aux_output_bits,
        "aux_fault_bits": aux_fault_bits,
        "motion_count": motion_count,
        "motions": motions,
        "event_count": event_count,
        "events": events,
    }


def version_key(value: str) -> tuple[int, int, int]:
    numbers = [int(part) for part in re.findall(r"\d+", value)[:3]]
    return tuple((numbers + [0, 0, 0])[:3])


def is_windows_admin() -> bool:
    if os.name != "nt":
        return True
    try:
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except OSError:
        return False


def relaunch_as_admin() -> bool:
    if os.name != "nt" or is_windows_admin():
        return False
    if getattr(sys, "frozen", False):
        executable = sys.executable
        arguments = subprocess.list2cmdline(sys.argv[1:])
        working_directory = str(Path(sys.executable).resolve().parent)
    else:
        executable = sys.executable
        arguments = subprocess.list2cmdline([str(Path(__file__).resolve()), *sys.argv[1:]])
        working_directory = str(Path(__file__).resolve().parent)
    result = ctypes.windll.shell32.ShellExecuteW(
        None,
        "runas",
        executable,
        arguments,
        working_directory,
        1,
    )
    if result <= 32:
        ctypes.windll.user32.MessageBoxW(
            None,
            f"无法以管理员权限启动串口协议助手（错误代码 {result}）。",
            "串口协议助手",
            0x10,
        )
    return True


def open_external_url(url: str) -> bool:
    target = QUrl(url)
    if not target.isValid() or target.scheme().lower() not in {"http", "https"}:
        return False
    if os.name == "nt":
        creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            subprocess.Popen(
                ["explorer.exe", url],
                close_fds=True,
                creationflags=creation_flags,
            )
            return True
        except (OSError, subprocess.SubprocessError):
            pass
        try:
            os.startfile(url, "open")
            return True
        except (OSError, TypeError):
            pass
        try:
            shell_execute = ctypes.WinDLL("shell32", use_last_error=True).ShellExecuteW
            shell_execute.argtypes = [
                ctypes.c_void_p,
                ctypes.c_wchar_p,
                ctypes.c_wchar_p,
                ctypes.c_wchar_p,
                ctypes.c_wchar_p,
                ctypes.c_int,
            ]
            shell_execute.restype = ctypes.c_void_p
            result = shell_execute(None, "open", url, None, None, 1)
            if result and int(result) > 32:
                return True
        except (AttributeError, OSError, TypeError, ValueError):
            pass
    if QDesktopServices.openUrl(target):
        return True
    if os.name == "nt":
        try:
            subprocess.Popen(
                ["rundll32.exe", "url.dll,FileProtocolHandler", url],
                close_fds=True,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            return True
        except (OSError, subprocess.SubprocessError):
            pass
    return False


# 轴的用户可见名称：状态表、寄存器面板、下拉框统一使用。
AXIS_LABELS = {
    "zh": {1: "撑开收缩轴", 2: "转台旋转轴", 3: "打磨角度调整轴", 4: "打磨电机"},
    "en": {1: "Expand axis", 2: "Turntable", 3: "Grind angle", 4: "Grinder"},
}

UI_TEXT = {
    "zh": {
        "title": "串口协议助手",
        "dark_theme": "夜间主题",
        "theme_tooltip": "切换深色或浅色主题，自动记住选择",
        "language_button": "EN",
        "no_protocol": "未加载协议",
        "load_protocol": "加载协议",
        "connection": "连接设置",
        "role": "角色",
        "host": "上位机",
        "device": "下位机",
        "transport": "通信通道",
        "internal_transport": "内部虚拟链路",
        "serial_transport": "串口或 URL",
        "endpoint": "端口",
        "refresh": "刷新",
        "virtual_ports": "虚拟串口",
        "baudrate": "波特率",
        "baudrate_invalid": "波特率必须是 50 到 4000000 之间的整数。",
        "data_bits": "数据位",
        "parity": "校验位",
        "parity_none": "无",
        "parity_even": "偶校验",
        "parity_odd": "奇校验",
        "parity_mark": "标记",
        "parity_space": "空格",
        "stop_bits": "停止位",
        "open": "打开",
        "close": "关闭",
        "opened": "已打开",
        "closed": "已关闭",
        "commands": "命令",
        "command_headers": ["名称", "命令原文", "注释", "波特率", "返回原文", "ID"],
        "select_command": "请选择命令",
        "send_request": "发送请求",
        "simulate_request": "模拟收到请求",
        "send_response": "手动发送应答",
        "traffic": "通讯记录与返回解析",
        "axis_status": "实时轴状态（只读）",
        "axis_status_headers": ["轴", "链路/状态", "结果", "位置/输出指令", "编码器", "角度", "速度/电压", "电流", "温度", "报警/故障", "状态位", "有效掩码", "最近更新时间"],
        "diagnostic_summary": "最新诊断快照（Schema 2）",
        "diagnostic_export": "导出 Blob",
        "diagnostic_no_data": "尚未收到完整诊断快照",
        "diagnostic_received": "已接收诊断流 {stream}，共 {fragments} 片；正文和 CRC32 已校验",
        "diagnostic_export_dialog": "导出诊断 Blob",
        "diagnostic_file_filter": "诊断 Blob (*.bin);;所有文件 (*)",
        "diagnostic_export_failed": "诊断 Blob 导出失败",
        "diagnostic_exported": "诊断 Blob 已导出：{path}",
        "axis_no_data": "未收到",
        "axis_timeout": "超时",
        "axis_online": "在线",
        "axis_enabled": "使能",
        "axis_running": "运行",
        "axis_fault": "故障",
        "axis_ok": "OK",
        "axis_error": "错误 0x{code:04X}",
        "axis_na": "—",
        "axis_never": "—",
        "log_headers": ["时间", "方向", "命令", "原始 HEX", "文本", "结果"],
        "decoded_fields": "发送/接收数据解释",
        "decoded_fields_selected": "发送/接收数据解释 · {time} {direction} · {command}",
        "decoded_fields_pending": "待解析 · {time} {direction} · {command} · 点击“刷新解析”查看字段解释",
        "register_browse": "寄存器浏览（按手册批量读）",
        "register_read_all": "读取全部",
        "register_addr": "地址",
        "register_name": "名称",
        "register_value": "值",
        "register_read_failed": "读取失败",
        "tab_monitor": "监控",
        "tab_axis_detail": "轴详情",
        "detail_axis_title": "轴 {axis}",
        "detail_position": "位置（计数）",
        "detail_angle": "角度",
        "detail_velocity": "速度",
        "detail_current": "电流",
        "detail_temperature": "温度",
        "detail_alarm": "报警",
        "detail_state": "状态位",
        "detail_updated": "最近更新",
        "hide_heartbeat": "隐藏心跳",
        "hide_heartbeat_tip": "从日志中隐藏心跳帧（100ms 一条，通常不需要看）",
        "hide_status": "隐藏状态帧",
        "hide_status_tip": "从日志中隐藏设备主动上报的状态帧（0x82）",
        "follow_latest": "跟随最新",
        "refresh_details": "刷新解析",
        "clear": "清空",
        "decoded_headers": ["方向", "字节位置", "字段", "功能/作用", "原始字节", "类型/规则", "计算过程", "结果"],
        "ready": "就绪",
        "load_dialog_title": "加载协议",
        "file_filter": "串口协议 (*.json);;所有文件 (*)",
        "protocol_error": "协议错误",
        "loaded_commands": "已加载 {count} 条命令",
        "no_protocol_title": "未加载协议",
        "no_protocol_message": "请先加载协议 JSON。",
        "endpoint_required": "请选择 COM 端口，或输入 loop:// 等串口 URL",
        "internal_name": "内部虚拟链路",
        "connected": "已连接：{endpoint}",
        "connection_failed": "连接失败",
        "connection_failed_status": "连接失败：{error}",
        "closed_status": "连接已关闭",
        "no_command_title": "未选择命令",
        "no_command_message": "请先选择一条命令。",
        "not_connected_title": "未连接",
        "not_connected_message": "请先打开连接。",
        "no_response_title": "无应答",
        "no_response_message": "该命令没有配置应答帧。",
        "unmatched": "未匹配",
        "traffic_status": "{direction} {count} 字节 · {command}",
        "rx_device_unmatched": "已接收 {count} 字节，但未匹配协议请求，因此没有自动应答。请确认角色为下位机、串口助手使用 HEX 发送，并检查帧长度与校验和。",
        "rx_host_request": "收到请求“{command}”，当前为上位机角色，不会自动应答；要模拟设备请切换为下位机。",
        "rx_auto_reply_disabled": "已匹配请求“{command}”，但该命令未启用 auto_reply 或未配置应答行为。",
        "output_cleared": "已清空输出",
        "serial_error": "串口错误",
        "error_status": "错误：{error}",
        "vp_title": "创建虚拟串口对",
        "vp_intro": "本功能调用已安装的 com0com 驱动创建两个互联 COM 端口。创建时 Windows 会请求管理员权限。",
        "vp_driver": "setupc.exe 路径",
        "vp_browse": "选择",
        "vp_port_a": "本软件端口",
        "vp_port_b": "外部软件端口",
        "vp_port_decrease": "减小端口号",
        "vp_port_increase": "增大端口号",
        "vp_create": "创建端口对",
        "vp_refresh": "刷新状态",
        "vp_close": "关闭",
        "vp_not_found": "未检测到 com0com。请先从官方项目安装驱动，或手动选择 setupc.exe。",
        "vp_found": "已检测到 com0com：{path}",
        "vp_download": "打开 com0com 官方下载页面",
        "vp_existing": "com0com 当前端口",
        "vp_no_output": "尚未读取端口状态。",
        "vp_select_title": "选择 com0com setupc.exe",
        "vp_executable_filter": "程序 (setupc.exe);;所有文件 (*)",
        "vp_driver_missing_title": "缺少虚拟串口驱动",
        "vp_driver_missing_message": "未找到 setupc.exe。请先安装 com0com 或选择正确路径。",
        "vp_invalid_title": "端口设置无效",
        "vp_same_port": "两个端口号不能相同。",
        "vp_conflict_title": "端口号已占用",
        "vp_conflict_message": "以下端口已存在：{ports}\n请选择其他端口号。",
        "vp_uac_title": "确认创建虚拟串口",
        "vp_uac_message": "将创建 {port_a} ↔ {port_b}。Windows 随后会显示管理员权限确认窗口。是否继续？",
        "vp_error_title": "虚拟串口错误",
        "vp_driver_unsigned": "检测到 {count} 个失效的 com0com 设备：错误代码 52，Windows 无法验证驱动数字签名。请卸载当前 com0com，安装与当前 Windows 匹配的已签名版本并重启；软件已停止创建，以免继续产生无效设备。",
        "vp_driver_problem": "检测到 {count} 个 com0com 驱动异常（{codes}）。请先在设备管理器中修复或重新安装驱动。",
        "vp_unassigned": "检测到 {count} 个未完成的 COM# 端口。请先修复或卸载这些失效设备，再创建新端口对。",
        "vp_wrong_class": "检测到未注册到“端口（COM 和 LPT）”的旧端口：{ports}。请先在 com0com Setup 中删除对应端口对，再由本软件重新创建。",
        "vp_wrong_class_title": "旧虚拟端口不可用",
        "vp_creating": "正在创建并验证 {port_a} ↔ {port_b}，请完成 Windows 管理员确认…",
        "vp_created_title": "虚拟串口已创建",
        "vp_created_message": "已验证 {port_a} ↔ {port_b}，两个端口现在可供软件使用。",
        "vp_verify_failed": "创建命令已运行，但 Windows 串口枚举中没有检测到 {port_a} 和 {port_b}。只有两个端口都出现在“端口（COM 和 LPT）”后才可使用；请删除旧的自定义类端口对后重试。",
        "variable_title": "输入发送参数：{command}",
        "variable_ok": "生成并发送",
        "variable_cancel": "取消",
        "variable_decrease": "减少 {label}",
        "variable_increase": "增加 {label}",
        "formula": "公式",
        "about_tooltip": "关于与检查更新",
        "about_title": "关于串口协议助手",
        "about_app": "串口协议助手",
        "about_version": "版本 {version}",
        "about_author": "作者：{author}",
        "about_project": "软件项目地址",
        "about_skill": "协议转换 Skill 项目地址",
        "about_donation": "赞赏",
        "about_alipay": "支付宝",
        "about_wechat": "微信赞赏",
        "about_check_update": "检查更新",
        "about_checking": "正在检查 GitHub 最新版本…",
        "about_latest": "当前已是最新版本。",
        "about_update_available": "发现新版本 {version}，打开发布页面",
        "about_open_release": "打开新版本",
        "about_update_error": "检查更新失败：{error}",
        "about_close": "关闭",
        "about_tab_about": "关于",
        "about_tab_skill": "Skill 下载与使用",
        "about_tab_support": "支持作者",
        "about_support_message": "如果这个工具为你的串口调试节省了时间，欢迎请作者喝杯咖啡。每一份支持都会用于继续修复兼容性、补充协议示例并维护开源版本。感谢你的认可与支持。",
        "about_skill_intro": "Serial Protocol Assistant Skill 可以读取协议文档并生成本软件可加载的 serial_protocol.v1 JSON。",
        "about_skill_download": "下载 Skill ZIP",
        "about_skill_open": "打开 Skill 项目与详细教程",
        "about_skill_steps": "1. 下载 Skill ZIP。\n\n2. Codex：运行 .\\install.ps1 -Target codex\n   Claude Code：运行 .\\install.ps1 -Target claude\n   WorkBuddy / Harness：按项目 README 选择对应目标。\n\n3. 豆包：打开“技能新建”→“上传技能”，直接上传包含 SKILL.md 的 Skill ZIP 压缩包。\n\n4. 提示词示例：\n使用 serial-protocol-assistant Skill 读取协议，只输出中文 JSON；生成后运行校验器，并为每个发送和接收字段写明作用与计算公式。",
        "about_link_error_title": "无法打开链接",
        "about_link_error_message": "无法调用默认浏览器打开：\n{url}",
    },
    "en": {
        "title": "Serial Protocol Assistant",
        "dark_theme": "Dark theme",
        "theme_tooltip": "Switch between dark and light themes; your choice is saved",
        "language_button": "中文",
        "no_protocol": "No protocol loaded",
        "load_protocol": "Load protocol",
        "connection": "Connection",
        "role": "Role",
        "host": "Host",
        "device": "Device",
        "transport": "Transport",
        "internal_transport": "Internal virtual link",
        "serial_transport": "COM port or serial URL",
        "endpoint": "Endpoint",
        "refresh": "Refresh",
        "virtual_ports": "Virtual ports",
        "baudrate": "Baud rate",
        "baudrate_invalid": "Baud rate must be an integer from 50 to 4000000.",
        "data_bits": "Data bits",
        "parity": "Parity",
        "parity_none": "None",
        "parity_even": "Even",
        "parity_odd": "Odd",
        "parity_mark": "Mark",
        "parity_space": "Space",
        "stop_bits": "Stop bits",
        "open": "Open",
        "close": "Close",
        "opened": "Open",
        "closed": "Closed",
        "commands": "Commands",
        "command_headers": ["Name", "Request", "Annotation", "Baud", "Response", "ID"],
        "select_command": "Select a command",
        "send_request": "Send request",
        "simulate_request": "Simulate request",
        "send_response": "Send response",
        "traffic": "Traffic and decoded response",
        "axis_status": "Live axis status (read-only)",
        "axis_status_headers": ["Axis", "Link/state", "Result", "Position/output command", "Encoder", "Angle", "Speed/voltage", "Current", "Temperature", "Alarm/fault", "State flags", "Valid mask", "Last update"],
        "diagnostic_summary": "Latest diagnostic snapshot (Schema 2)",
        "diagnostic_export": "Export Blob",
        "diagnostic_no_data": "No complete diagnostic snapshot received",
        "diagnostic_received": "Diagnostic stream {stream} received ({fragments} fragments); body and CRC32 validated",
        "diagnostic_export_dialog": "Export diagnostic Blob",
        "diagnostic_file_filter": "Diagnostic Blob (*.bin);;All files (*)",
        "diagnostic_export_failed": "Diagnostic Blob export failed",
        "diagnostic_exported": "Diagnostic Blob exported: {path}",
        "axis_no_data": "No data",
        "axis_timeout": "Timeout",
        "axis_online": "Online",
        "axis_enabled": "Enabled",
        "axis_running": "Running",
        "axis_fault": "Fault",
        "axis_ok": "OK",
        "axis_error": "Error 0x{code:04X}",
        "axis_na": "—",
        "axis_never": "—",
        "log_headers": ["Time", "Direction", "Command", "Raw HEX", "Text", "Result"],
        "decoded_fields": "Transmitted/received data details",
        "decoded_fields_selected": "Transmitted/received data details · {time} {direction} · {command}",
        "decoded_fields_pending": "Pending · {time} {direction} · {command} · click Refresh details to decode",
        "register_browse": "Registers (batch read)",
        "register_read_all": "Read all",
        "register_addr": "Address",
        "register_name": "Name",
        "register_value": "Value",
        "register_read_failed": "read failed",
        "tab_monitor": "Monitor",
        "tab_axis_detail": "Axis detail",
        "detail_axis_title": "Axis {axis}",
        "detail_position": "Position (counts)",
        "detail_angle": "Angle",
        "detail_velocity": "Velocity",
        "detail_current": "Current",
        "detail_temperature": "Temperature",
        "detail_alarm": "Alarm",
        "detail_state": "State flags",
        "detail_updated": "Last update",
        "hide_heartbeat": "Hide heartbeat",
        "hide_heartbeat_tip": "Hide heartbeat frames (one every 100 ms) from the log",
        "hide_status": "Hide status",
        "hide_status_tip": "Hide unsolicited status frames (0x82) from the log",
        "follow_latest": "Follow latest",
        "refresh_details": "Refresh details",
        "clear": "Clear",
        "decoded_headers": ["Direction", "Bytes", "Field", "Purpose", "Raw bytes", "Type/rule", "Calculation", "Result"],
        "ready": "Ready",
        "load_dialog_title": "Load protocol",
        "file_filter": "Serial protocol (*.json);;All files (*)",
        "protocol_error": "Protocol error",
        "loaded_commands": "Loaded {count} commands",
        "no_protocol_title": "No protocol",
        "no_protocol_message": "Load a protocol JSON first.",
        "endpoint_required": "Select a COM port or enter a serial URL such as loop://",
        "internal_name": "internal virtual link",
        "connected": "Connected: {endpoint}",
        "connection_failed": "Connection failed",
        "connection_failed_status": "Connection failed: {error}",
        "closed_status": "Connection closed",
        "no_command_title": "No command",
        "no_command_message": "Select a command first.",
        "not_connected_title": "Not connected",
        "not_connected_message": "Open the connection first.",
        "no_response_title": "No response",
        "no_response_message": "This command has no configured response frame.",
        "unmatched": "Unmatched",
        "traffic_status": "{direction} {count} bytes · {command}",
        "rx_device_unmatched": "Received {count} bytes but no protocol request matched, so no automatic reply was sent. Select Device, send HEX bytes, and verify frame length and checksum.",
        "rx_host_request": "Received request '{command}'. Host mode does not auto-reply; switch to Device to emulate the device.",
        "rx_auto_reply_disabled": "Request '{command}' matched, but auto_reply is disabled or no reply behavior is configured.",
        "output_cleared": "Output cleared",
        "serial_error": "Serial error",
        "error_status": "Error: {error}",
        "vp_title": "Create virtual COM pair",
        "vp_intro": "This feature calls an installed com0com driver to create two linked COM ports. Windows administrator approval is required.",
        "vp_driver": "setupc.exe path",
        "vp_browse": "Browse",
        "vp_port_a": "This application",
        "vp_port_b": "External application",
        "vp_port_decrease": "Decrease COM number",
        "vp_port_increase": "Increase COM number",
        "vp_create": "Create port pair",
        "vp_refresh": "Refresh status",
        "vp_close": "Close",
        "vp_not_found": "com0com was not detected. Install it from the official project first, or select setupc.exe manually.",
        "vp_found": "com0com detected: {path}",
        "vp_download": "Open the official com0com download page",
        "vp_existing": "Current com0com ports",
        "vp_no_output": "Port status has not been read yet.",
        "vp_select_title": "Select com0com setupc.exe",
        "vp_executable_filter": "Program (setupc.exe);;All files (*)",
        "vp_driver_missing_title": "Virtual port driver missing",
        "vp_driver_missing_message": "setupc.exe was not found. Install com0com or select the correct path.",
        "vp_invalid_title": "Invalid port settings",
        "vp_same_port": "The two port numbers must be different.",
        "vp_conflict_title": "COM number already in use",
        "vp_conflict_message": "These ports already exist: {ports}\nChoose different port numbers.",
        "vp_uac_title": "Confirm virtual port creation",
        "vp_uac_message": "Create {port_a} ↔ {port_b}? Windows will request administrator approval.",
        "vp_error_title": "Virtual port error",
        "vp_driver_unsigned": "Detected {count} failed com0com devices: error 52 means Windows cannot verify the driver signature. Uninstall this com0com build, install a signed version compatible with this Windows release, and reboot. Creation is blocked to avoid more invalid devices.",
        "vp_driver_problem": "Detected {count} com0com driver problems ({codes}). Repair or reinstall the driver in Device Manager first.",
        "vp_unassigned": "Detected {count} unfinished COM# ports. Repair or remove these failed devices before creating another pair.",
        "vp_wrong_class": "Legacy ports not registered under Ports (COM & LPT) were found: {ports}. Remove their pair in com0com Setup, then recreate it with this application.",
        "vp_wrong_class_title": "Legacy virtual ports are unusable",
        "vp_creating": "Creating and verifying {port_a} ↔ {port_b}; complete the Windows administrator prompt…",
        "vp_created_title": "Virtual ports created",
        "vp_created_message": "Verified {port_a} ↔ {port_b}. Both ports are now available to applications.",
        "vp_verify_failed": "The command ran, but Windows serial enumeration did not find {port_a} and {port_b}. Both ports must appear under Ports (COM & LPT); remove legacy custom-class pairs and retry.",
        "variable_title": "Enter transmit values: {command}",
        "variable_ok": "Build and send",
        "variable_cancel": "Cancel",
        "variable_decrease": "Decrease {label}",
        "variable_increase": "Increase {label}",
        "formula": "Formula",
        "about_tooltip": "About and check for updates",
        "about_title": "About Serial Protocol Assistant",
        "about_app": "Serial Protocol Assistant",
        "about_version": "Version {version}",
        "about_author": "Author: {author}",
        "about_project": "Application repository",
        "about_skill": "Protocol Skill repository",
        "about_donation": "Support the author",
        "about_alipay": "Alipay",
        "about_wechat": "WeChat",
        "about_check_update": "Check for updates",
        "about_checking": "Checking the latest GitHub release…",
        "about_latest": "This is the latest version.",
        "about_update_available": "Version {version} is available; open the release page",
        "about_open_release": "Open release",
        "about_update_error": "Update check failed: {error}",
        "about_close": "Close",
        "about_tab_about": "About",
        "about_tab_skill": "Download and use Skill",
        "about_tab_support": "Support",
        "about_support_message": "If this tool saves time during serial debugging, you can support its continued development. Contributions help maintain compatibility, add protocol examples, and keep the open-source releases current. Thank you for your support.",
        "about_skill_intro": "Serial Protocol Assistant Skill reads protocol documents and generates serial_protocol.v1 JSON files that this application can load.",
        "about_skill_download": "Download Skill ZIP",
        "about_skill_open": "Open Skill project and guide",
        "about_skill_steps": "1. Download the Skill ZIP.\n\n2. Codex: run .\\install.ps1 -Target codex\n   Claude Code: run .\\install.ps1 -Target claude\n   WorkBuddy / Harness: choose the matching target from the repository guide.\n\n3. Doubao: open Create Skill > Upload Skill, then directly upload the Skill ZIP containing SKILL.md.\n\n4. Example prompt:\nUse the serial-protocol-assistant Skill, emit one-language JSON, run validation, and explain the purpose and calculation of every transmitted and received field.",
        "about_link_error_title": "Could not open link",
        "about_link_error_message": "The default browser could not open:\n{url}",
    },
}

UI_TEXT.update(EXTRA_UI_TEXT)


def ui_text(language: str, key: str, **values: Any) -> Any:
    text = UI_TEXT.get(language, UI_TEXT["en"]).get(key, UI_TEXT["en"][key])
    return text.format(**values) if isinstance(text, str) and values else text


class TrafficLogModel(QAbstractTableModel):
    def __init__(self, entries: list[dict[str, Any]], headers: list[str]) -> None:
        super().__init__()
        self.entries = entries
        self.headers = headers
        self.visible_entries: list[dict[str, Any]] = list(entries)
        self.hide_heartbeat = False
        self.hide_status = False

    def _hidden(self, entry: dict[str, Any]) -> bool:
        if self.hide_heartbeat and entry.get("is_heartbeat"):
            return True
        if self.hide_status and entry.get("is_status"):
            return True
        return False

    def set_filter(self, hide_heartbeat: bool, hide_status: bool) -> None:
        self.hide_heartbeat = hide_heartbeat
        self.hide_status = hide_status
        self.beginResetModel()
        self.visible_entries = [e for e in self.entries if not self._hidden(e)]
        self.endResetModel()

    def rowCount(self, parent: QModelIndex = QModelIndex()) -> int:
        return 0 if parent.isValid() else len(self.visible_entries)

    def columnCount(self, parent: QModelIndex = QModelIndex()) -> int:
        return 0 if parent.isValid() else 6

    def data(self, index: QModelIndex, role: int = Qt.ItemDataRole.DisplayRole) -> Any:
        if not index.isValid() or not 0 <= index.row() < len(self.visible_entries):
            return None
        values = self.visible_entries[index.row()]["display_values"]
        if role in (Qt.ItemDataRole.DisplayRole, Qt.ItemDataRole.ToolTipRole):
            return values[index.column()] if index.column() < len(values) else ""
        if role == Qt.ItemDataRole.ForegroundRole and index.column() == 1:
            return direction_color(values[1])
        if role == Qt.ItemDataRole.ForegroundRole and index.column() == 5:
            text = values[5] if len(values) > 5 else ""
            if text.startswith("✗"):
                return "#ff6b6b"
            if text.startswith("✓"):
                return "#6dd58c"
        return None

    def headerData(
        self,
        section: int,
        orientation: Qt.Orientation,
        role: int = Qt.ItemDataRole.DisplayRole,
    ) -> Any:
        if role == Qt.ItemDataRole.DisplayRole and orientation == Qt.Orientation.Horizontal:
            return self.headers[section] if 0 <= section < len(self.headers) else ""
        return super().headerData(section, orientation, role)

    def set_headers(self, headers: list[str]) -> None:
        self.headers = headers
        self.headerDataChanged.emit(Qt.Orientation.Horizontal, 0, self.columnCount() - 1)

    def refresh_colors(self) -> None:
        if self.visible_entries:
            self.dataChanged.emit(
                self.index(0, 1), self.index(len(self.visible_entries) - 1, 5), [Qt.ItemDataRole.ForegroundRole]
            )

    def append_entry(self, entry: dict[str, Any]) -> None:
        if len(self.entries) >= MAX_TRAFFIC_ROWS:
            remove_count = min(TRAFFIC_TRIM_ROWS, len(self.entries))
            self.beginResetModel()
            del self.entries[:remove_count]
            self.visible_entries = [e for e in self.entries if not self._hidden(e)]
            self.endResetModel()
        self.entries.append(entry)
        if self._hidden(entry):
            return
        row = len(self.visible_entries)
        self.beginInsertRows(QModelIndex(), row, row)
        self.visible_entries.append(entry)
        self.endInsertRows()

    def clear(self) -> None:
        if not self.entries:
            return
        self.beginResetModel()
        self.entries.clear()
        self.visible_entries.clear()
        self.endResetModel()


class TrafficTableView(QTableView):
    def rowCount(self) -> int:
        model = self.model()
        return model.rowCount() if model is not None else 0

    def currentRow(self) -> int:
        return self.currentIndex().row()


class AboutDialog(QDialog):
    def __init__(self, language: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.language = language
        self.release_url = ""
        self.network = QNetworkAccessManager(self)
        self.setWindowTitle(self._t("about_title"))
        self.setMinimumSize(680, 620)
        self.resize(760, 700)
        self._build_ui()

    def _t(self, key: str, **values: Any) -> Any:
        return ui_text(self.language, key, **values)

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 14)
        layout.setSpacing(10)

        tabs = QTabWidget()
        tabs.addTab(self._build_about_page(), self._t("about_tab_about"))
        tabs.addTab(self._build_skill_page(), self._t("about_tab_skill"))
        tabs.addTab(self._build_support_page(), self._t("about_tab_support"))
        layout.addWidget(tabs, 1)

        close_row = QHBoxLayout()
        close_button = QPushButton(self._t("about_close"))
        close_button.clicked.connect(self.accept)
        close_row.addStretch(1)
        close_row.addWidget(close_button)
        layout.addLayout(close_row)

    def _build_about_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(26, 24, 26, 20)
        layout.setSpacing(10)

        logo = QLabel()
        logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        pixmap = QPixmap(str(LOGO_PATH))
        if not pixmap.isNull():
            logo.setPixmap(
                pixmap.scaled(
                    96,
                    96,
                    Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation,
                )
            )
        layout.addWidget(logo)

        name = QLabel(self._t("about_app"))
        name.setObjectName("aboutName")
        name.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(name)
        version = QLabel(self._t("about_version", version=APP_VERSION))
        version.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(version)
        author = QLabel(self._t("about_author", author=AUTHOR))
        author.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(author)

        links = QLabel(
            f'<a href="{PROJECT_URL}">{self._t("about_project")}</a>'
            f' &nbsp;·&nbsp; <a href="{SKILL_PROJECT_URL}">{self._t("about_skill")}</a>'
        )
        links.setObjectName("projectLinks")
        links.setAlignment(Qt.AlignmentFlag.AlignCenter)
        links.setOpenExternalLinks(False)
        links.linkActivated.connect(self._open_url)
        links.setWordWrap(True)
        layout.addWidget(links)
        layout.addStretch(1)

        self.update_status = QLabel()
        self.update_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.update_status.setWordWrap(True)
        layout.addWidget(self.update_status)
        update_row = QHBoxLayout()
        self.update_button = QPushButton(self._t("about_check_update"))
        self.update_button.clicked.connect(self._update_button_clicked)
        update_row.addStretch(1)
        update_row.addWidget(self.update_button)
        update_row.addStretch(1)
        layout.addLayout(update_row)
        return page

    def _build_skill_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(24, 22, 24, 20)
        layout.setSpacing(12)

        intro = QLabel(self._t("about_skill_intro"))
        intro.setWordWrap(True)
        layout.addWidget(intro)
        actions = QHBoxLayout()
        download_button = QPushButton(self._t("about_skill_download"))
        download_button.setObjectName("skillDownloadButton")
        download_button.clicked.connect(lambda _checked=False: self._open_url(SKILL_DOWNLOAD_URL))
        open_button = QPushButton(self._t("about_skill_open"))
        open_button.setObjectName("skillGuideButton")
        open_button.clicked.connect(lambda _checked=False: self._open_url(SKILL_PROJECT_URL))
        actions.addWidget(download_button)
        actions.addWidget(open_button)
        actions.addStretch(1)
        layout.addLayout(actions)

        guide = QPlainTextEdit()
        guide.setReadOnly(True)
        guide.setPlainText(self._t("about_skill_steps"))
        guide.setFont(QFont("Consolas", 10))
        layout.addWidget(guide, 1)
        return page

    def _open_url(self, url: str) -> None:
        if not open_external_url(url):
            QMessageBox.warning(
                self,
                self._t("about_link_error_title"),
                self._t("about_link_error_message", url=url),
            )

    def _build_support_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(22, 20, 22, 20)
        layout.setSpacing(14)

        message = QLabel(self._t("about_support_message"))
        message.setWordWrap(True)
        message.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(message)

        codes = QHBoxLayout()
        codes.setSpacing(20)
        codes.addWidget(self._donation_column(ASSETS_DIR / "donate-alipay.jpg", self._t("about_alipay")), 1)
        codes.addWidget(self._donation_column(ASSETS_DIR / "donate-wechat.png", self._t("about_wechat")), 1)
        codes.addWidget(self._donation_column(ASSETS_DIR / "donate-kofi.png", "Ko-fi"), 1)
        layout.addLayout(codes, 1)
        return page

    def _donation_column(self, path: Path, title: str) -> QWidget:
        column = QWidget()
        layout = QVBoxLayout(column)
        layout.setContentsMargins(0, 0, 0, 0)
        heading = QLabel(title)
        heading.setObjectName("sectionTitle")
        heading.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(heading)
        layout.addWidget(self._qr_label(path), 1)
        return column

    def _qr_label(self, path: Path) -> QLabel:
        label = QLabel()
        label.setObjectName(f"qr_{path.stem}")
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        pixmap = QPixmap(str(path))
        if not pixmap.isNull():
            label.setPixmap(
                pixmap.scaled(
                    210,
                    210,
                    Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation,
                )
            )
        return label

    def _update_button_clicked(self) -> None:
        if self.release_url:
            self._open_url(self.release_url)
            return
        self.release_url = ""
        self.update_button.setEnabled(False)
        self.update_status.setText(self._t("about_checking"))
        request = QNetworkRequest(QUrl(LATEST_RELEASE_API))
        request.setRawHeader(b"Accept", b"application/vnd.github+json")
        request.setRawHeader(b"User-Agent", b"SerialProtocolAssistant-update-check")
        reply = self.network.get(request)
        reply.finished.connect(lambda reply=reply: self._handle_update_reply(reply))

    def _handle_update_reply(self, reply: QNetworkReply) -> None:
        self.update_button.setEnabled(True)
        try:
            if reply.error() != QNetworkReply.NetworkError.NoError:
                raise ValueError(reply.errorString())
            payload = json.loads(bytes(reply.readAll()).decode("utf-8"))
            tag = str(payload.get("tag_name", "")).strip()
            release_url = str(payload.get("html_url", "")).strip()
            if not tag:
                raise ValueError("GitHub response did not contain a release tag")
            if version_key(tag) > version_key(APP_VERSION):
                if not release_url.startswith(PROJECT_URL + "/releases/"):
                    raise ValueError("GitHub response contained an unexpected release URL")
                self.release_url = release_url
                self.update_status.setText(self._t("about_update_available", version=tag))
                self.update_button.setText(self._t("about_open_release"))
            else:
                self.update_status.setText(self._t("about_latest"))
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
            self.update_status.setText(self._t("about_update_error", error=exc))
        finally:
            reply.deleteLater()


class VariableInputDialog(QDialog):
    def __init__(
        self,
        frame: dict[str, Any],
        command_name: str,
        language: str,
        previous: dict[str, Any] | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.frame = frame
        self.language = language
        self.widgets: dict[str, QWidget] = {}
        self.numeric_specs: dict[str, dict[str, Any]] = {}
        defaults = default_variable_values(frame)
        defaults.update(previous or {})
        self.setWindowTitle(ui_text(language, "variable_title", command=command_name))
        self.setMinimumWidth(470)

        root = QVBoxLayout(self)
        form = QFormLayout()
        for variable in frame.get("variables", []):
            name = variable["name"]
            label = localized_value(variable, "label", language, name)
            unit = variable.get("unit", "")
            if unit:
                label = f"{label} ({unit})"
            choices = variable.get("choices")
            if isinstance(choices, dict) and choices:
                widget: QWidget = QComboBox()
                for raw_value, text_value in choices.items():
                    try:
                        value: Any = int(raw_value, 0)
                    except (TypeError, ValueError):
                        try:
                            value = float(raw_value)
                        except (TypeError, ValueError):
                            value = raw_value
                    widget.addItem(str(text_value), value)
                index = widget.findData(defaults.get(name))
                widget.setCurrentIndex(max(0, index))
            elif variable.get("type", "integer") == "number":
                decimals = int(variable.get("decimals", 3))
                minimum = float(variable.get("min", -1_000_000_000))
                maximum = float(variable.get("max", 1_000_000_000))
                step = float(variable.get("step", 10 ** -decimals))
                widget = QLineEdit()
                validator = QDoubleValidator(minimum, maximum, decimals, widget)
                validator.setNotation(QDoubleValidator.Notation.StandardNotation)
                widget.setValidator(validator)
                widget.setText(f"{float(defaults.get(name, 0)):.{decimals}f}")
                self.numeric_specs[name] = {
                    "kind": "number",
                    "min": minimum,
                    "max": maximum,
                    "step": step,
                    "decimals": decimals,
                }
            else:
                widget = QLineEdit()
                minimum = max(-2_147_483_648, int(variable.get("min", -2_147_483_648)))
                maximum = min(2_147_483_647, int(variable.get("max", 2_147_483_647)))
                step = max(1, int(variable.get("step", 1)))
                widget.setValidator(QIntValidator(minimum, maximum, widget))
                widget.setText(str(int(defaults.get(name, 0))))
                self.numeric_specs[name] = {
                    "kind": "integer",
                    "min": minimum,
                    "max": maximum,
                    "step": step,
                }
            if name in self.numeric_specs:
                colors = theme_colors()
                widget.setMinimumWidth(180)
                widget.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
                widget.setStyleSheet(
                    "QLineEdit { "
                    f"color: {colors['text']}; background: {colors['base']}; "
                    f"selection-background-color: {colors['selection']}; "
                    f"selection-color: {colors['selection_text']}; "
                    "}"
                )
            purpose = localized_value(variable, "purpose", language, localized_value(variable, "description", language))
            formulae = [
                field.get("formula", "")
                for field in frame.get("encode", [])
                if isinstance(field, dict) and name in str(field.get("formula", ""))
            ]
            tooltip = purpose
            if formulae:
                formula_label = ui_text(language, "formula")
                tooltip = f"{tooltip}\n{formula_label}: {', '.join(formulae)}".strip()
            widget.setToolTip(tooltip)
            if name in self.numeric_specs:
                editor = QWidget()
                editor_layout = QHBoxLayout(editor)
                editor_layout.setContentsMargins(0, 0, 0, 0)
                editor_layout.setSpacing(6)
                decrease = QToolButton()
                decrease.setText("−")
                decrease.setFixedSize(30, 30)
                decrease.setObjectName(f"decrease_{name}")
                decrease.setToolTip(ui_text(language, "variable_decrease", label=label))
                decrease.clicked.connect(lambda _checked=False, field=name: self._step_numeric(field, -1))
                increase = QToolButton()
                increase.setText("+")
                increase.setFixedSize(30, 30)
                increase.setObjectName(f"increase_{name}")
                increase.setToolTip(ui_text(language, "variable_increase", label=label))
                increase.clicked.connect(lambda _checked=False, field=name: self._step_numeric(field, 1))
                editor_layout.addWidget(decrease)
                editor_layout.addWidget(widget, 1)
                editor_layout.addWidget(increase)
                form.addRow(label, editor)
            else:
                form.addRow(label, widget)
            self.widgets[name] = widget
        root.addLayout(form)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.button(QDialogButtonBox.StandardButton.Ok).setText(ui_text(language, "variable_ok"))
        buttons.button(QDialogButtonBox.StandardButton.Cancel).setText(ui_text(language, "variable_cancel"))
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def values(self) -> dict[str, Any]:
        values: dict[str, Any] = {}
        for name, widget in self.widgets.items():
            if isinstance(widget, QComboBox):
                values[name] = widget.currentData()
            elif name in self.numeric_specs:
                text = widget.text().strip()
                spec = self.numeric_specs[name]
                if spec["kind"] == "integer":
                    values[name] = int(text or 0)
                else:
                    values[name] = float(text or 0)
        return values

    def _step_numeric(self, name: str, direction: int) -> None:
        widget = self.widgets[name]
        spec = self.numeric_specs[name]
        try:
            current = float(widget.text().strip() or 0)
        except ValueError:
            current = 0.0
        new_value = current + direction * float(spec["step"])
        new_value = max(float(spec["min"]), min(float(spec["max"]), new_value))
        if spec["kind"] == "integer":
            widget.setText(str(int(round(new_value))))
        else:
            widget.setText(f"{new_value:.{int(spec['decimals'])}f}")


class VirtualPortDialog(QDialog):
    def __init__(self, language: str, refresh_callback: Any, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.language = language
        self.refresh_callback = refresh_callback
        self.setWindowTitle(ui_text(language, "vp_title"))
        self.resize(700, 500)
        self.setMinimumSize(620, 430)
        self.pending_ports: tuple[str, str] | None = None
        self.pending_checks = 0
        self._build_ui()
        self._refresh_driver_state()

    def _t(self, key: str, **values: Any) -> Any:
        return ui_text(self.language, key, **values)

    def _port_stepper(self, widget: QSpinBox, name: str) -> QWidget:
        widget.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        editor = QWidget()
        layout = QHBoxLayout(editor)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        decrease = QToolButton()
        decrease.setObjectName(f"decrease_{name}")
        decrease.setText("−")
        decrease.setFixedSize(30, 30)
        decrease.setToolTip(self._t("vp_port_decrease"))
        decrease.clicked.connect(widget.stepDown)
        increase = QToolButton()
        increase.setObjectName(f"increase_{name}")
        increase.setText("+")
        increase.setFixedSize(30, 30)
        increase.setToolTip(self._t("vp_port_increase"))
        increase.clicked.connect(widget.stepUp)
        layout.addWidget(decrease)
        layout.addWidget(widget, 1)
        layout.addWidget(increase)
        return editor

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        intro = QLabel(self._t("vp_intro"))
        intro.setWordWrap(True)
        layout.addWidget(intro)

        download_link = QLabel(f'<a href="{COM0COM_DOWNLOAD_URL}">{self._t("vp_download")}</a>')
        download_link.setOpenExternalLinks(False)
        download_link.linkActivated.connect(open_external_url)
        layout.addWidget(download_link)

        grid = QGridLayout()
        self.setupc_edit = QLineEdit()
        self.setupc_edit.setPlaceholderText(r"C:\Program Files\com0com\setupc.exe")
        browse_button = QPushButton(self._t("vp_browse"))
        browse_button.clicked.connect(self._browse_setupc)
        grid.addWidget(QLabel(self._t("vp_driver")), 0, 0)
        grid.addWidget(self.setupc_edit, 0, 1, 1, 3)
        grid.addWidget(browse_button, 0, 4)

        self.port_a_spin = QSpinBox()
        self.port_a_spin.setRange(1, 256)
        self.port_a_spin.setValue(10)
        self.port_a_spin.setPrefix("COM")
        self.port_b_spin = QSpinBox()
        self.port_b_spin.setRange(1, 256)
        self.port_b_spin.setValue(11)
        self.port_b_spin.setPrefix("COM")
        grid.addWidget(QLabel(self._t("vp_port_a")), 1, 0)
        grid.addWidget(self._port_stepper(self.port_a_spin, "port_a"), 1, 1)
        grid.addWidget(QLabel("↔"), 1, 2, alignment=Qt.AlignmentFlag.AlignCenter)
        grid.addWidget(QLabel(self._t("vp_port_b")), 1, 3)
        grid.addWidget(self._port_stepper(self.port_b_spin, "port_b"), 1, 4)
        layout.addLayout(grid)

        self.driver_status = QLabel()
        self.driver_status.setWordWrap(True)
        layout.addWidget(self.driver_status)
        layout.addWidget(QLabel(self._t("vp_existing")))
        self.pair_output = QPlainTextEdit()
        self.pair_output.setReadOnly(True)
        self.pair_output.setPlaceholderText(self._t("vp_no_output"))
        layout.addWidget(self.pair_output, 1)

        buttons = QHBoxLayout()
        self.create_button = QPushButton(self._t("vp_create"))
        self.create_button.setObjectName("primaryButton")
        self.create_button.clicked.connect(self._create_pair)
        refresh_button = QPushButton(self._t("vp_refresh"))
        refresh_button.clicked.connect(self._refresh_driver_state)
        close_button = QPushButton(self._t("vp_close"))
        close_button.clicked.connect(self.accept)
        buttons.addWidget(self.create_button)
        buttons.addWidget(refresh_button)
        buttons.addStretch(1)
        buttons.addWidget(close_button)
        layout.addLayout(buttons)

    def _selected_setupc(self) -> Path | None:
        value = self.setupc_edit.text().strip()
        return find_setupc(value or None)

    def _browse_setupc(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            self._t("vp_select_title"),
            self.setupc_edit.text().strip(),
            self._t("vp_executable_filter"),
        )
        if path:
            self.setupc_edit.setText(path)
            self._refresh_driver_state()

    def _refresh_driver_state(self) -> None:
        setupc = self._selected_setupc()
        problems = query_com0com_driver_problems()
        self.create_button.setEnabled(setupc is not None and not problems and self.pending_ports is None)
        if setupc is None:
            self.driver_status.setText(self._t("vp_not_found"))
            set_status(self.driver_status, "warning")
            return
        self.setupc_edit.setText(str(setupc))
        output = ""
        try:
            output = list_virtual_pairs(setupc)
        except VirtualPortError as exc:
            output = str(exc)
        if problems:
            unsigned = any(problem.code == 52 or problem.symbol == "CM_PROB_UNSIGNED_DRIVER" for problem in problems)
            codes = ", ".join(sorted({str(problem.code or problem.symbol or "?") for problem in problems}))
            message = self._t("vp_driver_unsigned", count=len(problems)) if unsigned else self._t(
                "vp_driver_problem", count=len(problems), codes=codes
            )
            details = "\n".join(
                f"{problem.instance_id}: {problem.code or '?'} {problem.symbol}".rstrip() for problem in problems
            )
            self.driver_status.setText(message)
            set_status(self.driver_status, "error")
            self.pair_output.setPlainText(f"{details}\n\n{output}".strip())
            self.refresh_callback()
            return
        unassigned = count_unassigned_ports(output)
        if unassigned:
            self.create_button.setEnabled(False)
            self.driver_status.setText(self._t("vp_unassigned", count=unassigned))
            set_status(self.driver_status, "warning")
            self.pair_output.setPlainText(output)
            self.refresh_callback()
            return
        wrong_class = sorted(non_ports_class_names(output))
        if wrong_class:
            self.driver_status.setText(self._t("vp_wrong_class", ports=", ".join(wrong_class)))
            set_status(self.driver_status, "warning")
            self.pair_output.setPlainText(output)
            self.refresh_callback()
            return
        self.driver_status.setText(self._t("vp_found", path=setupc))
        set_status(self.driver_status, "success")
        self.pair_output.setPlainText(output)
        self.refresh_callback()

    def _create_pair(self) -> None:
        setupc = self._selected_setupc()
        if setupc is None:
            QMessageBox.warning(self, self._t("vp_driver_missing_title"), self._t("vp_driver_missing_message"))
            return
        problems = query_com0com_driver_problems()
        if problems:
            self._refresh_driver_state()
            QMessageBox.critical(self, self._t("vp_error_title"), self.driver_status.text())
            return
        port_a = f"COM{self.port_a_spin.value()}"
        port_b = f"COM{self.port_b_spin.value()}"
        if port_a == port_b:
            QMessageBox.warning(self, self._t("vp_invalid_title"), self._t("vp_same_port"))
            return
        try:
            configured_output = list_virtual_pairs(setupc)
        except VirtualPortError as exc:
            QMessageBox.critical(self, self._t("vp_error_title"), str(exc))
            return
        wrong_class_conflicts = sorted({port_a, port_b} & non_ports_class_names(configured_output))
        if wrong_class_conflicts:
            QMessageBox.warning(
                self,
                self._t("vp_wrong_class_title"),
                self._t("vp_wrong_class", ports=", ".join(wrong_class_conflicts)),
            )
            return
        existing = {port.device.upper() for port in list_ports.comports()}
        conflicts = [port for port in (port_a, port_b) if port in existing]
        if conflicts:
            QMessageBox.warning(
                self,
                self._t("vp_conflict_title"),
                self._t("vp_conflict_message", ports=", ".join(conflicts)),
            )
            return
        answer = QMessageBox.question(
            self,
            self._t("vp_uac_title"),
            self._t("vp_uac_message", port_a=port_a, port_b=port_b),
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        try:
            launch_elevated_install(setupc, port_a, port_b)
        except VirtualPortError as exc:
            QMessageBox.critical(self, self._t("vp_error_title"), str(exc))
            return
        self.pending_ports = (port_a, port_b)
        self.pending_checks = 0
        self.create_button.setEnabled(False)
        self.driver_status.setText(self._t("vp_creating", port_a=port_a, port_b=port_b))
        set_status(self.driver_status, "success")
        QTimer.singleShot(1500, self._verify_created_pair)

    def _verify_created_pair(self) -> None:
        if self.pending_ports is None:
            return
        port_a, port_b = self.pending_ports
        self.pending_checks += 1
        problems = query_com0com_driver_problems()
        setupc = self._selected_setupc()
        output = ""
        if setupc is not None:
            try:
                output = list_virtual_pairs(setupc)
            except VirtualPortError as exc:
                output = str(exc)
        available = [port.device for port in list_ports.comports()]
        if not problems and virtual_ports_ready(port_a, port_b, available, output):
            self.pending_ports = None
            self._refresh_driver_state()
            QMessageBox.information(
                self,
                self._t("vp_created_title"),
                self._t("vp_created_message", port_a=port_a, port_b=port_b),
            )
            return
        if problems or self.pending_checks >= 20:
            self.pending_ports = None
            self._refresh_driver_state()
            message = self.driver_status.text() if problems else self._t(
                "vp_verify_failed", port_a=port_a, port_b=port_b
            )
            QMessageBox.critical(self, self._t("vp_error_title"), message)
            return
        QTimer.singleShot(1500, self._verify_created_pair)


def release_language() -> str:
    try:
        config = json.loads((ROOT / "release-defaults.json").read_text(encoding="utf-8-sig"))
        language = config.get("language")
        return language if language in ("zh", "en") else "zh"
    except (OSError, ValueError, AttributeError):
        return "zh"


class SerialConsole(QMainWindow):
    def __init__(self, settings: QSettings | None = None, default_language: str | None = None) -> None:
        super().__init__()
        self.settings = settings if settings is not None else QSettings("10walnut", "SerialProtocolAssistant")
        self.dark_theme = self.settings.value("appearance/theme", "dark") != "light"
        self.protocol: dict[str, Any] | None = None
        self.protocol_path: Path | None = None
        self.serial_port: serial.SerialBase | None = None
        self.connected = False
        self.last_command: dict[str, Any] | None = None
        self.last_request_bytes: bytes | None = None
        self.log_entries: list[dict[str, Any]] = []
        self.variable_values: dict[str, dict[str, Any]] = {}
        self.reply_timers: dict[str, list[QTimer]] = {}
        self.rx_buffer = bytearray()
        self.pending_rx_frames: deque[bytes] = deque()
        self.diagnostic_streams: dict[int, dict[str, Any]] = {}
        self.latest_diagnostic: dict[str, Any] | None = None
        self.last_rx_at = 0.0
        self.last_traffic_status_at = 0.0
        self.auto_follow_log = True
        self.details_pending = False
        self.edition_language = default_language or release_language()
        if self.edition_language not in ("zh", "en"):
            self.edition_language = "zh"
        self.language_setting_key = f"ui/language/{self.edition_language}"
        preferred = self.settings.value(self.language_setting_key, self.edition_language)
        self.language = preferred if preferred in dict(LANGUAGE_OPTIONS) else self.edition_language
        self.baudrate_user_edited = False
        self.last_valid_baudrate = 9600
        self.next_protocol_sequence = 1
        self.session_log = None
        self.session_log_path: Path | None = None
        self.session_dir: Path | None = None
        self.session_started_at: str | None = None
        self.session_error_reported = False
        self.session_entry_count = 0
        self.session_last_flush_at = 0.0
        self.axis_status: dict[int, dict[str, Any]] = {
            axis: self._empty_axis_status() for axis in range(1, 5)
        }

        self.resize(1380, 840)
        self.setMinimumSize(1050, 680)
        self.setWindowIcon(QIcon(str(LOGO_PATH)))
        self._build_ui()
        self._apply_style()

        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.heartbeat_timer.setInterval(HEARTBEAT_PERIOD_MS)
        self.heartbeat_timer.timeout.connect(self._send_project_heartbeat)

        self._seg_move: dict | None = None
        self.seg_move_timer = QTimer(self)
        self.seg_move_timer.setInterval(300)
        self.seg_move_timer.timeout.connect(self._seg_move_tick)

        self.follow_scroll_timer = QTimer(self)
        self.follow_scroll_timer.setSingleShot(True)
        self.follow_scroll_timer.timeout.connect(self._ensure_latest_visible)

        self.poll_timer = QTimer(self)
        self.poll_timer.setInterval(20)
        self.poll_timer.timeout.connect(self._poll_serial)
        self.poll_timer.start()

        self.axis_status_timer = QTimer(self)
        self.axis_status_timer.setInterval(250)
        self.axis_status_timer.timeout.connect(self._refresh_axis_status_view)
        self.axis_status_timer.start()

        self._refresh_ports()
        self.role_combo.setCurrentIndex(self.role_combo.findData("host"))
        self.transport_combo.setCurrentIndex(self.transport_combo.findData("serial"))
        if PROJECT_PROTOCOL.exists():
            self._load_protocol_file(PROJECT_PROTOCOL)

    def _build_axis_detail_page(self) -> QWidget:
        """轴详情页：实时轴状态表（含每轴全部关键量）+ 诊断快照。"""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(10)
        if hasattr(self, "axis_status_group"):
            layout.addWidget(self.axis_status_group, 3)
        if hasattr(self, "diagnostic_group"):
            layout.addWidget(self.diagnostic_group, 1)

        self.register_group = QGroupBox()
        reg_layout = QVBoxLayout(self.register_group)
        reg_row = QHBoxLayout()
        self.register_axis_combo = QComboBox()
        for axis_no in (1, 2, 3):
            self.register_axis_combo.addItem(self._axis_label(axis_no), axis_no)
        reg_row.addWidget(self.register_axis_combo)
        self.register_read_button = QPushButton()
        self.register_read_button.clicked.connect(self._read_all_registers)
        reg_row.addWidget(self.register_read_button)
        reg_row.addStretch(1)
        reg_layout.addLayout(reg_row)
        self.register_table = QTableWidget(0, 3)
        self.register_table.setHorizontalHeaderLabels(["", "", ""])
        self.register_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.register_table.verticalHeader().setVisible(False)
        self.register_table.setAlternatingRowColors(True)
        reg_header = self.register_table.horizontalHeader()
        reg_header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        reg_header.setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        reg_header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        reg_layout.addWidget(self.register_table, 1)
        layout.addWidget(self.register_group, 2)
        return page

    def _retranslate_axis_detail(self) -> None:
        if not hasattr(self, "axis_detail_labels"):
            return
        field_texts = {
            "position": self._t("detail_position"),
            "angle": self._t("detail_angle"),
            "velocity": self._t("detail_velocity"),
            "current": self._t("detail_current"),
            "temperature": self._t("detail_temperature"),
            "alarm": self._t("detail_alarm"),
            "state": self._t("detail_state"),
            "updated": self._t("detail_updated"),
        }
        for axis in range(1, 4):
            if axis in self.axis_detail_groups:
                self.axis_detail_groups[axis].setTitle(
                    self._t("detail_axis_title", axis=axis)
                )
            labels = self.axis_detail_labels.get(axis, {})
            for key, text in field_texts.items():
                name_label = labels.get("_name_" + key)
                if isinstance(name_label, QLabel):
                    name_label.setText(text)

    def _refresh_axis_detail(self) -> None:
        if not hasattr(self, "axis_detail_labels"):
            return
        for axis in range(1, 4):
            labels = self.axis_detail_labels.get(axis, {})
            status = self.axis_status.get(axis, {})
            angle = self._axis_angle_text(axis, status.get("position"))
            values = {
                "position": "—" if status.get("position") is None else str(status.get("position")),
                "angle": angle,
                "velocity": "—" if status.get("velocity") is None else str(status.get("velocity")),
                "current": "—" if status.get("current") is None else str(status.get("current")),
                "temperature": "—" if status.get("temperature") is None else str(status.get("temperature")),
                "alarm": "—" if status.get("alarm") is None else f"0x{status.get('alarm'):08X}",
                "state": "—" if status.get("state_flags") is None else f"0x{status.get('state_flags'):04X}",
                "updated": status.get("timestamp") or self._t("axis_never"),
            }
            for key, text in values.items():
                label = labels.get(key)
                if isinstance(label, QLabel):
                    label.setText(text)

    def _build_ui(self) -> None:
        central = QWidget(self)
        root = QVBoxLayout(central)
        root.setContentsMargins(14, 14, 14, 10)
        root.setSpacing(10)

        file_row = QHBoxLayout()
        self.protocol_label = QLabel()
        self.protocol_label.setObjectName("protocolTitle")
        self.protocol_label.setWordWrap(True)
        self.protocol_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.load_button = QPushButton()
        self.load_button.clicked.connect(self._choose_protocol)
        self.language_combo = QComboBox()
        self.language_combo.setObjectName("languageCombo")
        self.language_combo.setMinimumWidth(145)
        for code, name in LANGUAGE_OPTIONS:
            self.language_combo.addItem(name, code)
        self.language_combo.setCurrentIndex(self.language_combo.findData(self.language))
        self.language_combo.currentIndexChanged.connect(self._change_language)
        self.about_button = QToolButton()
        self.about_button.setFixedSize(34, 34)
        self.about_button.setIcon(self.style().standardIcon(QStyle.StandardPixmap.SP_MessageBoxInformation))
        self.about_button.clicked.connect(self._show_about)
        self.theme_switch = ThemeSwitch()
        self.theme_switch.setObjectName("themeSwitch")
        self.theme_switch.setChecked(self.dark_theme)
        self.theme_switch.toggled.connect(self._toggle_theme)
        file_row.addWidget(self.protocol_label, 1)
        file_row.addWidget(self.theme_switch)
        file_row.addWidget(self.about_button)
        file_row.addWidget(self.language_combo)
        file_row.addWidget(self.load_button)
        root.addLayout(file_row)

        self.main_tabs = QTabWidget()
        monitor_page = QWidget()
        monitor_layout = QVBoxLayout(monitor_page)
        monitor_layout.setContentsMargins(0, 0, 0, 0)
        monitor_layout.setSpacing(10)

        self.settings_group = QGroupBox()
        settings_layout = QHBoxLayout(self.settings_group)

        left_form = QFormLayout()
        self.role_label = QLabel()
        self.role_combo = QComboBox()
        self.role_combo.addItem("", "host")
        self.role_combo.addItem("", "device")
        self.role_combo.currentIndexChanged.connect(self._sync_role_ui)
        left_form.addRow(self.role_label, self.role_combo)

        self.transport_label = QLabel()
        self.transport_combo = QComboBox()
        self.transport_combo.addItem("", "internal")
        self.transport_combo.addItem("", "serial")
        self.transport_combo.currentIndexChanged.connect(self._sync_transport_ui)
        left_form.addRow(self.transport_label, self.transport_combo)
        settings_layout.addLayout(left_form, 2)

        middle_form = QFormLayout()
        self.endpoint_label = QLabel()
        port_row = QHBoxLayout()
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.port_combo.setPlaceholderText("COM3 or loop://")
        self.refresh_button = QPushButton()
        self.refresh_button.clicked.connect(self._refresh_ports)
        self.virtual_ports_button = QPushButton()
        self.virtual_ports_button.clicked.connect(self._show_virtual_ports)
        port_row.addWidget(self.port_combo, 1)
        port_row.addWidget(self.refresh_button)
        port_row.addWidget(self.virtual_ports_button)
        middle_form.addRow(self.endpoint_label, port_row)

        self.baudrate_label = QLabel()
        self.baudrate_combo = QComboBox()
        self.baudrate_combo.setEditable(True)
        self.baudrate_combo.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.baudrate_combo.addItems([str(value) for value in COMMON_BAUDRATES])
        self.baudrate_combo.setCurrentText("9600")
        baudrate_editor = self.baudrate_combo.lineEdit()
        if baudrate_editor is not None:
            baudrate_editor.setValidator(QIntValidator(50, 4_000_000, self.baudrate_combo))
            baudrate_editor.editingFinished.connect(self._commit_baudrate_edit)
        self.baudrate_combo.activated.connect(self._mark_baudrate_user_edited)
        middle_form.addRow(self.baudrate_label, self.baudrate_combo)
        settings_layout.addLayout(middle_form, 3)

        serial_form = QFormLayout()
        self.bytesize_label = QLabel()
        self.bytesize_combo = QComboBox()
        self.bytesize_combo.addItems(["5", "6", "7", "8"])
        self.bytesize_combo.setCurrentText("8")
        serial_form.addRow(self.bytesize_label, self.bytesize_combo)
        self.parity_label = QLabel()
        self.parity_combo = QComboBox()
        for value in ("N", "E", "O", "M", "S"):
            self.parity_combo.addItem("", value)
        serial_form.addRow(self.parity_label, self.parity_combo)
        self.stopbits_label = QLabel()
        self.stopbits_combo = QComboBox()
        self.stopbits_combo.addItems(["1", "1.5", "2"])
        serial_form.addRow(self.stopbits_label, self.stopbits_combo)
        settings_layout.addLayout(serial_form, 2)

        action_column = QVBoxLayout()
        self.connect_button = QPushButton()
        self.connect_button.setObjectName("primaryButton")
        self.connect_button.clicked.connect(self._toggle_connection)
        self.connection_label = QLabel()
        self.connection_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        action_column.addWidget(self.connect_button)
        action_column.addWidget(self.connection_label)
        self.heartbeat_checkbox = QCheckBox()
        self.heartbeat_checkbox.setChecked(True)
        self.heartbeat_checkbox.toggled.connect(self._update_heartbeat_timer)
        action_column.addWidget(self.heartbeat_checkbox)
        self.heartbeat_period_label = QLabel()
        self.heartbeat_period_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        action_column.addWidget(self.heartbeat_period_label)
        action_column.addStretch(1)
        settings_layout.addLayout(action_column, 1)
        monitor_layout.addWidget(self.settings_group)

        self.axis_status_group = QGroupBox()
        axis_status_layout = QVBoxLayout(self.axis_status_group)
        axis_status_layout.setContentsMargins(8, 8, 8, 8)
        self.axis_status_table = QTableWidget(4, 13)
        self.axis_status_table.setHorizontalHeaderLabels(["", "", "", "", "", "", "", "", "", "", "", "", ""])
        self.axis_status_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.axis_status_table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.axis_status_table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.axis_status_table.setAlternatingRowColors(True)
        self.axis_status_table.verticalHeader().setVisible(False)
        self.axis_status_table.verticalHeader().setDefaultSectionSize(23)
        status_header = self.axis_status_table.horizontalHeader()
        status_header.setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(2, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        status_header.setSectionResizeMode(4, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(5, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(6, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(7, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(8, QHeaderView.ResizeMode.Fixed)
        status_header.setSectionResizeMode(9, QHeaderView.ResizeMode.Fixed)
        for column, width in {
            0: 118,
            1: 104,
            2: 92,
            4: 112,
            5: 86,
            6: 86,
            7: 112,
            8: 102,
            9: 166,
        }.items():
            self.axis_status_table.setColumnWidth(column, width)
        led_row = QHBoxLayout()
        led_row.setContentsMargins(2, 0, 2, 2)
        led_row.setSpacing(6)
        self.status_leds = {}
        self.status_led_captions = {}
        for key in ("link", "watchdog", "fault", "output"):
            dot = QLabel()
            dot.setFixedSize(11, 11)
            self.status_leds[key] = dot
            led_row.addWidget(dot)
            caption = QLabel()
            self.status_led_captions[key] = caption
            led_row.addWidget(caption)
            led_row.addSpacing(16)
        led_row.addStretch(1)
        axis_status_layout.addLayout(led_row)

        axis_status_layout.addWidget(self.axis_status_table)
        self.axis_status_group.setMinimumHeight(168)
        self.axis_status_group.setMaximumHeight(205)

        self.diagnostic_group = QGroupBox()
        diagnostic_layout = QVBoxLayout(self.diagnostic_group)
        diagnostic_layout.setContentsMargins(8, 6, 8, 6)
        diagnostic_header = QHBoxLayout()
        self.diagnostic_status_label = QLabel()
        self.diagnostic_status_label.setWordWrap(True)
        diagnostic_header.addWidget(self.diagnostic_status_label, 1)
        self.diagnostic_export_button = QPushButton()
        self.diagnostic_export_button.clicked.connect(self._export_latest_diagnostic_blob)
        self.diagnostic_export_button.setEnabled(False)
        diagnostic_header.addWidget(self.diagnostic_export_button)
        diagnostic_layout.addLayout(diagnostic_header)
        self.diagnostic_table = QTableWidget(2, 8)
        self.diagnostic_table.setHorizontalHeaderLabels(["", "", "", "", "", "", "", ""])
        self.diagnostic_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.diagnostic_table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.diagnostic_table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.diagnostic_table.verticalHeader().setVisible(False)
        self.diagnostic_table.verticalHeader().setDefaultSectionSize(22)
        diagnostic_table_header = self.diagnostic_table.horizontalHeader()
        for column in range(8):
            diagnostic_table_header.setSectionResizeMode(column, QHeaderView.ResizeMode.Stretch)
        diagnostic_layout.addWidget(self.diagnostic_table)
        self.diagnostic_group.setMinimumHeight(86)
        self.diagnostic_group.setMaximumHeight(116)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.setChildrenCollapsible(False)

        self.command_group = QGroupBox()
        command_layout = QVBoxLayout(self.command_group)
        self.command_table = QTableWidget(0, 6)
        self.command_table.setHorizontalHeaderLabels(["", "", "", "", "", ""])
        self.command_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.command_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.command_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.command_table.setAlternatingRowColors(True)
        self.command_table.verticalHeader().setVisible(False)
        header = self.command_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.ResizeMode.ResizeToContents)
        self.command_table.itemSelectionChanged.connect(self._show_selected_command)
        self.command_table.cellDoubleClicked.connect(lambda _row, _column: self._run_selected_command())
        command_layout.addWidget(self.command_table, 1)

        detail_row = QHBoxLayout()
        self.command_detail = QLineEdit()
        self.command_detail.setReadOnly(True)
        self.command_action_button = QPushButton()
        self.command_action_button.setObjectName("primaryButton")
        self.command_action_button.clicked.connect(self._run_selected_command)
        detail_row.addWidget(self.command_detail, 1)
        detail_row.addWidget(self.command_action_button)
        command_layout.addLayout(detail_row)
        splitter.addWidget(self.command_group)

        self.output_group = QGroupBox()
        output_layout = QVBoxLayout(self.output_group)
        self.log_table = TrafficTableView()
        self.log_model = TrafficLogModel(self.log_entries, ["", "", "", "", "", ""])
        self.log_table.setModel(self.log_model)
        self.log_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.log_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.log_table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.log_table.setAlternatingRowColors(True)
        self.log_table.setWordWrap(False)
        self.log_table.verticalHeader().setVisible(False)
        self.log_table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        self.log_table.verticalHeader().setDefaultSectionSize(24)
        self.log_table.selectionModel().selectionChanged.connect(self._show_selected_log_details)
        self.log_table.verticalScrollBar().rangeChanged.connect(self._follow_log_scroll_range)
        log_header = self.log_table.horizontalHeader()
        log_header.setMinimumSectionSize(80)
        log_header.setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
        log_header.setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        log_header.setSectionResizeMode(2, QHeaderView.ResizeMode.Fixed)
        log_header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        log_header.setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        log_header.setSectionResizeMode(5, QHeaderView.ResizeMode.ResizeToContents)
        self.log_table.setColumnWidth(0, 108)
        self.log_table.setColumnWidth(1, 64)
        self.log_table.setColumnWidth(2, 190)
        output_layout.addWidget(self.log_table, 3)

        decoded_header = QHBoxLayout()
        self.decoded_fields_label = QLabel()
        self.decoded_fields_label.setWordWrap(True)
        self.decoded_fields_label.setMinimumWidth(180)
        decoded_header.addWidget(self.decoded_fields_label)
        decoded_header.addStretch(1)
        self.hide_heartbeat_checkbox = QCheckBox()
        self.hide_heartbeat_checkbox.setChecked(True)
        self.hide_heartbeat_checkbox.toggled.connect(self._toggle_log_filter)
        decoded_header.addWidget(self.hide_heartbeat_checkbox)
        self.hide_status_checkbox = QCheckBox()
        self.hide_status_checkbox.setChecked(True)
        self.hide_status_checkbox.toggled.connect(self._toggle_log_filter)
        decoded_header.addWidget(self.hide_status_checkbox)
        self.follow_latest_checkbox = QCheckBox()
        self.follow_latest_checkbox.setChecked(True)
        self.follow_latest_checkbox.toggled.connect(self._toggle_auto_follow)
        decoded_header.addWidget(self.follow_latest_checkbox)
        self.refresh_details_button = QPushButton()
        self.refresh_details_button.clicked.connect(self._refresh_selected_details)
        decoded_header.addWidget(self.refresh_details_button)
        self.clear_button = QPushButton()
        self.clear_button.clicked.connect(self._clear_output)
        self.export_log_button = QPushButton()
        self.export_log_button.clicked.connect(self._export_visible_logs)
        decoded_header.addWidget(self.clear_button)
        decoded_header.addWidget(self.export_log_button)
        output_layout.addLayout(decoded_header)

        self.decoded_table = QTableWidget(0, 8)
        self.decoded_table.setHorizontalHeaderLabels(["", "", "", "", "", "", "", ""])
        self.decoded_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.decoded_table.verticalHeader().setVisible(False)
        decoded_table_header = self.decoded_table.horizontalHeader()
        decoded_table_header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(4, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(5, QHeaderView.ResizeMode.ResizeToContents)
        decoded_table_header.setSectionResizeMode(6, QHeaderView.ResizeMode.Stretch)
        decoded_table_header.setSectionResizeMode(7, QHeaderView.ResizeMode.ResizeToContents)
        output_layout.addWidget(self.decoded_table, 2)
        splitter.addWidget(self.output_group)
        splitter.setSizes([760, 620])
        monitor_layout.addWidget(splitter, 1)

        self.main_tabs.addTab(monitor_page, self._t("tab_monitor"))
        self.main_tabs.addTab(self._build_axis_detail_page(), self._t("tab_axis_detail"))
        root.addWidget(self.main_tabs, 1)

        self.setCentralWidget(central)
        self.setStatusBar(QStatusBar(self))
        self._retranslate_ui()
        self._sync_transport_ui()
        self._sync_role_ui()

    def _t(self, key: str, **values: Any) -> Any:
        return ui_text(self.language, key, **values)

    def _axis_label(self, axis: int) -> str:
        """轴的显示名（中英随界面语言切换）。"""
        table = AXIS_LABELS.get(self.language) or AXIS_LABELS["zh"]
        return table.get(int(axis), str(axis))

    def _refresh_diagnostic_view(self) -> None:
        if not hasattr(self, "diagnostic_table"):
            return
        self.diagnostic_table.setUpdatesEnabled(False)
        try:
            self.diagnostic_table.clearContents()
            if self.latest_diagnostic is None:
                self.diagnostic_status_label.setText(self._t("diagnostic_no_data"))
                self.diagnostic_export_button.setEnabled(False)
                return

            diagnostic = self.latest_diagnostic
            self.diagnostic_status_label.setText(
                self._t(
                    "diagnostic_received",
                    stream=diagnostic["stream_id"],
                    fragments=diagnostic["fragment_count"],
                )
            )
            self.diagnostic_export_button.setEnabled(True)
            axes = diagnostic["decoded"]["axes"]
            axis_text = []
            for axis in axes[:3]:
                values = []
                if axis["position"] is not None:
                    values.append(f"P={axis['position']}")
                if axis["velocity"] is not None:
                    values.append(f"V={axis['velocity']}")
                if axis["alarm_code"] is not None:
                    values.append(f"A={axis['alarm_code']}")
                axis_text.append(f"A{axis['axis']} " + (" ".join(values) if values else "--"))
            dc = axes[3]
            dc_values = []
            if dc["target_rpm"] is not None:
                dc_values.append("旧目标槽位（当前 PWM 后端无效）")
            if dc["voltage_mV"] is not None:
                dc_values.append(f"U={dc['voltage_mV']}mV")
            if dc["fault_code"] is not None:
                dc_values.append(f"F={dc['fault_code']}")
            axis_text.append("A4 " + (" ".join(dc_values) if dc_values else "--"))
            clear_flags = "".join(
                name
                for name, enabled in (
                    ("U", diagnostic["decoded"]["clear_unconfirmed"]),
                    ("C", diagnostic["decoded"]["clear_confirmed"]),
                    ("R", diagnostic["decoded"]["clear_requested"]),
                )
                if enabled
            ) or "--"
            values = [
                f"Stream {diagnostic['stream_id']}",
                f"Schema {diagnostic['decoded']['schema_version']}",
                f"Length {diagnostic['decoded']['total_length']}",
                f"CRC32 {diagnostic['decoded']['crc32']:08X}",
                f"Seq {diagnostic['decoded']['state_sequence']}",
                f"Axes {diagnostic['decoded']['axis_count']}",
                f"Motion {diagnostic['decoded']['motion_count']}",
                f"Events {diagnostic['decoded']['event_count']}",
                *axis_text,
                f"AuxIn {diagnostic['decoded']['aux_input_bits']:08X}",
                f"AuxOut {diagnostic['decoded']['aux_output_bits']:08X}",
                f"AuxFault {diagnostic['decoded']['aux_fault_bits']:08X}",
                f"Clear {clear_flags}",
            ]
            for index, value in enumerate(values):
                row, column = divmod(index, 8)
                item = QTableWidgetItem(value)
                item.setToolTip(value)
                self.diagnostic_table.setItem(row, column, item)
        finally:
            self.diagnostic_table.setUpdatesEnabled(True)

    def _empty_axis_status(self) -> dict[str, Any]:
        return {
            "last_seen": 0.0,
            "timestamp": None,
            "result": None,
            "data_valid": None,
            "state_valid": None,
            "state_flags": None,
            "position": None,
            "encoder_position": None,
            "velocity": None,
            "current": None,
            "temperature": None,
            "alarm": None,
            "target_rpm": None,
            "voltage_mV": None,
            "fault_code": None,
        }

    @staticmethod
    def _status_int(data: bytes, offset: int, length: int, signed: bool = False) -> int:
        return int.from_bytes(data[offset : offset + length], "little", signed=signed)

    def _decode_live_status_frame(
        self, data: bytes, frame_spec: dict[str, Any] | None
    ) -> tuple[int, dict[str, Any]] | None:
        if len(data) < 10 or data[:2] != b"\xA5\x5A":
            return None
        frame_type = data[3]
        axis = data[7]
        payload_length = self._status_int(data, 8, 2)
        frame_id = frame_spec.get("id") if isinstance(frame_spec, dict) else None
        is_status_frame = frame_id in {"status_0x82", "status_0x82_axis4"}
        is_status_query_response = frame_type == 0x81 and data[6] == 0x40
        if not is_status_frame and not is_status_query_response:
            return None
        if frame_type not in (0x81, 0x82) or axis not in (1, 2, 3, 4):
            return None
        if axis == 4 and frame_type == 0x81 and payload_length == 2:
            result = self._status_int(data, 10, 2)
            if result == 0 or len(data) < 12:
                return None
            return axis, {
                "result": result, "data_valid": 0, "state_valid": 0,
                "state_flags": 0, "voltage_mV": None, "fault_code": None,
                "output_mode": None, "applied_duty_permille": None,
            }
        expected_payload = 28 if axis == 4 else 40
        if payload_length != expected_payload or len(data) < 10 + expected_payload:
            return None

        status = {
            "result": self._status_int(data, 10, 2),
            "data_valid": self._status_int(data, 12, 2),
            "state_valid": self._status_int(data, 14, 2),
            "state_flags": self._status_int(data, 16, 2),
        }
        if axis == 4:
            status.update(
                voltage_mV=self._status_int(data, 26, 4),
                fault_code=self._status_int(data, 30, 4),
                output_mode=self._status_int(data, 34, 1),
                applied_duty_permille=self._status_int(data, 35, 2),
            )
        else:
            status.update(
                position=self._status_int(data, 22, 8, signed=True),
                encoder_position=self._status_int(data, 30, 8, signed=True),
                velocity=self._status_int(data, 38, 4, signed=True),
                current=self._status_int(data, 42, 4, signed=True),
                temperature=self._status_int(data, 46, 4, signed=True),
                alarm=self._status_int(data, 18, 4),
            )
        return axis, status

    def _update_live_axis_status(self, data: bytes, frame_spec: dict[str, Any] | None) -> None:
        decoded = self._decode_live_status_frame(data, frame_spec)
        if decoded is None:
            return
        axis, status = decoded
        status["last_seen"] = time.monotonic()
        status["timestamp"] = time.strftime("%H:%M:%S")
        self.axis_status[axis] = status
        self._refresh_axis_status_view()

    def _axis_state_text(self, status: dict[str, Any]) -> str:
        result = status.get("result")
        flags = status.get("state_flags") or 0
        if result not in (None, 0) or flags & 0x08:
            return self._t("axis_fault")
        if flags & 0x02:
            return self._t("axis_running")
        if flags & 0x01:
            return self._t("axis_enabled")
        return self._t("axis_online")

    def _axis_angle_text(self, axis: int, position) -> str:
        if position is None:
            return self._t("axis_na")
        ratio = AXIS_DEGREES_PER_COUNT.get(axis)
        if ratio is None:
            return self._t("axis_na")
        return f"{float(position) * ratio:.2f}°"

    def _refresh_axis_status_view(self) -> None:
        if not hasattr(self, "axis_status_table"):
            return
        now = time.monotonic()
        for row, axis in enumerate(range(1, 5)):
            status = self.axis_status[axis]
            last_seen = float(status.get("last_seen") or 0.0)
            has_data = last_seen > 0.0
            timed_out = has_data and now - last_seen > 1.5
            if not has_data:
                link_state = self._t("axis_no_data")
                state_color = "#9aa4b2"
                result_text = self._t("axis_na")
            else:
                link_state = self._t("axis_timeout") if timed_out else self._axis_state_text(status)
                state_color = "#ffb86b" if timed_out else ("#ff6b6b" if link_state == self._t("axis_fault") else "#6dd58c")
                result = int(status.get("result") or 0)
                result_text = self._t("axis_ok") if result == 0 else self._t("axis_error", code=result)

            if axis == 4:
                mode_names = ({0: "滑行", 1: "正转", 2: "反转", 3: "刹车"}
                              if self.language == "zh"
                              else {0: "COAST", 1: "FORWARD", 2: "REVERSE", 3: "BRAKE"})
                mode = mode_names.get(status.get("output_mode"))
                duty = status.get("applied_duty_permille")
                position = self._t("axis_na") if mode is None else f"{mode} / {duty / 10:.1f}%"
                speed = self._t("axis_na") if status.get("voltage_mV") is None else f"{status['voltage_mV']} mV"
                alarm = self._t("axis_na") if status.get("fault_code") is None else f"0x{status['fault_code']:08X}"
                current = self._t("axis_na")
                temperature = self._t("axis_na")
            else:
                position = self._t("axis_na") if status.get("position") is None else str(status["position"])
                speed = self._t("axis_na") if status.get("velocity") is None else str(status["velocity"])
                current = self._t("axis_na") if status.get("current") is None else str(status["current"])
                temperature = self._t("axis_na") if status.get("temperature") is None else str(status["temperature"])
                alarm = self._t("axis_na") if status.get("alarm") is None else f"0x{status['alarm']:08X}"

            data_valid = status.get("data_valid")
            state_valid = status.get("state_valid")
            valid_text = self._t("axis_na") if data_valid is None else f"D 0x{data_valid:04X} / S 0x{state_valid:04X}"
            updated = status.get("timestamp") or self._t("axis_never")
            angle = self._axis_angle_text(axis, status.get("position"))
            encoder = self._t("axis_na") if status.get("encoder_position") is None else str(status["encoder_position"])
            state_flags = status.get("state_flags")
            state_text = self._t("axis_na") if state_flags is None else f"0x{state_flags:04X}"
            values = [self._axis_label(axis), link_state, result_text, position, encoder, angle, speed, current, temperature, alarm, state_text, valid_text, updated]
            for column, value in enumerate(values):
                item = self.axis_status_table.item(row, column)
                if item is None:
                    item = QTableWidgetItem()
                    self.axis_status_table.setItem(row, column, item)
                item.setText(str(value))
                item.setToolTip(str(value))
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                if column == 1:
                    item.setForeground(QColor(state_color))
                elif column == 2:
                    item.setForeground(QColor("#6dd58c" if has_data and status.get("result") == 0 else state_color))
                else:
                    item.setForeground(QColor("#9aa4b2") if not has_data else QColor("#d6dce5"))
        self._refresh_status_leds()
        self._refresh_axis_detail()

    def _set_led(self, dot: QLabel, color: str) -> None:
        dot.setStyleSheet(
            "QLabel { background-color: %s; border-radius: 5px; }" % color
        )

    def _refresh_status_leds(self) -> None:
        """顶部状态灯：通信 / 看门狗锁存 / 故障 / 出力中。

        看门狗锁存位：轴 1~3 用 MOTOR_STATE 的 0x20，轴 4（直流）用
        DC_MOTOR_STATE_WATCHDOG 的 0x10。故障位两者都是 0x08。
        """
        if not hasattr(self, "status_leds"):
            return
        now = time.monotonic()
        fresh = False
        watchdog = False
        fault = False
        output = False
        for axis in (1, 2, 3, 4):
            st = self.axis_status[axis]
            seen = float(st.get("last_seen") or 0.0)
            if seen > 0.0 and now - seen <= 1.5:
                fresh = True
            flags = int(st.get("state_flags") or 0)
            if flags & (0x10 if axis == 4 else 0x20):
                watchdog = True
            if flags & 0x08 or int(st.get("result") or 0) != 0:
                fault = True
        dc = self.axis_status[4]
        duty = dc.get("applied_duty_permille") or 0
        if dc.get("output_mode") in (1, 2) and duty > 0:
            output = True

        self._set_led(self.status_leds["link"], "#6dd58c" if fresh else "#9aa4b2")
        self._set_led(self.status_leds["watchdog"], "#ff6b6b" if watchdog else "#6dd58c")
        self._set_led(self.status_leds["fault"], "#ff6b6b" if fault else "#6dd58c")
        self._set_led(self.status_leds["output"], "#6dd58c" if output else "#9aa4b2")

    def _change_language(self, index: int) -> None:
        language = self.language_combo.itemData(index)
        if language and language != self.language:
            self.language = language
            self.settings.setValue(self.language_setting_key, language)
            self.settings.sync()
            self._retranslate_ui()

    def _retranslate_ui(self) -> None:
        self.setWindowTitle(
            "PipeRobot F405RGT6 串口验收助手"
            if self.language == "zh"
            else "PipeRobot F405RGT6 Serial Acceptance Assistant"
        )
        self.theme_switch.setText(self._t("dark_theme"))
        self.theme_switch.setToolTip(self._t("theme_tooltip"))
        self.theme_switch.setAccessibleName(self._t("dark_theme"))
        self.theme_switch.updateGeometry()
        self.about_button.setToolTip(self._t("about_tooltip"))
        self.load_button.setText(self._t("load_protocol"))
        self.settings_group.setTitle(self._t("connection"))
        self.role_label.setText(self._t("role"))
        self.role_combo.setItemText(0, self._t("host"))
        self.role_combo.setItemText(1, self._t("device"))
        self.transport_label.setText(self._t("transport"))
        self.transport_combo.setItemText(0, self._t("internal_transport"))
        self.transport_combo.setItemText(1, self._t("serial_transport"))
        self.endpoint_label.setText(self._t("endpoint"))
        self.refresh_button.setText(self._t("refresh"))
        self.virtual_ports_button.setText(self._t("virtual_ports"))
        self.baudrate_label.setText(self._t("baudrate"))
        self.bytesize_label.setText(self._t("data_bits"))
        self.parity_label.setText(self._t("parity"))
        for index, key in enumerate(("parity_none", "parity_even", "parity_odd", "parity_mark", "parity_space")):
            self.parity_combo.setItemText(index, self._t(key))
        self.stopbits_label.setText(self._t("stop_bits"))
        self.heartbeat_checkbox.setText("自动心跳" if self.language == "zh" else "Auto heartbeat")
        self.heartbeat_checkbox.setToolTip(
            "仅上位机真实串口连接时每 100 ms 发送 HEARTBEAT；不产生普通响应。"
            if self.language == "zh"
            else "Send HEARTBEAT every 100 ms only in host serial mode; no normal response is expected."
        )
        self.heartbeat_period_label.setText("100 ms")
        self.axis_status_group.setTitle(self._t("axis_status"))
        self.axis_status_table.setHorizontalHeaderLabels(self._t("axis_status_headers"))
        if hasattr(self, "status_led_captions"):
            for key, zh, en in (
                ("link", "通信", "Link"),
                ("watchdog", "看门狗锁存", "Watchdog"),
                ("fault", "故障", "Fault"),
                ("output", "出力中", "Output"),
            ):
                self.status_led_captions[key].setText(zh if self.language == "zh" else en)
        self.diagnostic_group.setTitle(self._t("diagnostic_summary"))
        self.diagnostic_export_button.setText(self._t("diagnostic_export"))
        self.command_group.setTitle(self._t("commands"))
        self.command_table.setHorizontalHeaderLabels(self._t("command_headers"))
        self.command_detail.setPlaceholderText(self._t("select_command"))
        self.output_group.setTitle(self._t("traffic"))
        self.log_model.set_headers(self._t("log_headers"))
        self.decoded_fields_label.setText(self._t("decoded_fields"))
        self.hide_heartbeat_checkbox.setText(self._t("hide_heartbeat"))
        self.hide_heartbeat_checkbox.setToolTip(self._t("hide_heartbeat_tip"))
        self.hide_status_checkbox.setText(self._t("hide_status"))
        self.hide_status_checkbox.setToolTip(self._t("hide_status_tip"))
        if hasattr(self, "register_group"):
            self.register_group.setTitle(self._t("register_browse"))
            self.register_read_button.setText(self._t("register_read_all"))
            self.register_table.setHorizontalHeaderLabels([
                self._t("register_addr"), self._t("register_name"),
                self._t("register_value")])
        if hasattr(self, "main_tabs"):
            self.main_tabs.setTabText(0, self._t("tab_monitor"))
            self.main_tabs.setTabText(1, self._t("tab_axis_detail"))
        self._retranslate_axis_detail()
        self.follow_latest_checkbox.setText(self._t("follow_latest"))
        self.refresh_details_button.setText(self._t("refresh_details"))
        self.clear_button.setText(self._t("clear"))
        self.export_log_button.setText("导出日志" if self.language == "zh" else "Export log")
        self.decoded_table.setHorizontalHeaderLabels(self._t("decoded_headers"))
        if self.connected:
            self.connect_button.setText(self._t("close"))
            self.connection_label.setText(self._t("opened"))
            endpoint = self._t("internal_name") if self.transport_combo.currentData() == "internal" else self.port_combo.currentText()
            self.statusBar().showMessage(self._t("connected", endpoint=endpoint))
        else:
            self.connect_button.setText(self._t("open"))
            self.connection_label.setText(self._t("closed"))
            if self.protocol:
                self.statusBar().showMessage(self._t("loaded_commands", count=len(self.protocol["commands"])))
            else:
                self.protocol_label.setText(self._t("no_protocol"))
                self.statusBar().showMessage(self._t("ready"))
        if self.protocol:
            selected_row = max(0, self.command_table.currentRow())
            self.protocol_label.setText(
                f"{localized_value(self.protocol, 'name', self.language)}  ·  {self.protocol_path.name if self.protocol_path else ''}"
            )
            self._populate_commands(selected_row)
        self._render_frame_details()
        self._refresh_axis_status_view()
        self._refresh_diagnostic_view()
        self._sync_role_ui()

    def _show_virtual_ports(self) -> None:
        dialog = VirtualPortDialog(self.language, self._refresh_ports, self)
        dialog.exec()
        self._refresh_ports()

    def _show_about(self) -> None:
        AboutDialog(self.language, self).exec()

    def _set_baudrate_value(self, value: int) -> None:
        baudrate = int(value)
        if not 50 <= baudrate <= 4_000_000:
            raise ValueError(self._t("baudrate_invalid"))
        text = str(baudrate)
        if self.baudrate_combo.findText(text) < 0:
            self.baudrate_combo.addItem(text)
        self.baudrate_combo.setCurrentText(text)
        self.last_valid_baudrate = baudrate

    def _current_baudrate(self) -> int:
        text = self.baudrate_combo.currentText().strip()
        if not text.isdigit():
            raise ValueError(self._t("baudrate_invalid"))
        baudrate = int(text)
        if not 50 <= baudrate <= 4_000_000:
            raise ValueError(self._t("baudrate_invalid"))
        return baudrate

    def _apply_baudrate_edit(self) -> None:
        try:
            baudrate = self._current_baudrate()
            self._set_baudrate_value(baudrate)
            if self.serial_port is not None:
                self.serial_port.baudrate = baudrate
        except (ValueError, serial.SerialException) as exc:
            self.baudrate_combo.setCurrentText(str(self.last_valid_baudrate))
            QMessageBox.warning(self, self._t("connection_failed"), str(exc))

    def _mark_baudrate_user_edited(self, *_args: Any) -> None:
        self.baudrate_user_edited = True
        self._apply_baudrate_edit()

    def _commit_baudrate_edit(self) -> None:
        self.baudrate_user_edited = True
        self._apply_baudrate_edit()

    def _apply_style(self) -> None:
        mono = QFont("Consolas")
        mono.setStyleHint(QFont.StyleHint.Monospace)
        self.command_table.setFont(mono)
        self.axis_status_table.setFont(mono)
        self.diagnostic_table.setFont(mono)
        self.log_table.setFont(mono)
        self.decoded_table.setFont(mono)
        apply_theme(QApplication.instance(), self.dark_theme)
        self.log_model.refresh_colors()
        # Recolor existing explanations without decoding again or changing history selection.
        for row in range(self.decoded_table.rowCount()):
            item = self.decoded_table.item(row, 0)
            if item is not None:
                item.setForeground(direction_color(item.text()))

    def _toggle_theme(self, dark: bool) -> None:
        self.dark_theme = dark
        self._apply_style()
        self.settings.setValue("appearance/theme", "dark" if dark else "light")
        self.settings.sync()

    def _choose_protocol(self) -> None:
        start_dir = str(self.protocol_path.parent if self.protocol_path else ROOT)
        path, _ = QFileDialog.getOpenFileName(
            self,
            self._t("load_dialog_title"),
            start_dir,
            self._t("file_filter"),
        )
        if path:
            self._load_protocol_file(Path(path))

    def _load_protocol_file(self, path: Path) -> None:
        try:
            protocol = load_protocol(path)
        except ProtocolError as exc:
            QMessageBox.critical(self, self._t("protocol_error"), str(exc))
            return
        self._stop_all_reply_streams()
        self.diagnostic_streams.clear()
        self.latest_diagnostic = None
        self._refresh_diagnostic_view()
        self.protocol = protocol
        self.protocol_path = path
        self.protocol_label.setText(f"{localized_value(protocol, 'name', self.language)}  ·  {path.name}")
        defaults = protocol["serial"]["defaults"]
        self.baudrate_user_edited = False
        self._set_baudrate_value(defaults["baudrate"])
        self.bytesize_combo.setCurrentText(str(defaults.get("bytesize", 8)))
        parity_index = self.parity_combo.findData(defaults.get("parity", "N"))
        self.parity_combo.setCurrentIndex(max(0, parity_index))
        self.stopbits_combo.setCurrentText(str(defaults.get("stopbits", 1)))
        self._populate_commands()
        self.statusBar().showMessage(self._t("loaded_commands", count=len(protocol["commands"])))

    def _populate_commands(self, selected_row: int = 0) -> None:
        commands = self.protocol["commands"] if self.protocol else []
        default_baud = self._serial_defaults().get("baudrate", 9600)
        self.command_table.setRowCount(len(commands))
        for row, command in enumerate(commands):
            request = format_hex(encode_frame(command["request"]))
            response = format_hex(encode_frame(command["response"])) if command.get("response") else "—"
            values = [
                localized_value(command, "name", self.language),
                request,
                localized_value(command, "description", self.language),
                str(command.get("baudrate", default_baud)),
                response,
                command["id"],
            ]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(value)
                self.command_table.setItem(row, column, item)
        if commands:
            self.command_table.selectRow(min(selected_row, len(commands) - 1))

    def _selected_command(self) -> dict[str, Any] | None:
        if not self.protocol:
            return None
        row = self.command_table.currentRow()
        if row < 0 or row >= len(self.protocol["commands"]):
            return None
        return self.protocol["commands"][row]

    def _show_selected_command(self) -> None:
        command = self._selected_command()
        if not command:
            self.command_detail.clear()
            return
        request = format_hex(encode_frame(command["request"]))
        description = localized_value(command, "description", self.language)
        self.command_detail.setText(f"{command['id']}  |  {request}  |  {description}")

    def _sync_role_ui(self) -> None:
        role = self.role_combo.currentData()
        if role == "host":
            self.command_action_button.setText(self._t("send_request"))
        elif self.transport_combo.currentData() == "internal":
            self.command_action_button.setText(self._t("simulate_request"))
        else:
            self.command_action_button.setText(self._t("send_response"))
        self._sync_heartbeat_controls()

    def _sync_transport_ui(self) -> None:
        serial_enabled = self.transport_combo.currentData() == "serial"
        self.port_combo.setEnabled(serial_enabled and not self.connected)
        self.bytesize_combo.setEnabled(serial_enabled and not self.connected)
        self.parity_combo.setEnabled(serial_enabled and not self.connected)
        self.stopbits_combo.setEnabled(serial_enabled and not self.connected)
        self._sync_heartbeat_controls()
        self._sync_role_ui()

    def _sync_heartbeat_controls(self) -> None:
        if not hasattr(self, "heartbeat_checkbox"):
            return
        eligible = (
            self.role_combo.currentData() == "host"
            and self.transport_combo.currentData() == "serial"
        )
        self.heartbeat_checkbox.setEnabled(eligible)
        self.heartbeat_period_label.setEnabled(eligible)
        self._update_heartbeat_timer()

    def _update_heartbeat_timer(self, _checked: bool | None = None) -> None:
        if not hasattr(self, "heartbeat_timer"):
            return
        active = (
            self.connected
            and self.serial_port is not None
            and self.role_combo.currentData() == "host"
            and self.transport_combo.currentData() == "serial"
            and self.heartbeat_checkbox.isChecked()
        )
        if active:
            if not self.heartbeat_timer.isActive():
                self.heartbeat_timer.start()
        else:
            self.heartbeat_timer.stop()

    def _allocate_protocol_sequence(self) -> int:
        sequence = self.next_protocol_sequence
        self.next_protocol_sequence = 1 if sequence >= 0xFFFF else sequence + 1
        return sequence

    def _send_project_heartbeat(self) -> None:
        if not self.connected or self.serial_port is None or not self.protocol:
            return
        command = next((item for item in self.protocol["commands"] if item.get("id") == "heartbeat"), None)
        if command is None:
            self.heartbeat_timer.stop()
            self.statusBar().showMessage("当前协议未定义 heartbeat 命令")
            return
        frame = command["request"]
        values = default_variable_values(frame)
        if any(item.get("name") == "sequence" for item in frame.get("variables", [])):
            values["sequence"] = self._allocate_protocol_sequence()
        runtime_spec = dict(frame)
        runtime_spec["_runtime_values"] = values
        try:
            self._transmit(encode_frame(frame, values), command, "TX", runtime_spec)
        except (ProtocolError, serial.SerialException, OSError, ValueError) as exc:
            self._report_runtime_error(exc)
            self._close_connection()

    def _send_project_clear_watchdog(self) -> None:
        """连接建立、心跳租约生效后发送一次 CLEAR_WATCHDOG，解除上次会话遗留的锁存。"""
        if not self.connected or self.serial_port is None or not self.protocol:
            return
        command = next((item for item in self.protocol["commands"]
                        if item.get("id") == "clear_watchdog"), None)
        if command is None:
            return
        frame = command["request"]
        values = default_variable_values(frame)
        if any(item.get("name") == "sequence" for item in frame.get("variables", [])):
            values["sequence"] = self._allocate_protocol_sequence()
        runtime_spec = dict(frame)
        runtime_spec["_runtime_values"] = values
        try:
            self._transmit(encode_frame(frame, values), command, "TX", runtime_spec)
        except (ProtocolError, serial.SerialException, OSError, ValueError) as exc:
            self._report_runtime_error(exc)

    def _refresh_ports(self) -> None:
        current = self.port_combo.currentText() if hasattr(self, "port_combo") else ""
        if not hasattr(self, "port_combo"):
            return
        ports = [port.device for port in list_ports.comports()]
        self.port_combo.clear()
        self.port_combo.addItems(ports)
        if current:
            index = self.port_combo.findText(current)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)
            else:
                self.port_combo.setEditText(current)

    def _serial_defaults(self) -> dict[str, Any]:
        if not self.protocol:
            return {"baudrate": 9600, "bytesize": 8, "parity": "N", "stopbits": 1, "timeout_ms": 200}
        return self.protocol["serial"]["defaults"]

    def _toggle_connection(self) -> None:
        if self.connected:
            self._close_connection()
        else:
            self._open_connection()

    def _open_connection(self) -> None:
        if not self.protocol:
            QMessageBox.warning(self, self._t("no_protocol_title"), self._t("no_protocol_message"))
            return
        transport = self.transport_combo.currentData()
        try:
            if transport == "serial":
                endpoint = self.port_combo.currentText().strip()
                if not endpoint:
                    raise ValueError(self._t("endpoint_required"))
                self.serial_port = serial.serial_for_url(
                    endpoint,
                    baudrate=self._current_baudrate(),
                    bytesize=int(self.bytesize_combo.currentText()),
                    parity=self.parity_combo.currentData(),
                    stopbits=float(self.stopbits_combo.currentText()),
                    timeout=0,
                    write_timeout=1,
                )
            self.connected = True
            self.rx_buffer.clear()
            self.pending_rx_frames.clear()
            self._start_session_logging(transport)
            self.connect_button.setText(self._t("close"))
            self.connection_label.setText(self._t("opened"))
            set_status(self.connection_label, "success")
            self.transport_combo.setEnabled(False)
            self.role_combo.setEnabled(False)
            self._sync_transport_ui()
            self._update_heartbeat_timer()
            # 等心跳建立租约（约 500ms）后清一次看门狗锁存，避免重连后第一个运动命令撞上 WATCHDOG_LATCHED。
            QTimer.singleShot(500, self._send_project_clear_watchdog)
            endpoint_name = self._t("internal_name") if transport == "internal" else self.port_combo.currentText()
            self.statusBar().showMessage(self._t("connected", endpoint=endpoint_name))
        except (serial.SerialException, ValueError, OSError) as exc:
            if self.serial_port is not None:
                try:
                    self.serial_port.close()
                except serial.SerialException:
                    pass
                self.serial_port = None
            self.connected = False
            QMessageBox.critical(self, self._t("connection_failed"), str(exc))
            self.statusBar().showMessage(self._t("connection_failed_status", error=exc))

    def _close_connection(self) -> None:
        if hasattr(self, "heartbeat_timer"):
            self.heartbeat_timer.stop()
        self._stop_all_reply_streams()
        self._finish_session_logging()
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except serial.SerialException:
                pass
        self.serial_port = None
        self.connected = False
        self.rx_buffer.clear()
        self.pending_rx_frames.clear()
        self.diagnostic_streams.clear()
        self.follow_scroll_timer.stop()
        self.connect_button.setText(self._t("open"))
        self.connection_label.setText(self._t("closed"))
        set_status(self.connection_label)
        self.transport_combo.setEnabled(True)
        self.role_combo.setEnabled(True)
        self._sync_transport_ui()
        self.statusBar().showMessage(self._t("closed_status"))

    def _set_command_baudrate(self, command: dict[str, Any]) -> None:
        if not self.baudrate_user_edited:
            self._set_baudrate_value(command.get("baudrate", self._serial_defaults()["baudrate"]))
        baudrate = self._current_baudrate()
        if self.serial_port is not None:
            self.serial_port.baudrate = baudrate

    def _run_selected_command(self) -> None:
        command = self._selected_command()
        if not command:
            QMessageBox.information(self, self._t("no_command_title"), self._t("no_command_message"))
            return
        if not self.connected:
            QMessageBox.information(self, self._t("not_connected_title"), self._t("not_connected_message"))
            return
        try:
            self._set_command_baudrate(command)
            role = self.role_combo.currentData()
            internal = self.transport_combo.currentData() == "internal"
            if role == "host":
                prepared = self._prepare_request(command)
                if prepared is None:
                    return
                request, request_spec = prepared
                if self._try_start_segmented_move(command, request_spec):
                    return
                self.last_command = command
                self.last_request_bytes = request
                self._transmit(request, command, "TX", request_spec)
                if internal and (command.get("response") or command.get("follow_up_replies") or command.get("stop_streams")):
                    QTimer.singleShot(80, lambda: self._receive_internal_response(command, request))
            elif internal:
                prepared = self._prepare_request(command)
                if prepared is None:
                    return
                request, _request_spec = prepared
                self._handle_received_frame(request)
            elif command.get("response"):
                self._transmit(encode_frame(command["response"]), command, "TX", command["response"])
            else:
                QMessageBox.information(self, self._t("no_response_title"), self._t("no_response_message"))
        except (ProtocolError, serial.SerialException, OSError, ValueError) as exc:
            self._report_runtime_error(exc)

    def _prepare_request(self, command: dict[str, Any]) -> tuple[bytes, dict[str, Any]] | None:
        frame = command["request"]
        variables = frame.get("variables", [])
        if not variables:
            return encode_frame(frame), frame
        command_name = localized_value(command, "name", self.language, command["id"])
        previous = dict(self.variable_values.get(command["id"], {}))
        if any(item.get("name") == "sequence" for item in variables):
            previous["sequence"] = self._allocate_protocol_sequence()
        dialog = VariableInputDialog(
            frame,
            command_name,
            self.language,
            previous,
            self,
        )
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return None
        values = dialog.values()
        self.variable_values[command["id"]] = values
        runtime_spec = dict(frame)
        runtime_spec["_runtime_values"] = values
        return encode_frame(frame, values), runtime_spec

    # ---- move_absolute 大行程自动分段 ----
    def _try_start_segmented_move(self, command: dict[str, Any],
                                  spec: dict[str, Any]) -> bool:
        """move_absolute 目标距离超过单次上限时，改成分段走。返回 True 表示已接管。"""
        if command.get("id") != "move_absolute":
            return False
        values = spec.get("_runtime_values") or {}
        target = values.get("position")
        axis = values.get("axis")
        if target is None or axis is None:
            return False
        cur = self.axis_status.get(int(axis), {}).get("position")
        if cur is None:
            return False
        if abs(int(target) - int(cur)) <= SEGMENT_MAX_COUNTS:
            return False
        self._seg_move = {
            "command": command,
            "axis": int(axis),
            "target": int(target),
            "cur": int(cur),
            "pending": None,
        }
        self._seg_move_step()
        return True

    def _seg_move_step(self) -> None:
        st = self._seg_move
        if st is None:
            self.seg_move_timer.stop()
            return
        delta = st["target"] - st["cur"]
        if abs(delta) <= 200:
            self.seg_move_begin_status("分段完成", st["target"])
            self._seg_move = None
            self.seg_move_timer.stop()
            return
        if delta > SEGMENT_MAX_COUNTS:
            delta = SEGMENT_MAX_COUNTS
        elif delta < -SEGMENT_MAX_COUNTS:
            delta = -SEGMENT_MAX_COUNTS
        seg_target = st["cur"] + delta
        frame = st["command"]["request"]
        values = {
            "sequence": self._allocate_protocol_sequence(),
            "axis": st["axis"],
            "position": seg_target,
        }
        try:
            data = encode_frame(frame, values)
        except (ProtocolError, ValueError) as exc:
            self._report_runtime_error(exc)
            self._seg_move = None
            self.seg_move_timer.stop()
            return
        spec = dict(frame)
        spec["_runtime_values"] = values
        st["pending"] = seg_target
        self._transmit(data, st["command"], "TX", spec)
        if not self.seg_move_timer.isActive():
            self.seg_move_timer.start()

    def _seg_move_tick(self) -> None:
        st = self._seg_move
        if st is None:
            self.seg_move_timer.stop()
            return
        cur = self.axis_status.get(st["axis"], {}).get("position")
        if cur is None:
            return
        st["cur"] = int(cur)
        pending = st.get("pending")
        reached = pending is not None and abs(st["cur"] - pending) <= 250
        if reached or abs(st["cur"] - st["target"]) <= 200:
            self._seg_move_step()

    def _seg_move_begin_status(self, text: str, target: int) -> None:
        self.statusBar().showMessage(f"{text}（目标 {target}）")

    def _transmit(
        self,
        data: bytes,
        command: dict[str, Any] | None,
        direction: str,
        frame_spec: dict[str, Any] | None = None,
    ) -> None:
        if self.transport_combo.currentData() == "serial":
            if self.serial_port is None:
                raise serial.SerialException("serial port is not open")
            self.serial_port.write(data)
        self._append_log(direction, data, command, frame_spec)

    def _build_internal_response(self, command: dict[str, Any], request_data: bytes) -> bytes | None:
        response_spec = command.get("response")
        if not response_spec:
            return None
        payload: bytes | None = None
        if command.get("id") == "get_device_info" and len(request_data) >= 8:
            records = {
                1: bytes.fromhex("01 01 01 01"),
                2: bytes.fromhex("02 01 01 01"),
                3: bytes.fromhex("03 02 02 02"),
                4: bytes.fromhex("04 03 00 03"),
            }
            axis = request_data[7]
            selected = tuple(records) if axis == 0 else ((axis,) if axis in records else ())
            if selected:
                payload = b"\x00\x00" + bytes([len(selected)]) + b"".join(records[item] for item in selected)
        return encode_correlated_response(response_spec, request_data, payload)

    def _receive_internal_response(self, command: dict[str, Any], request_data: bytes) -> None:
        if not self.connected or self.transport_combo.currentData() != "internal":
            return
        self._stop_reply_streams(command.get("stop_streams", []))
        response = self._build_internal_response(command, request_data)
        if response:
            self._handle_received_frame(response, command)
        self._schedule_follow_up_replies(command, "RX")

    def _poll_serial(self) -> None:
        if not self.connected or self.serial_port is None:
            return
        try:
            waiting = self.serial_port.in_waiting
            if waiting:
                self.rx_buffer.extend(self.serial_port.read(waiting))
                self.last_rx_at = time.monotonic()
                framing = self.protocol.get("framing") if self.protocol else None
                if isinstance(framing, dict):
                    frames, remainder = split_framed_bytes(bytes(self.rx_buffer), framing)
                    self.rx_buffer = bytearray(remainder)
                    self.pending_rx_frames.extend(frames)
            elif (
                self.rx_buffer
                and not (self.protocol and isinstance(self.protocol.get("framing"), dict))
                and time.monotonic() - self.last_rx_at >= 0.04
            ):
                frame = bytes(self.rx_buffer)
                self.rx_buffer.clear()
                self.pending_rx_frames.append(frame)
            self._drain_received_frames()
        except (serial.SerialException, OSError) as exc:
            self._report_runtime_error(exc)
            self._close_connection()

    def _drain_received_frames(self) -> None:
        for _index in range(min(len(self.pending_rx_frames), MAX_RX_FRAMES_PER_POLL)):
            self._handle_received_frame(self.pending_rx_frames.popleft())

    def _read_all_registers(self) -> None:
        if not self.connected or self.serial_port is None:
            return
        axis = int(self.register_axis_combo.currentData())
        regs = AXIS_REGISTER_MAPS.get(axis)
        if not regs:
            return
        payload = bytes([len(regs)]) + b"".join(
            int(addr).to_bytes(2, "little") for addr, _ in regs
        )
        seq = self._allocate_protocol_sequence()
        body = bytes([0x01, 0x01, seq & 0xFF, seq >> 8, 0x60, axis,
                      len(payload) & 0xFF, len(payload) >> 8]) + payload
        crc = modbus_crc16(body)
        frame = b"\xA5\x5A" + body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
        try:
            self._transmit(frame, None, "TX", None)
        except (serial.SerialException, OSError) as exc:
            self._report_runtime_error(exc)

    def _apply_register_response(self, data: bytes) -> None:
        if not hasattr(self, "register_table"):
            return
        axis = data[7]
        length = data[8] | (data[9] << 8)
        payload = data[10:10 + length]
        if len(payload) < 4:
            return
        count = int.from_bytes(payload[2:4], "little")
        regs = AXIS_REGISTER_MAPS.get(axis, [])
        self.register_table.setRowCount(count)
        for i in range(count):
            addr = regs[i][0] if i < len(regs) else 0
            name = regs[i][1] if i < len(regs) else "?"
            off = 4 + i * 2
            value = (int.from_bytes(payload[off:off + 2], "little")
                     if len(payload) >= off + 2 else 0xFFFF)
            value_text = self._t("register_read_failed") if value == 0xFFFF else f"{value} (0x{value:04X})"
            self.register_table.setItem(i, 0, QTableWidgetItem(f"0x{addr:04X}"))
            self.register_table.setItem(i, 1, QTableWidgetItem(name))
            self.register_table.setItem(i, 2, QTableWidgetItem(value_text))

    def _handle_received_frame(self, data: bytes, known_command: dict[str, Any] | None = None) -> None:
        if len(data) >= 12 and data[3] == 0x81 and data[6] == 0x60:
            self._apply_register_response(data)
        command = known_command
        passive_frame: dict[str, Any] | None = None
        matched_request = False
        if command is None and self.protocol:
            try:
                if self.role_combo.currentData() == "device":
                    command = find_matching_command(data, self.protocol["commands"])
                    matched_request = command is not None
                    if command is None:
                        passive_frame = find_matching_frame(data, self.protocol.get("frames", []))
                else:
                    passive_frame = find_matching_frame(data, self.protocol.get("frames", []))
                    if passive_frame is None:
                        command = find_matching_command(data, self.protocol["commands"])
                        matched_request = command is not None
                    if passive_frame is None and command is None:
                        command = self.last_command
            except ProtocolError as exc:
                self._report_runtime_error(exc)
        elif self.protocol:
            try:
                passive_frame = find_matching_frame(data, self.protocol.get("frames", []))
            except ProtocolError as exc:
                self._report_runtime_error(exc)
        definition = passive_frame or command
        if passive_frame:
            frame_spec = passive_frame
        elif command and matched_request:
            frame_spec = command.get("request")
        elif command and self.role_combo.currentData() == "host":
            frame_spec = command.get("response")
        elif command:
            frame_spec = command.get("request")
        else:
            frame_spec = None
        self._append_log("RX", data, definition, frame_spec)
        if (
            self.role_combo.currentData() == "host"
            and passive_frame
            and passive_frame.get("id") == "diagnostic_0x83"
        ):
            self._handle_diagnostic_frame(data)
        self._update_live_axis_status(data, passive_frame or frame_spec)
        if command and self.role_combo.currentData() == "host":
            self.last_command = command
        has_reply_behavior = command and (
            command.get("response") or command.get("follow_up_replies") or command.get("stop_streams")
        )
        if command and self.role_combo.currentData() == "device" and command.get("auto_reply") and has_reply_behavior:
            QTimer.singleShot(50, lambda: self._send_automatic_response(command, data))
        elif self.role_combo.currentData() == "device" and command and matched_request:
            command_name = localized_value(command, "name", self.language, command.get("id", self._t("unmatched")))
            self.statusBar().showMessage(self._t("rx_auto_reply_disabled", command=command_name))
        elif self.role_combo.currentData() == "device" and command is None and passive_frame is None:
            self.statusBar().showMessage(self._t("rx_device_unmatched", count=len(data)))
        elif self.role_combo.currentData() == "host" and command and matched_request:
            command_name = localized_value(command, "name", self.language, command.get("id", self._t("unmatched")))
            self.statusBar().showMessage(self._t("rx_host_request", command=command_name))

    def _send_diagnostic_ack(self, stream_id: int, ack_kind: int, fragment_index: int) -> None:
        if not self.connected or self.role_combo.currentData() != "host" or not self.protocol:
            return
        command = next(
            (item for item in self.protocol["commands"] if item.get("id") == "ack_reboot_diagnostic"),
            None,
        )
        if not command or not isinstance(command.get("request"), dict):
            self.statusBar().showMessage("当前协议未定义诊断 ACK 命令")
            return
        frame = command["request"]
        values = default_variable_values(frame)
        values.update(
            sequence=self._allocate_protocol_sequence(),
            stream_id=stream_id,
            ack_kind=ack_kind,
            fragment_index=fragment_index,
        )
        runtime_spec = dict(frame)
        runtime_spec["_runtime_values"] = values
        try:
            self._transmit(encode_frame(frame, values), command, "TX", runtime_spec)
        except (ProtocolError, serial.SerialException, OSError, ValueError) as exc:
            self._report_runtime_error(exc)
            self._close_connection()

    def _handle_diagnostic_frame(self, data: bytes) -> None:
        if (
            len(data) < 22
            or data[:4] != bytes.fromhex("A5 5A 01 83")
            or data[6] != 0x00
            or data[7] != 0x00
        ):
            return
        version = data[10]
        payload_length = int.from_bytes(data[8:10], "little")
        frame_length = 10 + payload_length + 2
        if version != DIAGNOSTIC_VERSION or payload_length < 10 or frame_length != len(data):
            return

        flags = data[11]
        stream_id = int.from_bytes(data[12:14], "little")
        fragment_index = int.from_bytes(data[14:16], "little")
        fragment_count = int.from_bytes(data[16:18], "little")
        record_kind = data[18]
        data_length = data[19]
        first = bool(flags & DIAGNOSTIC_FLAG_FIRST)
        last = bool(flags & DIAGNOSTIC_FLAG_LAST)
        if (
            stream_id == 0
            or fragment_count == 0
            or fragment_count > DIAGNOSTIC_MAX_FRAGMENTS
            or fragment_index >= fragment_count
            or record_kind != DIAGNOSTIC_RECORD_KIND_EVENT
            or flags & ~DIAGNOSTIC_FLAGS_ALLOWED
            or first != (fragment_index == 0)
            or last != (fragment_index + 1 == fragment_count)
            or data_length > DIAGNOSTIC_FRAGMENT_DATA_MAX
            or payload_length != 10 + data_length
        ):
            return

        fragment = bytes(data[20 : 20 + data_length])

        state = self.diagnostic_streams.get(stream_id)
        if (
            state is None
            or state["fragment_count"] != fragment_count
            or (
                fragment_index == 0
                and first
                and not state["complete"]
                and state["fragments"].get(0) != fragment
            )
            or (state["complete"] and fragment_index == 0 and first)
        ):
            state = {
                "fragment_count": fragment_count,
                "fragments": {},
                "next_index": 0,
                "complete": False,
                "crc_failures": 0,
            }
            self.diagnostic_streams[stream_id] = state

        if state["complete"]:
            self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_COMPLETE, DIAGNOSTIC_ALL_FRAGMENTS)
            return

        previous = state["fragments"].get(fragment_index)
        if previous is not None and previous != fragment:
            nack_index = min(state["next_index"], fragment_count - 1)
            self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_NACK, nack_index)
            return
        if previous is None and fragment_index > state["next_index"]:
            # The firmware uses stop-and-wait. Rewind to the first missing
            # fragment instead of ACKing past a gap that it cannot skip.
            self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_NACK, state["next_index"])
            return
        if previous is None and sum(len(item) for item in state["fragments"].values()) + len(fragment) > DIAGNOSTIC_STREAM_DATA_CAPACITY:
            self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_NACK, state["next_index"])
            return
        state["fragments"][fragment_index] = fragment
        while state["next_index"] in state["fragments"]:
            state["next_index"] += 1

        if state["next_index"] == fragment_count:
            blob = b"".join(state["fragments"][index] for index in range(fragment_count))
            try:
                decoded = decode_diagnostic_blob(blob)
                crc32 = decoded["crc32"]
            except ValueError as exc:
                state["crc_failures"] += 1
                state["fragments"].clear()
                state["next_index"] = 0
                self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_NACK, 0)
                self.statusBar().showMessage(
                    f"诊断流 {stream_id} CRC/Schema 校验失败，等待固件重发：{exc}"
                )
                return

            state["complete"] = True
            state["blob"] = blob
            state["crc32"] = crc32
            state["decoded"] = decoded
            self.latest_diagnostic = {
                "stream_id": stream_id,
                "fragment_count": fragment_count,
                "blob": blob,
                "decoded": decoded,
            }
            self._refresh_diagnostic_view()
            self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_COMPLETE, DIAGNOSTIC_ALL_FRAGMENTS)
            self.statusBar().showMessage(
                f"诊断流 {stream_id} 已接收完成，共 {fragment_count} 片，CRC32={crc32:08X}"
            )
            return

        self._send_diagnostic_ack(stream_id, DIAGNOSTIC_ACK_NEXT, state["next_index"])

    def _send_automatic_response(self, command: dict[str, Any], request_data: bytes) -> None:
        if not self.connected:
            return
        try:
            self._stop_reply_streams(command.get("stop_streams", []))
            response = self._build_internal_response(command, request_data)
            if response:
                self._transmit(response, command, "TX", command.get("response"))
            self._schedule_follow_up_replies(command, "TX")
        except (ProtocolError, serial.SerialException, OSError) as exc:
            self._report_runtime_error(exc)

    def _schedule_follow_up_replies(self, command: dict[str, Any], direction: str) -> None:
        if not self.protocol:
            return
        for index, reply in enumerate(command.get("follow_up_replies", [])):
            frame_spec = resolve_follow_up_frame(self.protocol, reply)
            interval_ms = reply.get("interval_ms")
            repeat_count = reply.get("repeat_count", 0 if interval_ms is not None else 1)
            stream_id = reply.get("stream_id") or f"{command['id']}:{index}"
            if stream_id in self.reply_timers:
                self._stop_reply_streams([stream_id])

            prepared_values: dict[str, Any] | None = None
            if frame_spec.get("variables") and reply.get("prompt_variables", False):
                frame_name = localized_value(frame_spec, "name", self.language, stream_id)
                value_key = f"stream:{stream_id}"
                dialog = VariableInputDialog(
                    frame_spec,
                    frame_name,
                    self.language,
                    self.variable_values.get(value_key),
                    self,
                )
                if dialog.exec() != QDialog.DialogCode.Accepted:
                    continue
                prepared_values = dialog.values()
                self.variable_values[value_key] = prepared_values

            timer = QTimer(self)
            timer.setSingleShot(True)
            timer.setInterval(reply.get("delay_ms", 0))
            self.reply_timers.setdefault(stream_id, []).append(timer)
            state = {"sent": 0}

            def emit_reply(
                timer: QTimer = timer,
                stream_id: str = stream_id,
                frame_spec: dict[str, Any] = frame_spec,
                interval_ms: int | None = interval_ms,
                repeat_count: int = repeat_count,
                direction: str = direction,
                state: dict[str, int] = state,
                prepared_values: dict[str, Any] | None = prepared_values,
            ) -> None:
                if not self.connected:
                    self._remove_reply_timer(stream_id, timer)
                    return
                try:
                    values = dict(prepared_values) if prepared_values is not None else default_variable_values(frame_spec)
                    runtime_spec = dict(frame_spec)
                    if values:
                        runtime_spec["_runtime_values"] = values
                    data = encode_frame(frame_spec, values)
                    if direction == "TX":
                        self._transmit(data, frame_spec, "TX", runtime_spec)
                    else:
                        self._handle_received_frame(data)
                    state["sent"] += 1
                    if interval_ms is not None and (repeat_count == 0 or state["sent"] < repeat_count):
                        timer.setSingleShot(False)
                        timer.setInterval(interval_ms)
                        timer.start()
                    else:
                        self._remove_reply_timer(stream_id, timer)
                except (ProtocolError, serial.SerialException, OSError, ValueError) as exc:
                    self._remove_reply_timer(stream_id, timer)
                    self._report_runtime_error(exc)

            timer.timeout.connect(emit_reply)
            timer.start()

    def _remove_reply_timer(self, stream_id: str, timer: QTimer) -> None:
        timer.stop()
        timers = self.reply_timers.get(stream_id, [])
        if timer in timers:
            timers.remove(timer)
        if not timers:
            self.reply_timers.pop(stream_id, None)
        timer.deleteLater()

    def _stop_reply_streams(self, stream_ids: list[str]) -> None:
        for stream_id in stream_ids:
            for timer in list(self.reply_timers.pop(stream_id, [])):
                timer.stop()
                timer.deleteLater()

    def _stop_all_reply_streams(self) -> None:
        self._stop_reply_streams(list(self.reply_timers))

    def _append_log(
        self,
        direction: str,
        data: bytes,
        command: dict[str, Any] | None,
        frame_spec: dict[str, Any] | None,
    ) -> None:
        now = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d}"
        try:
            text_preview = data.decode("utf-8").replace("\r", "\\r").replace("\n", "\\n")
            if not text_preview.isprintable():
                text_preview = ""
        except UnicodeDecodeError:
            text_preview = ""
        command_name = localized_value(command, "name", self.language, self._t("unmatched")) if command else self._t("unmatched")
        result_text = ""
        if direction == "RX" and len(data) >= 12 and data[3] == 0x81:
            res = int.from_bytes(data[10:12], "little")
            result_text = "✓ OK" if res == 0 else f"✗ 0x{res:04X}"
        elif direction == "TX":
            result_text = "→"
        is_heartbeat = bool(command and command.get("id") == "heartbeat")
        is_status = len(data) > 3 and data[3] == 0x82
        entry = {
            "time": now,
            "direction": direction,
            "data": bytes(data),
            "command": command,
            "frame_spec": frame_spec,
            "is_heartbeat": is_heartbeat,
            "is_status": is_status,
            "display_values": [now, direction, command_name, format_hex(data), text_preview, result_text],
        }
        self._persist_session_entry(entry)
        selection_blocker = QSignalBlocker(self.log_table.selectionModel())
        self.log_model.append_entry(entry)
        del selection_blocker

        if self.auto_follow_log:
            self._schedule_follow_scroll()

        now_monotonic = time.monotonic()
        if (now_monotonic - self.last_traffic_status_at) * 1000 >= TRAFFIC_STATUS_REFRESH_MS:
            self.last_traffic_status_at = now_monotonic
            self.statusBar().showMessage(
                self._t("traffic_status", direction=direction, count=len(data), command=command_name)
            )

    def _select_latest_log(self) -> None:
        if not self.log_table.rowCount():
            return
        blocker = QSignalBlocker(self.log_table.selectionModel())
        self.log_table.selectRow(self.log_table.rowCount() - 1)
        del blocker
        self.log_table.scrollToBottom()
        self._schedule_follow_scroll()

    def _schedule_follow_scroll(self) -> None:
        if self.auto_follow_log and not self.follow_scroll_timer.isActive():
            self.follow_scroll_timer.start(FOLLOW_SCROLL_REFRESH_MS)

    def _ensure_latest_visible(self) -> None:
        if not self.auto_follow_log or not self.log_table.rowCount():
            return
        blocker = QSignalBlocker(self.log_table.selectionModel())
        self.log_table.selectRow(self.log_table.rowCount() - 1)
        del blocker
        self.log_table.scrollToBottom()
        self._render_frame_details()

    def _follow_log_scroll_range(self, _minimum: int, maximum: int) -> None:
        if self.auto_follow_log:
            self.log_table.verticalScrollBar().setValue(maximum)

    def _toggle_log_filter(self, _checked: bool = False) -> None:
        self.log_model.set_filter(
            self.hide_heartbeat_checkbox.isChecked(),
            self.hide_status_checkbox.isChecked(),
        )
        self._schedule_follow_scroll()

    def _toggle_auto_follow(self, checked: bool) -> None:
        self.auto_follow_log = checked
        if checked:
            self._select_latest_log()
            self._mark_details_pending()

    def _refresh_selected_details(self) -> None:
        if self.log_table.currentRow() < 0:
            self._select_latest_log()
        self._render_frame_details()

    def _show_selected_log_details(self) -> None:
        self._render_frame_details()

    def _mark_details_pending(self) -> None:
        row = self.log_table.currentRow()
        entry = self.log_entries[row] if 0 <= row < len(self.log_entries) else None
        if entry is None:
            return
        command = entry["command"]
        command_name = localized_value(command, "name", self.language, self._t("unmatched")) if command else self._t("unmatched")
        self.decoded_fields_label.setText(
            self._t(
                "decoded_fields_pending",
                time=entry["time"],
                direction=entry["direction"],
                command=command_name,
            )
        )
        if not self.details_pending:
            self.decoded_table.setRowCount(0)
        self.details_pending = True

    def _render_frame_details(self) -> None:
        if not hasattr(self, "decoded_table"):
            return
        self.details_pending = False
        framing = self.protocol.get("framing") if self.protocol else None
        details: list[dict[str, str]] = []
        row = self.log_table.currentRow() if hasattr(self, "log_table") else -1
        entry = self.log_entries[row] if 0 <= row < len(self.log_entries) else None
        if entry is not None:
            direction = entry["direction"]
            data = entry["data"]
            frame_spec = entry["frame_spec"]
            for field in decode_frame_details(data, frame_spec, framing, self.language):
                details.append({"direction": direction, **field})
            command = entry["command"]
            command_name = localized_value(command, "name", self.language, self._t("unmatched")) if command else self._t("unmatched")
            self.decoded_fields_label.setText(
                self._t(
                    "decoded_fields_selected",
                    time=entry["time"],
                    direction=direction,
                    command=command_name,
                )
            )
        else:
            self.decoded_fields_label.setText(self._t("decoded_fields"))
        self.decoded_table.setUpdatesEnabled(False)
        try:
            self.decoded_table.setRowCount(len(details))
            for row, field in enumerate(details):
                values = [
                    field["direction"],
                    field["byte_range"],
                    field["field"],
                    field["purpose"],
                    field["raw"],
                    field["rule"],
                    field["calculation"],
                    field["result"],
                ]
                for column, value in enumerate(values):
                    item = QTableWidgetItem(str(value))
                    item.setToolTip(str(value))
                    if column == 0:
                        item.setForeground(direction_color(value))
                    self.decoded_table.setItem(row, column, item)
        finally:
            self.decoded_table.setUpdatesEnabled(True)

    def _clear_output(self) -> None:
        self.follow_scroll_timer.stop()
        self.log_model.clear()
        self.diagnostic_streams.clear()
        self.latest_diagnostic = None
        self._refresh_diagnostic_view()
        self.decoded_table.setRowCount(0)
        blocker = QSignalBlocker(self.follow_latest_checkbox)
        self.follow_latest_checkbox.setChecked(True)
        del blocker
        self.auto_follow_log = True
        self.details_pending = False
        self.last_traffic_status_at = 0.0
        self.axis_status = {axis: self._empty_axis_status() for axis in range(1, 5)}
        self._refresh_axis_status_view()
        self.decoded_fields_label.setText(self._t("decoded_fields"))
        self.statusBar().showMessage(self._t("output_cleared"))

    def _export_latest_diagnostic_blob(self) -> None:
        if self.latest_diagnostic is None:
            return
        default_name = (
            f"diagnostic-stream-{self.latest_diagnostic['stream_id']}-"
            f"{time.strftime('%Y%m%d-%H%M%S')}.bin"
        )
        default_path = self.session_dir / default_name if self.session_dir else PROJECT_LOG_ROOT / default_name
        path, _ = QFileDialog.getSaveFileName(
            self,
            self._t("diagnostic_export_dialog"),
            str(default_path),
            self._t("diagnostic_file_filter"),
        )
        if not path:
            return
        try:
            Path(path).write_bytes(self.latest_diagnostic["blob"])
        except OSError as exc:
            QMessageBox.critical(self, self._t("diagnostic_export_failed"), str(exc))
            return
        self.statusBar().showMessage(self._t("diagnostic_exported", path=path))

    def _traffic_record(self, entry: dict[str, Any]) -> dict[str, Any]:
        command = entry.get("command")
        data = entry["data"]
        return {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S")
            + f".{int(time.time() * 1000) % 1000:03d}",
            "monotonic_s": time.monotonic(),
            "direction": entry["direction"],
            "command_id": command.get("id") if command else None,
            "command_name": localized_value(command, "name", self.language) if command else None,
            "hex": format_hex(data),
            "byte_count": len(data),
        }

    def _start_session_logging(self, transport: str) -> None:
        stamp = time.strftime("%Y%m%d-%H%M%S") + f"-{int(time.time() * 1000) % 1000:03d}"
        self.session_dir = PROJECT_LOG_ROOT / f"session-{stamp}-{os.getpid()}"
        self.session_dir.mkdir(parents=True, exist_ok=False)
        self.session_log_path = self.session_dir / "traffic.jsonl"
        self.session_log = self.session_log_path.open("a", encoding="utf-8", newline="\n")
        self.session_started_at = time.strftime("%Y-%m-%dT%H:%M:%S")
        self.session_error_reported = False
        self.session_entry_count = 0
        self.session_last_flush_at = time.monotonic()
        metadata = {
            "event": "session_started",
            "started_at": self.session_started_at,
            "transport": transport,
            "endpoint": self.port_combo.currentText().strip() if transport == "serial" else "internal",
            "baudrate": self._current_baudrate(),
            "protocol": str(self.protocol_path) if self.protocol_path else None,
            "heartbeat_enabled": bool(
                transport == "serial"
                and self.role_combo.currentData() == "host"
                and self.heartbeat_checkbox.isChecked()
            ),
            "heartbeat_period_ms": HEARTBEAT_PERIOD_MS,
        }
        self.session_log.write(json.dumps(metadata, ensure_ascii=False) + "\n")
        self.session_log.flush()
        self.statusBar().showMessage(f"日志保存到: {self.session_log_path}")

    def _persist_session_entry(self, entry: dict[str, Any]) -> None:
        if self.session_log is None:
            return
        try:
            self.session_log.write(json.dumps(self._traffic_record(entry), ensure_ascii=False) + "\n")
            self.session_entry_count += 1
            now = time.monotonic()
            if (
                self.session_entry_count % SESSION_LOG_FLUSH_RECORDS == 0
                or (now - self.session_last_flush_at) * 1000 >= SESSION_LOG_FLUSH_INTERVAL_MS
            ):
                self.session_log.flush()
                self.session_last_flush_at = now
        except (OSError, ValueError, TypeError) as exc:
            if not self.session_error_reported:
                self.session_error_reported = True
                self.statusBar().showMessage(f"日志写入失败: {exc}")

    def _finish_session_logging(self) -> None:
        if self.session_log is None:
            return
        summary = {
            "event": "session_ended",
            "ended_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "traffic_entries": self.session_entry_count,
        }
        try:
            self.session_log.write(json.dumps(summary, ensure_ascii=False) + "\n")
            self.session_log.flush()
            self.session_log.close()
        except OSError as exc:
            self.statusBar().showMessage(f"日志关闭失败: {exc}")
        finally:
            self.session_log = None

    def _export_visible_logs(self) -> None:
        default_path = self.session_dir / "traffic-export.jsonl" if self.session_dir else PROJECT_LOG_ROOT
        path, _ = QFileDialog.getSaveFileName(
            self,
            "导出当前日志" if self.language == "zh" else "Export visible log",
            str(default_path),
            "JSON Lines (*.jsonl)",
        )
        if not path:
            return
        try:
            output = Path(path)
            output.parent.mkdir(parents=True, exist_ok=True)
            with output.open("w", encoding="utf-8", newline="\n") as stream:
                for entry in self.log_entries:
                    stream.write(json.dumps(self._traffic_record(entry), ensure_ascii=False) + "\n")
            self.statusBar().showMessage(f"日志已导出: {output}")
        except OSError as exc:
            QMessageBox.critical(self, "日志导出失败", str(exc))

    def _report_runtime_error(self, error: Exception) -> None:
        QMessageBox.critical(self, self._t("serial_error"), str(error))
        self.statusBar().showMessage(self._t("error_status", error=error))

    def closeEvent(self, event: Any) -> None:
        self._close_connection()
        event.accept()


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("PipeRobot F405RGT6 Serial Assistant")
    app.setApplicationVersion(APP_VERSION)
    app.setOrganizationName("PipeRobot")
    app.setWindowIcon(QIcon(str(LOGO_PATH)))
    if "--self-test" in sys.argv:
        with tempfile.TemporaryDirectory(prefix="serial-assistant-selftest-") as directory:
            settings = QSettings(str(Path(directory) / "settings.ini"), QSettings.Format.IniFormat)
            window = SerialConsole(settings=settings)
            if window.language != release_language() or window.language_combo.currentData() != release_language():
                return 4
            if window.command_table.rowCount() == 0 or not window.theme_switch.isChecked():
                return 2
            if window.protocol_path != PROJECT_PROTOCOL or window.heartbeat_timer.interval() != 100:
                return 5
            heartbeat = next(
                (item for item in window.protocol["commands"] if item.get("id") == "heartbeat"),
                None,
            )
            if heartbeat is None:
                return 6
            frame_values = default_variable_values(heartbeat["request"])
            frame_values["sequence"] = 1
            encoded = encode_frame(heartbeat["request"], frame_values)
            if len(encoded) != 12 or int.from_bytes(encoded[4:6], "little") != 1:
                return 7
            movement_commands = {
                item.get("id"): item
                for item in window.protocol["commands"]
                if item.get("id") in {"move_relative", "move_absolute", "set_velocity"}
            }
            if set(movement_commands) != {"move_relative", "move_absolute", "set_velocity"}:
                return 11
            relative = movement_commands["move_relative"]["request"]
            relative_names = {item.get("name") for item in relative.get("variables", [])}
            if not {"sequence", "axis", "position"}.issubset(relative_names):
                return 12
            relative_frame = encode_frame(relative, {"sequence": 7, "axis": 2, "position": -1000})
            if (
                len(relative_frame) != 20
                or int.from_bytes(relative_frame[4:6], "little") != 7
                or relative_frame[7] != 2
                or int.from_bytes(relative_frame[10:18], "little", signed=True) != -1000
            ):
                return 13
            absolute = movement_commands["move_absolute"]["request"]
            absolute_names = {item.get("name") for item in absolute.get("variables", [])}
            if not {"sequence", "axis", "position"}.issubset(absolute_names):
                return 14
            velocity_names = {item.get("name") for item in movement_commands["set_velocity"]["request"].get("variables", [])}
            if not {"sequence", "axis", "velocity"}.issubset(velocity_names):
                return 15
            class FakeSerial:
                def __init__(self) -> None:
                    self.writes: list[bytes] = []

                def write(self, data: bytes) -> int:
                    self.writes.append(bytes(data))
                    return len(data)

                def flush(self) -> None:
                    pass

            global PROJECT_LOG_ROOT
            original_log_root = PROJECT_LOG_ROOT
            with tempfile.TemporaryDirectory(prefix="piperobot-gui-selftest-") as log_root:
                PROJECT_LOG_ROOT = Path(log_root)
                fake_serial = FakeSerial()
                window.connected = True
                window.serial_port = fake_serial
                window._start_session_logging("serial")
                window._send_project_heartbeat()
                window._finish_session_logging()
                if len(fake_serial.writes) != 1 or fake_serial.writes[0] != encoded:
                    return 8
                records = [
                    json.loads(line)
                    for line in window.session_log_path.read_text(encoding="utf-8").splitlines()
                ]
                if [record.get("event") for record in records if "event" in record] != [
                    "session_started",
                    "session_ended",
                ]:
                    return 9
                traffic = next((record for record in records if record.get("direction") == "TX"), None)
                if not traffic or traffic.get("command_id") != "heartbeat" or traffic.get("hex") != format_hex(encoded):
                    return 10
                window.serial_port = None
                window.connected = False
                PROJECT_LOG_ROOT = original_log_root
            window.theme_switch.setChecked(False)
            app.processEvents()
            if app.property("darkTheme") or window.decoded_table.columnCount() != 8:
                return 3
            window.theme_switch.setChecked(True)
            app.processEvents()
            window.close()
        return 0
    window = SerialConsole()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
