"""Desktop Tkinter hardware-acceptance wizard.

The GUI is deliberately a thin, safe presentation layer around the existing
serial client and scenario runners.  It is bench-only: it never authorizes
motion, never sends arbitrary frames, and never clears persistent diagnostics.
Demo mode does not import or open a serial transport.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field, is_dataclass
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
from typing import Any, Callable


GUI_SUITES = ("protocol", "motor", "aux", "diagnostic", "watchdog", "reboot", "storage", "full")
DEFAULT_SUITE = "protocol"
DEFAULT_MODE = "bench"
DEFAULT_BAUD = 115200
DEFAULT_RESPONSE_TIMEOUT = 2.0
SESSION_STATE_IDLE = "IDLE"
SESSION_STATE_RUNNING = "RUNNING"
SESSION_STATE_STOPPING = "STOPPING"
SESSION_STATE_COMPLETE = "COMPLETE"
SESSION_STATE_FAILED = "FAILED"
SESSION_STATE_CLOSED = "CLOSED"

GUI_COMMANDS = {
    "start_suite": "run_hardware",
    "safety_stop": "emergency_stop",
    "close": "close",
}


def available_suites() -> tuple[str, ...]:
    return GUI_SUITES


def command_for(action: str) -> str | None:
    return GUI_COMMANDS.get(action)


def _jsonable(value: Any) -> Any:
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, bytes):
        return {"hex": value.hex()}
    if is_dataclass(value) and not isinstance(value, type):
        return _jsonable(asdict(value))
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_jsonable(v) for v in value]
    if hasattr(value, "value") and value.__class__.__name__ == "Verdict":
        return value.value
    return value


@dataclass(frozen=True)
class GuiConfig:
    """Validated GUI configuration.

    There is intentionally no motion mode.  A real session is always bench
    mode and passes no safety profile or motion confirmation to the runner.
    """

    demo: bool = True
    port: str | None = None
    baud: int = DEFAULT_BAUD
    suite: str = DEFAULT_SUITE
    output_root: Path = field(default_factory=lambda: Path("build/gui-runs"))
    response_timeout: float = DEFAULT_RESPONSE_TIMEOUT

    def __post_init__(self) -> None:
        if self.suite not in GUI_SUITES:
            raise ValueError(f"unsupported suite: {self.suite}")
        if isinstance(self.baud, bool) or int(self.baud) <= 0:
            raise ValueError("baud must be a positive integer")
        timeout = float(self.response_timeout)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("response_timeout must be finite and positive")
        if not self.demo and not str(self.port or "").strip():
            raise ValueError("a serial port is required outside demo mode")
        object.__setattr__(self, "baud", int(self.baud))
        object.__setattr__(self, "output_root", Path(self.output_root))
        object.__setattr__(self, "response_timeout", timeout)


@dataclass(frozen=True)
class GuiEvent:
    kind: str
    message: str
    data: dict[str, Any] = field(default_factory=dict)
    timestamp: float = field(default_factory=time.time)


@dataclass
class AxisView:
    axis: int
    state: str = "未知"
    detail: str = ""
    last_update: float | None = None


@dataclass
class GuiStateModel:
    """Small non-Tk projection retained for headless callers and tests."""

    mode: str = DEFAULT_MODE
    suite: str = DEFAULT_SUITE
    connected: bool = False
    connection_text: str = "未连接"
    heartbeat_text: str = "未启动"
    heartbeat_ok: bool = False
    current_case: str = "未开始"
    current_detail: str = ""
    running: bool = False
    stopping: bool = False
    demo: bool = False
    log_dir: str = ""
    report_path: str = ""
    raw_log_path: str = ""
    safety_stop_result: str = ""
    error: str = ""
    case_results: list[Any] = field(default_factory=list)
    axes: dict[int, AxisView] = field(default_factory=lambda: {i: AxisView(i) for i in range(1, 5)})

    def set_connection(self, connected: bool, text: str | None = None) -> None:
        self.connected = bool(connected)
        self.connection_text = text or ("已连接" if connected else "未连接")

    def set_heartbeat(self, ok: bool, text: str | None = None) -> None:
        self.heartbeat_ok = bool(ok)
        self.heartbeat_text = text or ("正常（100ms调度）" if ok else "未确认")

    def begin_case(self, title: str, detail: str = "") -> None:
        self.current_case = title
        self.current_detail = detail

    def finish_case(self, result: Any) -> None:
        self.case_results.append(result)
        self.current_case = getattr(result, "title", self.current_case)

    def update_axis(self, axis: int, state: str, detail: str = "") -> None:
        if axis in self.axes:
            self.axes[axis] = AxisView(axis, state, detail, time.time())

    def mark_demo(self) -> None:
        self.demo = True
        self.set_connection(False, "模拟模式（未打开串口）")
        self.set_heartbeat(False, "模拟结果不代表设备心跳")
        self.update_axis(4, "未知", "无实际转速反馈；模拟不代表硬件验收")


class HardwareAcceptanceSession:
    """Threaded session controller independent of Tk.

    The injected callables make the lifecycle deterministic in headless tests.
    Default dependencies are imported lazily so importing this module neither
    requires a display nor pyserial.
    """

    def __init__(
        self,
        config: GuiConfig,
        *,
        transport_factory: Callable[..., Any] | None = None,
        client_factory: Callable[..., Any] | None = None,
        simulation_runner: Callable[..., Any] | None = None,
        hardware_runner: Callable[..., Any] | None = None,
        report_writer: Callable[..., Any] | None = None,
    ) -> None:
        self.config = config
        self.transport_factory = transport_factory
        self.client_factory = client_factory
        self.simulation_runner = simulation_runner
        self.hardware_runner = hardware_runner
        self.report_writer = report_writer
        self.state = SESSION_STATE_IDLE
        self.run_dir: Path | None = None
        self.report: Any = None
        self.results: list[Any] = []
        self.error: BaseException | None = None
        self.stop_requested = False
        self._events: queue.Queue[GuiEvent] = queue.Queue()
        self._lock = threading.RLock()
        self._stop_lock = threading.Lock()
        self._worker: threading.Thread | None = None
        self._stop_worker: threading.Thread | None = None
        self._client: Any = None
        self._transport: Any = None
        self._stop_started = False
        self._stop_finished = False
        self._started_at: float | None = None
        self._finished_at: float | None = None

    @property
    def is_running(self) -> bool:
        with self._lock:
            return self.state in (SESSION_STATE_RUNNING, SESSION_STATE_STOPPING)

    @property
    def client(self) -> Any:
        return self._client

    def _emit(self, kind: str, message: str, **data: Any) -> None:
        event = GuiEvent(kind, message, data)
        self._events.put(event)
        run_dir = self.run_dir
        if run_dir is not None:
            try:
                with (run_dir / "gui-events.jsonl").open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(_jsonable(asdict(event)), ensure_ascii=False) + "\n")
            except OSError:
                # Evidence logging must not crash the safety cleanup path.
                pass

    def _set_state(self, value: str, message: str) -> None:
        with self._lock:
            self.state = value
        self._emit("state", message, state=value)

    def drain_events(self, limit: int = 200) -> list[GuiEvent]:
        if isinstance(limit, bool) or limit <= 0:
            raise ValueError("limit must be positive")
        events: list[GuiEvent] = []
        for _ in range(limit):
            try:
                events.append(self._events.get_nowait())
            except queue.Empty:
                break
        return events

    def _dependencies(self) -> tuple[Any, Any, Any, Any, Any]:
        from .cli_client import ProtocolClient, SerialTransport
        from .cli_report import write_report
        from .cli_scenarios import get_cases, run_hardware, run_simulation
        return (
            self.transport_factory or SerialTransport,
            self.client_factory or ProtocolClient,
            self.simulation_runner or run_simulation,
            self.hardware_runner or run_hardware,
            self.report_writer or write_report,
        )

    def _manifest(self) -> dict[str, Any]:
        try:
            from .cli_scenarios import get_cases
            cases = get_cases(self.config.suite)
            specs = [_jsonable(case) for case in cases]
            ids = [case.case_id for case in cases]
        except Exception as exc:
            specs, ids = [], []
            self._emit("warning", "读取用例清单失败，报告会保留环境信息", error=str(exc))
        return {
            "operation": "hardware_acceptance_gui",
            "tool": "PipeRobot Hardware Acceptance GUI",
            "tool_version": 1,
            "suite": self.config.suite,
            "mode": "bench",
            "start_mode": "demo" if self.config.demo else "serial",
            "port": None if self.config.demo else self.config.port,
            "baud": self.config.baud,
            "response_timeout": self.config.response_timeout,
            "motion_policy": "disabled_in_gui",
            "clear_policy": "never_automatic",
            "physical_acceptance": "NOT_TESTED",
            "selected_case_ids": ids,
            "required_case_ids": ids,
            "case_specs": specs,
            "notes": [
                "GUI只运行模拟或bench台架场景，不提供运动授权。",
                "不会自动发送CLEAR诊断；STOP应答不等于机械停止证明。",
                "串口日志由ProtocolClient保存为raw.jsonl/events.jsonl。",
            ],
        }

    def start(self) -> Path:
        with self._lock:
            if self.is_running:
                raise RuntimeError("session is already running")
            if self.state == SESSION_STATE_CLOSED:
                raise RuntimeError("session is closed")
            self.config = GuiConfig(**asdict(self.config))
            root = Path(self.config.output_root)
            root.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            self.run_dir = root / f"gui-{stamp}-{os.getpid()}-{id(self) & 0xffff:04x}"
            self.run_dir.mkdir(parents=True, exist_ok=False)
            self._started_at = time.time()
            self._finished_at = None
            self.error = None
            self.report = None
            self.results = []
            self.stop_requested = False
            self._stop_started = False
            self._stop_finished = False
            self._set_state(SESSION_STATE_RUNNING, "验收会话已启动")
            self._emit("log", "模式：台架 bench；默认禁止运动，不自动CLEAR诊断。",
                       demo=self.config.demo, suite=self.config.suite, run_dir=str(self.run_dir))
            if self.config.demo:
                self._emit("log", "模拟模式：不打开串口，不发送心跳，不代表硬件验收通过。")
            else:
                self._emit("warning", "真实串口模式：请确认机构固定、急停可用、RTS/DTR不会误复位或使能。")
            (self.run_dir / "session.json").write_text(
                json.dumps(_jsonable(self._manifest()), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            self._worker = threading.Thread(target=self._run, name="hardware-acceptance", daemon=True)
            self._worker.start()
            return self.run_dir

    def _client_event(self, event: Any) -> None:
        if isinstance(event, dict):
            data = dict(event)
            message = str(data.pop("kind", None) or data.pop("event", None) or "client event")
        else:
            message = str(event)
            data = {}
        self._emit("client", message, **data)

    def _perform_stop(self, reason: str) -> bool:
        with self._stop_lock:
            if self._stop_finished:
                return True
            client = self._client
            if client is None:
                self._stop_finished = True
                self._emit("safe_stop", "当前没有串口客户端，未发送停止帧。", sent=False, completed=True)
                return True
            self._stop_started = True
            try:
                self._emit("safe_stop", "正在发送安全停止（仅尽力而为，不替代硬件急停）。", reason=reason)
                client.emergency_stop(reason)
                completed = bool(client.wait_stops(timeout=max(2.2, self.config.response_timeout + 0.2)))
                self._emit("safe_stop", "安全停止流程已返回；请人工确认机构已停止。",
                           sent=True, completed=completed, physical_confirmed=False)
                self._stop_finished = completed
                return completed
            except Exception as exc:
                self._emit("error", "安全停止失败：请立即使用物理急停。", error=str(exc), physical_confirmed=False)
                return False

    def safe_stop(self) -> bool:
        with self._lock:
            if not self.is_running and self._client is None:
                self._emit("safe_stop", "会话未运行，没有发送停止帧。", sent=False, completed=True)
                return False
            self.stop_requested = True
            if self.state == SESSION_STATE_RUNNING:
                self.state = SESSION_STATE_STOPPING
        self._emit("warning", "已请求安全停止；不会自动DISABLE或CLEAR，请人工确认最终状态。")
        if self._client is None:
            self._emit("safe_stop", "客户端尚未建立，没有发送停止帧。", sent=False, completed=True)
            return True
        if self._stop_worker is None or not self._stop_worker.is_alive():
            self._stop_worker = threading.Thread(target=self._perform_stop, args=("operator requested",),
                                                  name="hardware-acceptance-stop", daemon=True)
            self._stop_worker.start()
        return True

    def _run(self) -> None:
        transport_factory = client_factory = simulation_runner = hardware_runner = report_writer = None
        try:
            transport_factory, client_factory, simulation_runner, hardware_runner, report_writer = self._dependencies()
            if self.config.demo:
                self.results = list(simulation_runner(suite=self.config.suite, output_dir=self.run_dir))
            else:
                self._transport = transport_factory(self.config.port, self.config.baud)
                self._client = client_factory(
                    self._transport, self.run_dir, response_timeout=self.config.response_timeout,
                    heartbeat=True, event_sink=self._client_event,
                )
                self._client.start()
                self._emit("log", "串口客户端已启动，心跳由后台调度器每100ms发送。")
                self.results = list(hardware_runner(
                    self._client, suite=self.config.suite, mode="bench", safety=None, confirm=None,
                ))
        except BaseException as exc:
            self.error = exc
            self._emit("error", f"验收执行失败：{type(exc).__name__}: {exc}")
        finally:
            if not self.config.demo and self._client is not None:
                stop_ok = self._perform_stop("session cleanup")
                if not stop_ok and self.error is None:
                    self.error = RuntimeError("安全停止未完成；不得将会话视为物理验收通过")
                try:
                    self._client.close()
                except Exception as exc:
                    self._emit("error", f"关闭串口客户端失败：{exc}")
            elif self._transport is not None:
                try:
                    self._transport.close()
                except Exception as exc:
                    self._emit("error", f"关闭传输失败：{exc}")
            if self.run_dir is not None and report_writer is None:
                try:
                    _, _, _, _, report_writer = self._dependencies()
                except Exception as exc:
                    self._emit("error", f"加载报告器失败：{exc}")
            if self.run_dir is not None and report_writer is not None:
                try:
                    self.report = report_writer(self.run_dir, self.results, self._manifest())
                    self._emit("report", "报告已生成。", report=_jsonable(self.report), run_dir=str(self.run_dir))
                except BaseException as exc:
                    self.error = self.error or exc
                    self._emit("error", f"报告生成失败：{type(exc).__name__}: {exc}")
            self._finished_at = time.time()
            if self.error is None:
                self._set_state(SESSION_STATE_COMPLETE, "验收会话完成；请查看分层报告和人工待验项。")
            else:
                self._set_state(SESSION_STATE_FAILED, "验收会话失败；不能把未完成项视为通过。")

    def wait(self, timeout: float | None = None) -> bool:
        worker = self._worker
        if worker is not None:
            worker.join(timeout)
        return worker is None or not worker.is_alive()

    def close(self, timeout: float = 3.0) -> bool:
        if self.is_running:
            self.safe_stop()
        done = self.wait(timeout)
        with self._lock:
            if done:
                self.state = SESSION_STATE_CLOSED
        if done:
            self._emit("state", "GUI会话已关闭。", state=SESSION_STATE_CLOSED)
        return done


def list_serial_ports() -> list[str]:
    """Return port names without importing pyserial during module import."""
    try:
        from serial.tools import list_ports
        return sorted(str(info.device) for info in list_ports.comports())
    except Exception:
        return []


class HardwareAcceptanceApp:
    """Tk front end; all serial/scenario work runs outside Tk callbacks."""

    def __init__(self, root: Any = None, *, session_factory: Callable[..., HardwareAcceptanceSession] | None = None,
                 config: GuiConfig | None = None) -> None:
        import tkinter as tk
        from tkinter import messagebox, ttk
        self.tk = tk
        self.messagebox = messagebox
        self.ttk = ttk
        self.root = root or tk.Tk()
        self.root.title("管道机器人硬件验收向导")
        self.root.geometry("1000x700")
        self.session_factory = session_factory or HardwareAcceptanceSession
        self.session: HardwareAcceptanceSession | None = None
        self.model = GuiStateModel()
        initial = config or GuiConfig()
        self.demo_var = tk.BooleanVar(value=initial.demo)
        self.port_var = tk.StringVar(value=initial.port or "")
        self.baud_var = tk.StringVar(value=str(initial.baud))
        self.suite_var = tk.StringVar(value=initial.suite)
        self.output_var = tk.StringVar(value=str(initial.output_root))
        self.status_var = tk.StringVar(value="未开始")
        self._closing = False
        self._build_widgets()
        self._mode_changed()
        self.root.after(100, self._poll)

    def _build_widgets(self) -> None:
        tk, ttk = self.tk, self.ttk
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="测试模式").grid(row=0, column=0, sticky="w")
        self.demo_check = ttk.Checkbutton(top, text="模拟模式（不打开串口）", variable=self.demo_var,
                                          command=self._mode_changed)
        self.demo_check.grid(row=0, column=1, sticky="w", padx=8)
        ttk.Label(top, text="串口").grid(row=0, column=2, sticky="e")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12)
        self.port_combo.grid(row=0, column=3, padx=4)
        ttk.Button(top, text="刷新", command=self._refresh_ports).grid(row=0, column=4)
        ttk.Label(top, text="波特率").grid(row=0, column=5, sticky="e", padx=(12, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=10).grid(row=0, column=6, padx=4)
        ttk.Label(top, text="套件").grid(row=0, column=7, sticky="e", padx=(12, 0))
        self.suite_combo = ttk.Combobox(top, textvariable=self.suite_var, values=GUI_SUITES,
                                        state="readonly", width=12)
        self.suite_combo.grid(row=0, column=8, padx=4)
        ttk.Label(top, text="输出目录").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(top, textvariable=self.output_var, width=55).grid(row=1, column=1, columnspan=7,
                                                                     sticky="ew", pady=(8, 0))
        self.start_button = ttk.Button(top, text="开始模拟验收", command=self._start)
        self.start_button.grid(row=1, column=8, padx=4, pady=(8, 0))
        self.stop_button = ttk.Button(top, text="安全停止", command=self._safe_stop)
        self.stop_button.grid(row=2, column=8, padx=4, pady=(8, 0))
        top.columnconfigure(1, weight=1)
        warning = ttk.Label(self.root, text="安全规则：GUI固定bench；不自动运动、不自动CLEAR。停止应答不等于机械停止，请保留物理急停可用。",
                            foreground="#9b1c1c", padding=(10, 2))
        warning.pack(fill="x")
        self.status_label = ttk.Label(self.root, textvariable=self.status_var, padding=10)
        self.status_label.pack(fill="x")
        body = ttk.Panedwindow(self.root, orient="vertical")
        body.pack(fill="both", expand=True, padx=10, pady=5)
        log_frame = ttk.Labelframe(body, text="操作与串口事件日志")
        result_frame = ttk.Labelframe(body, text="测试结果")
        body.add(log_frame, weight=3)
        body.add(result_frame, weight=2)
        self.log_text = tk.Text(log_frame, height=18, wrap="word", state="disabled")
        self.log_text.pack(fill="both", expand=True)
        columns = ("case", "stage", "verdict", "detail")
        self.result_tree = ttk.Treeview(result_frame, columns=columns, show="headings", height=8)
        for column, title, width in (("case", "用例", 230), ("stage", "证据层级", 120),
                                     ("verdict", "结论", 90), ("detail", "详情", 480)):
            self.result_tree.heading(column, text=title)
            self.result_tree.column(column, width=width, anchor="w")
        self.result_tree.pack(fill="both", expand=True)
        bottom = ttk.Frame(self.root, padding=10)
        bottom.pack(fill="x")
        ttk.Button(bottom, text="打开报告目录", command=self._open_report_dir).pack(side="left")
        ttk.Button(bottom, text="关闭", command=self._on_close).pack(side="right")

    def _mode_changed(self) -> None:
        demo = bool(self.demo_var.get())
        self.port_combo.configure(state="disabled" if demo else "normal")
        self.start_button.configure(text="开始模拟验收" if demo else "连接串口并开始台架验收")
        if demo:
            self.model.mark_demo()

    def _refresh_ports(self) -> None:
        ports = list_serial_ports()
        self.port_combo["values"] = ports
        self._log("发现串口：" + (", ".join(ports) if ports else "未发现（不影响模拟模式）"))

    def _log(self, message: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S ") + message + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _start(self) -> None:
        if self.session is not None and self.session.is_running:
            self._log("已有会话运行中，请先安全停止。")
            return
        try:
            config = GuiConfig(demo=bool(self.demo_var.get()), port=self.port_var.get() or None,
                               baud=int(self.baud_var.get()), suite=self.suite_var.get(),
                               output_root=Path(self.output_var.get()), response_timeout=DEFAULT_RESPONSE_TIMEOUT)
            if not config.demo:
                ok = self.messagebox.askyesno("连接前安全确认",
                    "请确认设备已固定、急停可用，且串口RTS/DTR不会误复位或使能。\n\n继续连接？")
                if not ok:
                    self._log("操作者取消串口连接。")
                    return
            self.session = self.session_factory(config)
            run_dir = self.session.start()
            self.model = GuiStateModel(suite=config.suite, demo=config.demo, log_dir=str(run_dir))
            self._log("会话已启动：" + str(run_dir))
            self.status_var.set("运行中：" + config.suite)
            self.start_button.configure(state="disabled")
        except Exception as exc:
            self._log("启动失败：" + str(exc))
            self.messagebox.showerror("启动失败", str(exc))

    def _safe_stop(self) -> None:
        if self.session is None:
            self._log("没有活动会话，未发送停止帧。")
            return
        self.session.safe_stop()
        self._log("已请求安全停止；后台继续处理，Tk界面不会被阻塞。")

    def _handle_event(self, event: GuiEvent) -> None:
        if event.kind in ("error", "warning"):
            self._log("［" + event.kind + "］" + event.message)
        elif event.kind in ("log", "safe_stop", "client", "report"):
            self._log(event.message)
        if event.kind == "state":
            self.status_var.set(event.message)
            if event.data.get("state") in (SESSION_STATE_COMPLETE, SESSION_STATE_FAILED, SESSION_STATE_CLOSED):
                self.start_button.configure(state="normal")
        if event.kind == "report":
            report = event.data.get("report") or {}
            if isinstance(report, dict):
                self.model.report_path = str(report.get("report_json", ""))
        if event.kind == "safe_stop":
            self.model.safety_stop_result = event.message

    def _poll(self) -> None:
        if self.session is not None:
            for event in self.session.drain_events():
                self._handle_event(event)
            if self.session.report is not None:
                self._show_results(self.session.results)
        if not self._closing:
            self.root.after(100, self._poll)

    def _show_results(self, results: list[Any]) -> None:
        if getattr(self, "_shown_result_count", 0) >= len(results):
            return
        for result in results[getattr(self, "_shown_result_count", 0):]:
            case_id = getattr(result, "case_id", "")
            stage = getattr(result, "stage", "")
            verdict = getattr(getattr(result, "verdict", ""), "value", getattr(result, "verdict", ""))
            detail = getattr(result, "detail", "")
            self.result_tree.insert("", "end", values=(case_id, stage, verdict, detail))
        self._shown_result_count = len(results)

    def _open_report_dir(self) -> None:
        if self.session is None or self.session.run_dir is None:
            self._log("尚未生成报告目录。")
            return
        try:
            os.startfile(str(self.session.run_dir))
        except Exception as exc:
            self._log("无法打开目录，请手工查看：" + str(exc))

    def _on_close(self) -> None:
        if self._closing:
            return
        if self.session is not None and self.session.is_running:
            self._closing = True
            self.session.safe_stop()
            self._log("正在安全关闭，会话仍在后台收尾。")
            self.root.after(100, self._finish_close)
            return
        self._closing = True
        self.root.destroy()

    def _finish_close(self) -> None:
        if self.session is not None and self.session.is_running:
            self.root.after(100, self._finish_close)
            return
        self.session.close(timeout=0)
        self.root.destroy()


def launch(*, config: GuiConfig | None = None) -> HardwareAcceptanceApp:
    """Create the desktop application and enter Tk's event loop."""
    app = HardwareAcceptanceApp(config=config)
    app.root.mainloop()
    return app


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="管道机器人硬件验收 Tkinter GUI")
    parser.add_argument("--port", help="串口名；不提供则使用模拟模式")
    parser.add_argument("--demo", action="store_true", help="显式使用模拟模式，不打开串口")
    parser.add_argument("--suite", choices=GUI_SUITES, default=DEFAULT_SUITE)
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--output-root", default="build/gui-runs")
    args = parser.parse_args(argv)
    if args.demo and args.port:
        parser.error("--demo 不能与 --port 同时使用")
    config = GuiConfig(demo=bool(args.demo or not args.port), port=args.port, baud=args.baud,
                       suite=args.suite, output_root=Path(args.output_root))
    launch(config=config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
