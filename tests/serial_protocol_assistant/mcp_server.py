"""Safe local stdio MCP bridge for the Pipe Robot acceptance client.

The bridge exposes observation and safety-stop operations only. It deliberately
has no raw-frame, motion-command, watchdog-clear, or diagnostic-clear tool.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
import threading
import time
import uuid

from .cli_client import ProtocolClient, SerialTransport
from .cli_contract import SUITES
from .cli_safety import SafetyGate
from .cli_scenarios import get_cases

PROTOCOL_VERSION = "2025-06-18"
SERVER_INFO = {"name": "pipe-robot-acceptance", "version": "1.0.0"}
MAX_OBSERVE_SECONDS = 5.0
MAX_CASES = 200


def _jsonable(value):
    try:
        json.dumps(value, ensure_ascii=False, allow_nan=False)
        return value
    except (TypeError, ValueError):
        return repr(value)


def _tool_schema(properties=None, required=None):
    return {"type": "object", "properties": properties or {},
            "required": required or [], "additionalProperties": False}


TOOLS = [
    {"name": "list_ports", "description": "列出可用串口；不打开端口。",
     "inputSchema": _tool_schema()},
    {"name": "start_session", "description": "连接设备并启动只读 bench 会话；不提供运动控制或看门狗触发操作。",
     "inputSchema": _tool_schema({
         "port": {"type": "string", "minLength": 1},
         "mode": {"type": "string", "enum": ["bench"], "default": "bench"}}, ["port"])},
    {"name": "session_status", "description": "读取当前会话状态，不发送设备命令。",
     "inputSchema": _tool_schema()},
    {"name": "list_cases", "description": "在有界数量内列出测试用例及风险/前置条件；不会执行测试。",
     "inputSchema": _tool_schema({
         "suite": {"type": "string", "enum": list(SUITES), "default": "full"},
         "limit": {"type": "integer", "minimum": 1, "maximum": MAX_CASES, "default": MAX_CASES}})},
    {"name": "observe", "description": "读取当前状态、事件和诊断摘要，不发送查询帧。",
     "inputSchema": _tool_schema()},
    {"name": "continue_observation", "description": "在有界时间内等待新事件；不发送设备命令。",
     "inputSchema": _tool_schema({"cursor": {"type": "integer", "minimum": 0},
                                  "timeout_s": {"type": "number", "minimum": 0, "maximum": MAX_OBSERVE_SECONDS}})},
    {"name": "safe_stop", "description": "显式请求 AUX_STOP 与 STOP_ALL，并等待协议级停止结果；不代表机械停车已验证。",
     "inputSchema": _tool_schema()},
    {"name": "get_session_logs", "description": "读取当前会话日志文件名和有界尾部；不接受路径参数。",
     "inputSchema": _tool_schema({"max_lines": {"type": "integer", "minimum": 1, "maximum": 200}})},
    {"name": "close_session", "description": "安全停止并关闭当前会话和串口。",
     "inputSchema": _tool_schema()},
]


class MCPServer:
    """Single-session, serialized, fail-closed MCP server."""

    def __init__(self, *, operator_token=None, client_factory=None, ports_provider=None,
                 log_root=None):
        # Retained for constructor compatibility only.  No public tool consumes a
        # token because the initial surface has no motion/watchdog/CLEAR action.
        del operator_token
        self._client_factory = client_factory or self._make_client
        self._ports_provider = ports_provider or self._list_serial_ports
        self._log_root = Path(log_root) if log_root else Path(tempfile.gettempdir()) / "pipe-robot-mcp-logs"
        self._lock = threading.RLock()
        self._session = None
        self._closed = False

    @staticmethod
    def _list_serial_ports():
        try:
            from serial.tools import list_ports
            return {"available": True, "ports": [
                {"device": p.device, "description": p.description, "hwid": p.hwid}
                for p in list_ports.comports()]}
        except ImportError:
            return {"available": False, "ports": [], "error": "pyserial is not installed"}

    def _make_client(self, *, port, mode, profile, output_dir):
        transport = SerialTransport(port)
        try:
            client = ProtocolClient(transport, output_dir, safety=SafetyGate(profile=profile, mode=mode))
            client.start()
            return client
        except BaseException:
            transport.close()
            raise

    @staticmethod
    def _result(payload, *, error=False):
        text = json.dumps(_jsonable(payload), ensure_ascii=False, allow_nan=False)
        return {"content": [{"type": "text", "text": text}], "isError": error}

    def _status_locked(self):
        s = self._session
        if not s:
            return {"active": False}
        c = s["client"]
        return {"active": True, "session_id": s["id"], "mode": s["mode"],
                "port": s["port"], "started_at": s["started_at"],
                "healthy": bool(getattr(c, "healthy", False)),
                "ordinary_unresolved": bool(getattr(c, "ordinary_unresolved", False)),
                "logging_complete": getattr(c, "logging_complete", None)}

    def _safe_stop_locked(self, s):
        c = s["client"]
        if c is None:
            return {"ok": False, "error": "NO_CLIENT"}
        try:
            c.emergency_stop("MCP safe_stop")
            confirmed = bool(c.wait_stops(2.2))
            return {"ok": confirmed, "protocol_stop_confirmed": confirmed,
                    "physical_stop_verified": False,
                    "message": "协议停止结果不等同于机械停车；若未停止请使用硬件急停。"}
        except Exception as exc:
            return {"ok": False, "error": "STOP_FAILED", "detail": str(exc),
                    "physical_stop_verified": False}

    def _close_locked(self):
        s, self._session = self._session, None
        if not s:
            return {"ok": True, "closed": False, "protocol_stop_confirmed": True,
                    "physical_stop_verified": False, "requires_emergency_stop": False}
        c = s.get("client")
        errors = []
        protocol_stop_confirmed = False
        if c is None:
            errors.append("stop: no client")
        else:
            try:
                c.emergency_stop("MCP session closing")
                protocol_stop_confirmed = bool(c.wait_stops(2.2))
                if not protocol_stop_confirmed:
                    errors.append("stop: protocol stop not confirmed")
            except Exception as exc:
                errors.append(f"stop: {exc}")
            try:
                c.close()
            except Exception as exc:
                errors.append(f"close: {exc}")
        return {"ok": not errors and protocol_stop_confirmed, "closed": True,
                "errors": errors, "protocol_stop_confirmed": protocol_stop_confirmed,
                "physical_stop_verified": False,
                "requires_emergency_stop": not protocol_stop_confirmed}

    def _tool(self, name, a):
        if not isinstance(a, dict):
            return self._result({"ok": False, "error": "INVALID_ARGUMENTS"}, error=True)
        with self._lock:
            if self._closed and name != "list_ports":
                return self._result({"ok": False, "error": "SERVER_CLOSED"}, error=True)
            if name == "list_ports":
                return self._result(self._ports_provider())
            if name == "start_session":
                if self._session:
                    return self._result({"ok": False, "error": "SESSION_EXISTS"}, error=True)
                port = a.get("port")
                mode = a.get("mode", "bench")
                if not isinstance(port, str) or not port.strip():
                    return self._result({"ok": False, "error": "INVALID_ARGUMENTS"}, error=True)
                if mode != "bench":
                    # Keep the rejection in dispatch as well as the JSON schema:
                    # a caller must not bypass the public MCP surface by hand.
                    return self._result({"ok": False, "error": "MOTION_NOT_EXPOSED"}, error=True)
                profile = None
                ports = self._ports_provider()
                if not ports.get("available"):
                    return self._result({"ok": False, "error": "PYSERIAL_UNAVAILABLE", "detail": ports.get("error")}, error=True)
                known = {p.get("device") for p in ports.get("ports", [])}
                if port not in known:
                    return self._result({"ok": False, "error": "PORT_NOT_FOUND", "ports": sorted(x for x in known if x)}, error=True)
                sid = uuid.uuid4().hex
                out = self._log_root / sid
                try:
                    client = self._client_factory(port=port, mode=mode, profile=profile, output_dir=out)
                except Exception as exc:
                    return self._result({"ok": False, "error": "CONNECT_FAILED", "detail": str(exc)}, error=True)
                self._session = {"id": sid, "mode": mode, "port": port,
                                "started_at": time.time(), "client": client,
                                "log_dir": out, "cursor": 0}
                return self._result({"ok": True, "session_id": sid, "mode": mode,
                                     "port": port, "motion_commands_exposed": False,
                                     "logs_directory": str(out)})
            if name == "session_status":
                return self._result(self._status_locked())
            if name == "list_cases":
                suite = a.get("suite", "full")
                limit = a.get("limit", MAX_CASES)
                if not isinstance(suite, str) or suite not in SUITES:
                    return self._result({"ok": False, "error": "INVALID_SUITE"}, error=True)
                if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= MAX_CASES:
                    return self._result({"ok": False, "error": "INVALID_LIMIT"}, error=True)
                try:
                    cases = get_cases(suite)
                except ValueError as exc:
                    return self._result({"ok": False, "error": "INVALID_SUITE", "detail": str(exc)}, error=True)
                selected = cases[:limit]
                return self._result({"suite": suite, "cases": [
                    {"case_id": c.case_id, "title": c.title, "risk": c.risk,
                     "stage": c.stage, "purpose": c.purpose,
                     "preconditions": c.preconditions, "evidence": c.evidence}
                    for c in selected],
                    "total_cases": len(cases), "truncated": len(selected) < len(cases)})
            if name in ("observe", "continue_observation"):
                s = self._session
                if not s:
                    return self._result({"ok": False, "error": "NO_SESSION"}, error=True)
                cursor = a.get("cursor", s["cursor"])
                if isinstance(cursor, bool) or not isinstance(cursor, int) or cursor < 0:
                    return self._result({"ok": False, "error": "INVALID_CURSOR"}, error=True)
                timeout = a.get("timeout_s", 0 if name == "observe" else 1)
                if (isinstance(timeout, bool) or not isinstance(timeout, (int, float))
                        or not math.isfinite(timeout) or timeout < 0 or timeout > MAX_OBSERVE_SECONDS):
                    return self._result({"ok": False, "error": "INVALID_TIMEOUT"}, error=True)
                deadline = time.monotonic() + timeout
                while True:
                    c = s["client"]
                    events = list(getattr(c, "events", []))
                    diagnostics = list(getattr(c, "diagnostics", []))
                    if len(events) > cursor or time.monotonic() >= deadline:
                        s["cursor"] = len(events)
                        return self._result({"cursor": len(events), "events": _jsonable(events[cursor:]),
                                             "diagnostics": _jsonable(diagnostics), "status": self._status_locked()})
                    self._lock.release()
                    try:
                        time.sleep(min(.05, max(0, deadline-time.monotonic())))
                    finally:
                        self._lock.acquire()
                    if self._session is not s:
                        return self._result({"ok": False, "error": "SESSION_CLOSED"}, error=True)
            if name == "safe_stop":
                if not self._session:
                    return self._result({"ok": False, "error": "NO_SESSION"}, error=True)
                return self._result(self._safe_stop_locked(self._session))
            if name == "get_session_logs":
                s = self._session
                if not s:
                    return self._result({"ok": False, "error": "NO_SESSION"}, error=True)
                max_lines = a.get("max_lines", 50)
                if isinstance(max_lines, bool) or not isinstance(max_lines, int) or not 1 <= max_lines <= 200:
                    return self._result({"ok": False, "error": "INVALID_LIMIT"}, error=True)
                files = {}
                for filename in ("events.jsonl", "raw.jsonl"):
                    path = s["log_dir"] / filename
                    try:
                        lines = path.read_text(encoding="utf-8").splitlines()
                        files[filename] = lines[-max_lines:]
                    except FileNotFoundError:
                        files[filename] = []
                    except Exception as exc:
                        files[filename] = {"read_error": str(exc)}
                return self._result({"session_id": s["id"], "files": files})
            if name == "close_session":
                return self._result(self._close_locked())
            return self._result({"ok": False, "error": "UNKNOWN_TOOL"}, error=True)

    def handle(self, message):
        if not isinstance(message, dict) or message.get("jsonrpc") != "2.0" or not isinstance(message.get("method"), str):
            return self._rpc_error(message.get("id") if isinstance(message, dict) else None, -32600, "Invalid Request")
        method, params, request_id = message["method"], message.get("params", {}), message.get("id")
        notification = "id" not in message
        if not isinstance(params, dict):
            return None if notification else self._rpc_error(request_id, -32602, "Invalid params")
        if method == "notifications/initialized":
            return None
        if method == "initialize":
            result = {"protocolVersion": PROTOCOL_VERSION,
                      "capabilities": {"tools": {"listChanged": False}}, "serverInfo": SERVER_INFO}
        elif method == "ping":
            result = {}
        elif method == "tools/list":
            result = {"tools": TOOLS}
        elif method == "tools/call":
            name = params.get("name")
            if not isinstance(name, str) or not isinstance(params.get("arguments", {}), dict):
                return self._rpc_error(request_id, -32602, "Invalid params")
            tool_result = self._tool(name, params.get("arguments", {}))
            result = tool_result
        else:
            return None if notification else self._rpc_error(request_id, -32601, "Method not found")
        return None if notification else {"jsonrpc": "2.0", "id": request_id, "result": result}

    @staticmethod
    def _rpc_error(request_id, code, message):
        return {"jsonrpc": "2.0", "id": request_id, "error": {"code": code, "message": message}}

    def handle_line(self, line):
        try:
            message = json.loads(line)
        except (json.JSONDecodeError, TypeError):
            return self._rpc_error(None, -32700, "Parse error")
        return self.handle(message)

    def serve(self, input_stream=None, output_stream=None):
        import sys
        input_stream = input_stream or sys.stdin
        output_stream = output_stream or sys.stdout
        for line in input_stream:
            response = self.handle_line(line)
            if response is not None:
                output_stream.write(json.dumps(response, ensure_ascii=False, separators=(",", ":")) + "\n")
                output_stream.flush()
        with self._lock:
            self._close_locked()
            self._closed = True


def main():
    MCPServer().serve()


if __name__ == "__main__":
    main()
