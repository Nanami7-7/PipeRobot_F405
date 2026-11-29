"""Threaded CLI communication engine, independent of firmware and serial hardware.

Only the TX scheduler writes to the transport. A timed-out wire request retains
its reservation until its exact terminal response arrives. Safety stops are the
only exception to that reservation; diagnostic acknowledgements are not.
"""
from __future__ import annotations

import collections
import copy
import math
import os
from pathlib import Path
import json
import socket
import struct
import tempfile
import threading
import time
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass, field
from urllib.parse import urlsplit
import warnings

from . import cli_contract
from .pipe_robot_serial_harness_stage2 import (
    ACK_ABORT, ACK_COMPLETE, ACK_NACK, ACK_NEXT, ALL_FRAGMENTS, COMMANDS,
    DIAG_DATA_MAX, DIAG_HEADER_LENGTH, DIAG_FLAG_FROM_STORAGE, Frame,
    StreamingParser, TYPE_DIAGNOSTIC, TYPE_REQUEST, TYPE_RESPONSE, TYPE_STATUS,
    encode_frame, validate_frame,
)


class SerialTransport:
    """Explicit hardware adapter; importing this module never imports pyserial."""

    def __init__(self, port, baud=115200):
        import serial  # Deliberately lazy: simulation requires no pyserial.

        warnings.warn(
            "Opening serial hardware: RTS/DTR are held inactive before open, but "
            "OS/drivers may briefly toggle these lines. Verify reset/enable wiring "
            "and secure the mechanism before connecting.", RuntimeWarning, stacklevel=2,
        )
        self._serial = serial.Serial(port=None, baudrate=baud, timeout=.05,
                                     write_timeout=.1, rtscts=False, dsrdtr=False)
        try:
            self._serial.rts = False
            self._serial.dtr = False
            self._serial.port = port
            self._serial.open()
            self._serial.rts = False
            self._serial.dtr = False
        except BaseException:
            self._serial.close()
            raise

    def read(self, size):
        return self._serial.read(size)

    def write(self, data):
        return self._serial.write(data)

    def close(self):
        self._serial.close()


class SocketTransport:
    """Bounded socket adapter; only literal IPv4 loopback URLs are accepted."""

    def __init__(self, url):
        parsed = urlsplit(url)
        if (parsed.scheme != "socket" or parsed.hostname != "127.0.0.1"
                or parsed.username is not None or parsed.password is not None
                or parsed.path or parsed.query or parsed.fragment
                or parsed.port is None or not 1 <= parsed.port <= 65535):
            raise ValueError("expected socket://127.0.0.1:port")
        self._socket = socket.create_connection(("127.0.0.1", parsed.port), timeout=.1)
        self._socket.settimeout(.05)
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def read(self, size):
        try:
            data = self._socket.recv(size)
        except socket.timeout:
            return b""
        if not data:
            raise ConnectionError("socket peer disconnected")
        return data

    def write(self, data):
        # One deadline for the entire frame, not a new deadline for every chunk.
        # Leave the shared socket timeout untouched while RX is using it.
        deadline = time.monotonic() + .1
        view = memoryview(data)
        while view:
            if time.monotonic() >= deadline:
                raise TimeoutError("socket write deadline exceeded")
            sent = self._socket.send(view)
            if sent <= 0:
                raise ConnectionError("socket write made no progress")
            view = view[sent:]
        return len(data)

    def close(self):
        try:
            self._socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._socket.close()


class _ReadOnlySafety:
    """No safety policy must never imply permission to enable/move a mechanism."""

    def check_request(self, command, axis, payload):
        if command in cli_contract.MOTION_COMMANDS:
            raise PermissionError("motion requires an explicit armed safety policy")

    def revoke(self, reason):
        pass

    def check_deadline(self):
        return False


@dataclass
class _Ack:
    stream_id: int
    kind: int
    index: int
    generation: int


@dataclass
class _Pending:
    frame: Frame
    deadline: float
    generation: int
    ack: _Ack | None = None
    sent: bool = False
    write_finished: bool = False
    early_response: Frame | None = None
    early_received_at: float | None = None
    done: threading.Event = field(default_factory=threading.Event)
    response: Frame | None = None
    error: Exception | None = None


@dataclass
class _AuditTicket:
    """Worker acknowledgements, never waited on by a protocol thread."""
    logged: threading.Event = field(default_factory=threading.Event)
    delivered: threading.Event = field(default_factory=threading.Event)


@dataclass
class _Diagnostic:
    stream_id: int
    total: int
    storage_flag: int
    generation: int
    last_received: float
    fragments: list[bytes] = field(default_factory=list)
    persisting: bool = False
    result: dict | None = None


class ProtocolClient:
    HEARTBEAT_PERIOD = .1
    HEARTBEAT_MAX_GAP = .2
    EVENT_LIMIT = 1000
    DIAGNOSTIC_MAX_LENGTH = 386  # Schema 2, including trailer; at most 8 fragments.
    DIAGNOSTIC_IDLE_TIMEOUT = 5.0
    CLOSE_TIMEOUT = .5
    LOG_QUEUE_LIMIT = 2048
    CALLBACK_QUEUE_LIMIT = 2048
    AUDIT_PROGRESS_TIMEOUT = .5

    def __init__(self, transport, output_dir: Path, response_timeout=2.0,
                 heartbeat=True, safety=None, event_sink=None, clock=time.monotonic):
        if not math.isfinite(response_timeout) or response_timeout <= 0:
            raise ValueError("response_timeout must be finite and positive")
        self.transport = transport
        self.output_dir = Path(output_dir)
        self.response_timeout = response_timeout
        self.heartbeat = heartbeat
        self.safety = safety if safety is not None else _ReadOnlySafety()
        self.event_sink = event_sink
        self.clock = clock
        self.statuses: dict[int, Frame] = {}
        self._axis4_last_valid = None
        self._axis4_valid_frame = None
        self.diagnostics: list[dict] = []
        self.events: list[dict] = []
        self.healthy = False
        self._cv = threading.Condition(threading.RLock())
        self._entry_lock = threading.Lock()
        self._close_lock = threading.Lock()
        self._event_lock = threading.RLock()
        self._event_cv = threading.Condition(self._event_lock)
        self._started = False
        self._closing = False
        self._closed = False
        self._shutdown = False
        self._disconnected = False
        self._fatal = False
        self._silence = False
        # A stop immediately blocks new motion admissions locally.  The gate
        # revoke itself is dispatched asynchronously because SafetyGate shares
        # its RLock with send_guard and emergency_stop must not wait for it.
        self._motion_blocked = False
        self._revoke_pending = False
        self._revoke_serial = 0
        self._generation = 0
        self._sequence = 0
        self._pending: _Pending | None = None
        self._normal: _Pending | None = None
        self._stops = collections.deque()
        self._stop_drained = threading.Event()
        self._stop_drained.set()
        self._stop_batch = 0
        self._stop_results = {}
        self._stop_protocol_ok = {}
        self._stop_outstanding = {}
        self._stop_failed = False
        self._acks: collections.deque[_Ack] = collections.deque()
        self._diag: _Diagnostic | None = None
        self._retired_streams = collections.deque(maxlen=32)
        self._persist_tasks = collections.deque(maxlen=1)
        self._persist_results = collections.deque()
        self._diagnostic_cursor = 0
        self._last_heartbeat = 0.0
        self._next_heartbeat = 0.0
        self._gap_revoked = False
        self._deadline_revoked = False
        self._logs = {}
        self._logging_failed = False
        self._logging_complete = False
        self._log_queue = collections.deque()
        self._callback_queue = collections.deque()
        self._log_active_since = None
        self._callback_active_since = None
        self._audit_stopping = False
        self._logs_drained = threading.Event()
        self._callbacks_drained = threading.Event()
        self._audit_waits = collections.deque()
        self._threads: list[threading.Thread] = []

    @property
    def logging_complete(self) -> bool:
        """True only after bounded close completed the entire accepted audit.

        False during operation, and permanently false after overflow, worker or
        callback failure/timeout, or incomplete shutdown. Late workers cannot
        upgrade a failed close to success.
        """
        return self._logging_complete

    @property
    def ordinary_unresolved(self) -> bool:
        with self._cv:
            return self._pending is not None

    def start(self):
        with self._cv:
            if self._closed or self._closing:
                raise RuntimeError("client is closed")
            if self._started:
                return
            self._started = True
            self.healthy = True
            self._last_heartbeat = self.clock()
            self._next_heartbeat = self._last_heartbeat
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self._logs["raw"] = (self.output_dir / "raw.jsonl").open("a", encoding="utf-8")
            self._logs["events"] = (self.output_dir / "events.jsonl").open("a", encoding="utf-8")
        except Exception as exc:
            self._audit_failure(f"log_open_failed: {exc}")
        for name, target in (("protocol-log", self._logging_loop),
                             ("protocol-callback", self._callback_loop),
                             ("protocol-rx", self._rx_loop),
                             ("protocol-tx", self._tx_loop),
                             ("protocol-persistence", self._persistence_loop)):
            thread = threading.Thread(name=name, target=target, daemon=True)
            self._threads.append(thread)
            thread.start()
        self._record("started")

    def _new_frame_locked(self, command, axis=0, payload=b""):
        # Never reuse a wire identity in one connection: even very late replies
        # cannot alias a newer request when the 16-bit counter would wrap.
        if self._sequence >= 0xFFFF:
            raise RuntimeError("sequence space exhausted; reconnect before reuse")
        self._sequence += 1
        return Frame(TYPE_REQUEST, self._sequence, command, axis, payload)

    def _check_safety(self, command, axis, payload):
        if self.safety.check_request(command, axis, payload) is False:
            raise PermissionError("safety policy rejected request")

    @contextmanager
    def _send_guard(self, command, axis, payload):
        """Use the policy's linearized final-check/write guard when present.

        SafetyGate owns the real atomicity: its context holds the gate lock
        across the caller's bounded write and calls record_sent only after the
        write returns successfully.  The fallback is retained solely for old
        test doubles and deliberately does not claim the same concurrency
        guarantee as SafetyGate.
        """
        guard = getattr(self.safety, "send_guard", None)
        if guard is not None:
            with guard(command, axis, payload):
                yield
            return
        self._check_safety(command, axis, payload)
        try:
            yield
        except BaseException:
            raise
        else:
            record_sent = getattr(self.safety, "record_sent", None)
            if record_sent is not None:
                record_sent(command, axis, payload)

    def request(self, command: int, axis=0, payload=b"", timeout=None) -> Frame:
        duration = self.response_timeout if timeout is None else timeout
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("timeout must be finite and positive")
        if command == COMMANDS["HEARTBEAT"]:
            raise ValueError("HEARTBEAT is one-way and belongs to the scheduler")
        payload = bytes(payload)
        validate_frame(Frame(TYPE_REQUEST, 0, command, axis, payload))
        if not self._entry_lock.acquire(blocking=False):
            raise RuntimeError("another request is already in progress")
        try:
            self._check_safety(command, axis, payload)
            with self._cv:
                if not self._started or self._closing or self._closed:
                    raise RuntimeError("client is not running")
                if command in cli_contract.MOTION_COMMANDS:
                    # A successful preflight is not enough to cross a stop
                    # boundary: a revoke may still be waiting on SafetyGate's
                    # lock.  After the worker has completed, a newly
                    # re-authorized request may clear the local latch.
                    if self._revoke_pending or self._stops or self._stop_outstanding:
                        raise RuntimeError("motion blocked while stop/revocation is pending")
                    if self._motion_blocked:
                        if self._stop_failed:
                            raise RuntimeError("motion blocked after failed stop")
                        self._motion_blocked = False
                if self._silence or self._disconnected or self._fatal or self._logging_failed:
                    raise RuntimeError("transmission is unavailable")
                if self._pending is not None and (
                        self._pending.ack is None or self._pending.done.is_set()):
                    raise RuntimeError("ordinary request remains unresolved")
                pending = _Pending(self._new_frame_locked(command, axis, payload),
                                   self.clock() + duration, self._generation)
                self._normal = pending
                self._cv.notify_all()
            if not pending.done.wait(duration):
                self._timeout_pending(pending)
            if pending.error is not None:
                raise pending.error
            if pending.response is None:
                raise RuntimeError("request was cancelled")
            return pending.response
        finally:
            self._entry_lock.release()

    def _cancel_normal_locked(self, reason):
        if self._normal is not None:
            self._normal.error = RuntimeError(reason)
            self._normal.done.set()
            self._normal = None

    def _invalidate_locked(self, reason, abort=True):
        self._generation += 1
        self._cancel_normal_locked(reason)
        self._acks.clear()
        self._persist_tasks.clear()
        self._audit_waits.clear()
        if self._diag is not None:
            stream_id = self._diag.stream_id
            self._retired_streams.append(stream_id)
            if abort and not self._disconnected and not self._closing:
                self._acks.append(_Ack(stream_id, ACK_ABORT, ALL_FRAGMENTS, self._generation))
            self._diag = None
        # A request already on the wire remains reserved, even if cancelled.
        if self._pending is not None and self._pending.error is None:
            self._pending.error = RuntimeError(reason)
            self._pending.done.set()
        self._cv.notify_all()

    def _revoke(self, reason, serial):
        try:
            self.safety.revoke(reason)
        except Exception:
            # A broken policy cannot authorize additional traffic.  Do not
            # recurse through _fault/emergency_stop from this worker.
            with self._cv:
                self._fatal = True
                self.healthy = False
                self._revoke_pending = False
                self._cv.notify_all()
            return
        with self._cv:
            if serial == self._revoke_serial:
                self._revoke_pending = False
                self._cv.notify_all()

    def _schedule_revoke(self, reason):
        with self._cv:
            self._revoke_serial += 1
            serial = self._revoke_serial
            self._revoke_pending = True
        completed = False
        try_revoke = getattr(self.safety, "try_revoke", None)
        if try_revoke is not None:
            try:
                completed = bool(try_revoke(reason))
            except Exception:
                completed = False
        elif getattr(self.safety, "send_guard", None) is None:
            # Compatibility for simple offline safety doubles.  They have no
            # production send gate that could be held by a bounded write.
            try:
                self.safety.revoke(reason)
                completed = True
            except Exception:
                completed = False
        if completed:
            with self._cv:
                if serial == self._revoke_serial:
                    self._revoke_pending = False
                    self._cv.notify_all()
            return
        worker = threading.Thread(name="protocol-revoke", target=self._revoke,
                                  args=(reason, serial), daemon=True)
        worker.start()

    def emergency_stop(self, reason) -> None:
        """Enqueue only: never perform transport I/O or await an ordinary ACK."""
        with self._cv:
            if self._closed:
                return
            self._invalidate_locked(str(reason))
            self._motion_blocked = True
            self._revoke_pending = True
            if not self._stops and not self._disconnected:
                self._stop_batch += 1
                self._stop_results = {}
                self._stop_protocol_ok = {}
                self._stop_failed = False
                self._stops.extend((COMMANDS["AUX_STOP"], COMMANDS["STOP_ALL"]))
                self._stop_drained.clear()
            self._cv.notify_all()
        # Never acquire SafetyGate's RLock on the caller's emergency path.
        self._schedule_revoke(str(reason))

    def wait_stops(self, timeout=2.0) -> bool:
        """True only when both stop terminals are protocol-complete for this batch.

        A four-axis STOP_ALL whose only nonzero per-axis result is axis 4
        ``NOT_CONFIGURED`` is protocol-complete: the formal axis exists, and the
        device explicitly reported that it cannot perform the operation.  This
        exception is deliberately not physical or driver-stop evidence.
        """
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("stop timeout must be finite and nonnegative")
        deadline = time.monotonic() + timeout
        with self._cv:
            batch = self._stop_batch
            if batch == 0:
                return False
            while True:
                if batch != self._stop_batch or self._stop_failed or self._closed or self._disconnected or self._silence:
                    return False
                if self._stop_drained.is_set() and len(self._stop_protocol_ok) == 2:
                    return all(self._stop_protocol_ok.values())
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cv.wait(remaining)
        self._record("stop_wait_timeout", batch_id=batch, timeout=timeout)
        return False

    def set_tx_silence(self, enabled: bool):
        with self._cv:
            changed = self._silence != bool(enabled)
            self._silence = bool(enabled)
            self._cv.notify_all()
        if changed and enabled:
            self.emergency_stop("TX silence enabled")
        if changed:
            self._record("tx_silence", enabled=bool(enabled))

    def wait_diagnostic(self, timeout=5) -> dict | None:
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("diagnostic timeout must be finite and nonnegative")
        deadline = time.monotonic() + timeout
        with self._cv:
            while self._diagnostic_cursor >= len(self.diagnostics):
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self._closing or self._closed or self._disconnected:
                    return None
                self._cv.wait(remaining)
            result = self.diagnostics[self._diagnostic_cursor]
            self._diagnostic_cursor += 1
            return result

    @staticmethod
    def _frame_fields(frame):
        return dict(frame_type=frame.frame_type, sequence=frame.sequence,
                    command=frame.command, axis=frame.axis, payload_hex=frame.payload.hex())

    def _record(self, kind, *, durable=False, ticket=None, **fields):
        """Append ordered evidence and enqueue; no disk I/O or user callback.

        True means accepted, NOT flushed/durable. Tickets acknowledge worker
        completion asynchronously. Callbacks are ordered observers, not a TX
        authorization hook; diagnostic milestones additionally await delivery.
        """
        failure = None
        with self._event_cv:
            event = dict(timestamp=self.clock(), kind=kind, **fields)
            self.events.append(event)
            del self.events[:-self.EVENT_LIMIT]
            accepted = (self._started and not self._logging_failed
                        and not self._closed and not self._audit_stopping)
            if accepted:
                if len(self._log_queue) >= self.LOG_QUEUE_LIMIT:
                    failure = "log_queue_overflow"
                elif self.event_sink is not None and len(self._callback_queue) >= self.CALLBACK_QUEUE_LIMIT:
                    failure = "callback_queue_overflow"
                else:
                    # Neither the external observer nor callers may mutate the
                    # pending on-disk snapshot through nested diagnostic dicts.
                    snapshot = copy.deepcopy(event)
                    enqueued = time.monotonic()
                    self._log_queue.append((snapshot, durable, ticket, enqueued))
                    if self.event_sink is not None:
                        self._callback_queue.append((copy.deepcopy(snapshot), ticket, enqueued))
                    elif ticket is not None:
                        ticket.delivered.set()
                    self._event_cv.notify_all()
        if failure is not None:
            self._audit_failure(failure)
            return False
        return accepted

    def _audit_failure(self, reason):
        # Latch before fault recording: a full/failed queue must not recursively
        # re-enter its own failure path or call an already failing observer.
        with self._event_cv:
            if self._logging_failed:
                return
            self._logging_failed = True
            self._logging_complete = False
            self.event_sink = None
            self._log_queue.clear()
            self._callback_queue.clear()
            self._event_cv.notify_all()
        # Publish the stop batch before exposing failed audit health. Otherwise
        # a waiter observing log_healthy=False can race batch creation.
        self._fault(reason, fatal=True)
        self._mark_log_unhealthy()

    def _check_audit_health(self):
        now = time.monotonic()  # Worker deadlines are real time, not wire clock.
        failure = None
        with self._event_cv:
            if self._logging_failed or self._audit_stopping:
                return
            for name, active, queue in (("log", self._log_active_since, self._log_queue),
                                        ("callback", self._callback_active_since, self._callback_queue)):
                if ((active is not None and now - active > self.AUDIT_PROGRESS_TIMEOUT)
                        or (queue and now - queue[0][-1] > self.AUDIT_PROGRESS_TIMEOUT)):
                    failure = f"{name}_progress_timeout"
                    break
        if failure:
            self._audit_failure(failure)

    def _logging_loop(self):
        try:
            while True:
                with self._event_cv:
                    while not self._log_queue and not self._audit_stopping:
                        self._event_cv.wait()
                    if not self._log_queue:
                        break
                    event, durable, ticket, _ = self._log_queue.popleft()
                    self._log_active_since = time.monotonic()
                try:
                    line = json.dumps(event, ensure_ascii=True, allow_nan=False) + "\n"
                    raw_kinds = ("tx_attempt", "tx_raw", "tx_cancelled", "tx_failed", "rx_raw")
                    for key in (("raw", "events") if event["kind"] in raw_kinds else ("events",)):
                        log = self._logs.get(key)
                        if log is not None:
                            if log.write(line) != len(line):
                                raise OSError("short audit log write")
                            log.flush()
                    if durable:
                        for log in self._logs.values():
                            log.flush()
                            os.fsync(log.fileno())
                    if ticket is not None:
                        ticket.logged.set()
                except BaseException as exc:
                    # A worker-local SystemExit/KeyboardInterrupt is also an
                    # incomplete audit, not a normal drained worker exit.
                    self._audit_failure(f"log_write_failed: {exc}")
                finally:
                    with self._event_cv:
                        self._log_active_since = None
                with self._cv:
                    self._cv.notify_all()
        finally:
            # This worker alone owns file I/O/close. A caller timing out never
            # touches a descriptor that may still be inside write/fsync.
            for log in self._logs.values():
                try:
                    if not self._logging_failed:
                        log.flush()
                        os.fsync(log.fileno())
                except BaseException as exc:
                    self._audit_failure(f"log_finalize_failed: {exc}")
                finally:
                    try:
                        log.close()
                    except BaseException as exc:
                        self._audit_failure(f"log_close_failed: {exc}")
            self._logs_drained.set()
            with self._cv:
                self._cv.notify_all()

    def _callback_loop(self):
        try:
            while True:
                with self._event_cv:
                    while not self._callback_queue and not self._audit_stopping:
                        self._event_cv.wait()
                    if not self._callback_queue:
                        return
                    event, ticket, _ = self._callback_queue.popleft()
                    sink = self.event_sink
                    self._callback_active_since = time.monotonic()
                try:
                    if sink is not None:
                        sink(event)
                    if ticket is not None:
                        ticket.delivered.set()
                except BaseException as exc:
                    self._audit_failure(f"event_sink_failed: {exc}")
                finally:
                    with self._event_cv:
                        self._callback_active_since = None
                with self._cv:
                    self._cv.notify_all()
        finally:
            self._callbacks_drained.set()

    def _mark_log_unhealthy(self):
        if hasattr(self.safety, "log_healthy"):
            self.safety.log_healthy = False

    def _fault(self, reason, *, fatal=False, disconnect=False):
        with self._cv:
            self.healthy = False
            self._fatal |= fatal
            self._disconnected |= disconnect
        self.emergency_stop(reason)
        self._record("fault", reason=reason)

    def _timeout_pending(self, pending):
        with self._cv:
            if pending.done.is_set():
                return
            pending.error = TimeoutError("ordinary response deadline exceeded")
            pending.done.set()
            if self._normal is pending:  # Not transmitted: no wire identity to reserve.
                self._normal = None
            self._cv.notify_all()
        self._fault("ordinary response timeout")

    def _queue_ack_locked(self, stream_id, kind, index, generation):
        ack = _Ack(stream_id, kind, index, generation)
        if ack in self._acks or (self._pending is not None and self._pending.ack == ack):
            return
        self._acks.append(ack)
        self._cv.notify_all()

    def _diagnostic_failure(self, reason, stream_id=None):
        self._fault(f"diagnostic_failed: {reason}")
        if stream_id:
            with self._cv:
                self._retired_streams.append(stream_id)
                if not self._disconnected and not self._closing:
                    self._queue_ack_locked(stream_id, ACK_ABORT, ALL_FRAGMENTS, self._generation)

    def _receive_diagnostic(self, frame):
        _, flags, stream_id, index, total, _, _ = struct.unpack_from("<BBHHHBB", frame.payload)
        data = frame.payload[DIAG_HEADER_LENGTH:]
        failure = None
        with self._cv:
            if self._silence or self._closing or self._fatal:
                return
            if stream_id in self._retired_streams:
                return
            if total > math.ceil(self.DIAGNOSTIC_MAX_LENGTH / DIAG_DATA_MAX):
                failure = "too many V1 fragments"
            elif self._diag is None:
                self._diag = _Diagnostic(stream_id, total, flags & DIAG_FLAG_FROM_STORAGE,
                                         self._generation, self.clock())
            diag = self._diag
            if failure is None and diag is not None:
                if (stream_id != diag.stream_id or total != diag.total
                        or flags & DIAG_FLAG_FROM_STORAGE != diag.storage_flag):
                    failure = "diagnostic identity changed"
                else:
                    diag.last_received = self.clock()
                    expected = len(diag.fragments)
                    if index > expected:
                        self._queue_ack_locked(stream_id, ACK_NACK, expected, diag.generation)
                    elif index < expected:
                        if diag.fragments[index] != data:
                            failure = "conflicting duplicate diagnostic fragment"
                        elif not diag.persisting:
                            self._queue_ack_locked(stream_id, ACK_NEXT, expected, diag.generation)
                    elif sum(map(len, diag.fragments)) + len(data) > self.DIAGNOSTIC_MAX_LENGTH:
                        failure = "diagnostic V1 length exceeded"
                    else:
                        diag.fragments.append(data)
                        if len(diag.fragments) == total:
                            diag.persisting = True
                            self._persist_tasks.append((diag, b"".join(diag.fragments)))
                            self._cv.notify_all()
                        else:
                            self._queue_ack_locked(stream_id, ACK_NEXT, expected + 1, diag.generation)
        if failure is not None:
            self._diagnostic_failure(failure, stream_id)

    @staticmethod
    def _validate_terminal(frame):
        """Harness framing validation is not enough to prove command success."""
        if len(frame.payload) < 2:
            raise ValueError("terminal requires a u16 result")
        result = struct.unpack_from("<H", frame.payload)[0]
        if frame.command == COMMANDS["STOP_ALL"]:
            cli_contract.decode_stop_all(frame)
        elif frame.command == COMMANDS["GET_STATUS"]:
            cli_contract.decode_status(frame)
        elif frame.command == COMMANDS["GET_AUX_STATUS"]:
            cli_contract.decode_aux_status(frame)
        elif result:
            if len(frame.payload) != 2:
                raise ValueError("failed terminal requires result only")
        elif frame.command == COMMANDS["GET_DEVICE_INFO"]:
            cli_contract.decode_device_info(frame)
        elif frame.command in (COMMANDS["GET_MODE"], COMMANDS["SET_MODE"]):
            if len(frame.payload) != 3 or frame.payload[2] not in (0, 1, 4, 5):
                raise ValueError("invalid mode terminal")
        elif frame.command == COMMANDS["GET_REBOOT_DIAGNOSTIC"]:
            if len(frame.payload) != 9:
                raise ValueError("invalid diagnostic summary terminal")
        elif len(frame.payload) != 2:
            raise ValueError("ordinary terminal requires result only")

    def _state_guard(self):
        guard = getattr(self.safety, "state_guard", None)
        return guard() if guard is not None else nullcontext()

    def _refresh_status_if_current(self, frame, decoded, predicate):
        """Refresh feedback with Gate -> client-state lock ordering.

        The predicate is checked while the SafetyGate state guard and client
        condition are both held, so a stale/unmatched response cannot seed or
        freshen safety state.  No path enters state_guard while holding _cv.
        """
        with self._state_guard():
            with self._cv:
                if not predicate():
                    return False
                refresh = getattr(self.safety, "refresh_status", None)
                if refresh is not None:
                    refresh(decoded)
                self.statuses[frame.axis] = frame
                if frame.axis == 4 and decoded["result"] == 0 and (decoded["data_valid"] or decoded["state_valid"]):
                    self._axis4_last_valid = self.clock()
                    self._axis4_valid_frame = frame
                return True

    def axis4_status(self):
        """Read-only observation; 500ms reports, stale at 1500ms without valid sampling."""
        with self._cv:
            stamp = getattr(self, "_axis4_last_valid", None)
            frame = getattr(self, "_axis4_valid_frame", None)
            age = None if stamp is None else max(0, self.clock() - stamp)
            stale = age is None or age >= 1.5
            decoded = cli_contract.decode_status(frame) if frame is not None else {"axis": 4}
            if stale:
                for key in (*cli_contract.DC_DATA_BITS, *cli_contract.DC_STATE_BITS):
                    decoded[key] = None
            return dict(decoded, stale=stale, age_ms=None if age is None else age * 1000,
                        last_valid=stamp)

    def _route_frame(self, frame):
        received_at = self.clock()
        try:
            validate_frame(frame)
            if frame.frame_type == TYPE_RESPONSE:
                self._validate_terminal(frame)
            decoded = None
            if frame.command == COMMANDS["GET_STATUS"] and frame.frame_type in (TYPE_RESPONSE, TYPE_STATUS):
                decoded = cli_contract.decode_status(frame)
        except Exception as exc:
            self._record("invalid_frame", error=str(exc), **self._frame_fields(frame))
            if frame.frame_type == TYPE_DIAGNOSTIC:
                stream_id = struct.unpack_from("<H", frame.payload, 2)[0] if len(frame.payload) >= 4 else None
                self._diagnostic_failure(str(exc), stream_id)
            return
        self._record("rx_frame", decoded=decoded, **self._frame_fields(frame))
        if frame.frame_type == TYPE_DIAGNOSTIC:
            self._receive_diagnostic(frame)
            return
        if frame.frame_type == TYPE_STATUS and decoded is not None:
            try:
                self._refresh_status_if_current(
                    frame, decoded,
                    lambda: not (self._closing or self._shutdown or self._disconnected or self._fatal))
            except Exception as exc:
                self._fault(f"safety_status_failed: {exc}", fatal=True)
        if frame.frame_type == TYPE_RESPONSE:
            self._route_response(frame, received_at=received_at)

    @staticmethod
    def _stop_terminal_protocol_ok(frame):
        """Classify the wire terminal without promoting it to physical evidence."""
        result = struct.unpack_from("<H", frame.payload)[0]
        if frame.command == COMMANDS["AUX_STOP"]:
            return result == 0 and len(frame.payload) == 2
        if frame.command != COMMANDS["STOP_ALL"]:
            return False
        try:
            decoded = cli_contract.decode_stop_all(frame)
        except Exception:
            return False
        if not decoded["executed"]:
            # The two-byte COMMAND_CANCELLED terminal proves that this stop
            # command was not executed; it cannot drain an emergency-stop batch.
            return False
        axis_results = decoded["axis_results"]
        if decoded["result"] == 0:
            return all(axis_results.get(axis) == 0 for axis in (1, 2, 3, 4))
        # Formal axis 4 is present but unconfigured in the current real-firmware
        # profile.  Accept that explicit per-axis result at the protocol layer
        # while retaining the nonzero aggregate and withholding physical proof.
        return (decoded["result"] == 0x000D
                and axis_results.get(4) == 0x0014
                and all(axis_results.get(axis) == 0 for axis in (1, 2, 3)))

    def _route_response(self, frame, *, received_at=None):
        """Resolve validated terminals only after the TX outcome is known."""
        if received_at is None:
            received_at = self.clock()
        decoded = (cli_contract.decode_status(frame)
                   if frame.command == COMMANDS["GET_STATUS"] else None)
        safety_failure = None
        response_timeout = False
        ack_failure = None
        diagnostic_candidate = None
        matched = False
        stop_evidence = None
        pending = None
        refresh_candidate = False
        early = False

        with self._cv:
            stop = self._stop_outstanding.pop((frame.sequence, frame.command, frame.axis), None)
            if stop is not None:
                stop_batch, _, _ = stop
                stop_result = struct.unpack_from("<H", frame.payload)[0]
                if stop_batch == self._stop_batch:
                    self._stop_results[frame.command] = stop_result
                    self._stop_protocol_ok[frame.command] = self._stop_terminal_protocol_ok(frame)
                    self._cv.notify_all()
                stop_evidence = dict(batch_id=stop_batch, result=stop_result)
                matched = True

            pending = self._pending
            if pending is not None and pending.sent and (
                    frame.sequence, frame.command, frame.axis) == (
                    pending.frame.sequence, pending.frame.command, pending.frame.axis):
                if not pending.write_finished:
                    if pending.early_response is None:
                        pending.early_response = frame
                        pending.early_received_at = received_at
                    early = True
                else:
                    matched = True
                    expired = received_at >= pending.deadline or self.clock() >= pending.deadline
                    if expired and not pending.done.is_set() and pending.error is None:
                        pending.error = TimeoutError("ordinary response deadline exceeded")
                        response_timeout = True
                    refresh_candidate = (decoded is not None and not expired
                                         and not pending.done.is_set()
                                         and pending.error is None
                                         and pending.generation == self._generation
                                         and not (self._closing or self._silence or self._disconnected
                                                  or self._fatal or self._shutdown))

        if early:
            if stop_evidence is not None:
                self._record("stop_response", **stop_evidence, **self._frame_fields(frame))
            return

        if refresh_candidate:
            try:
                refreshed = self._refresh_status_if_current(
                    frame, decoded,
                    lambda: (self._pending is pending and pending.sent and pending.write_finished
                             and not pending.done.is_set() and pending.error is None
                             and pending.generation == self._generation
                             and self.clock() < pending.deadline
                             and not (self._closing or self._silence or self._disconnected
                                      or self._fatal or self._shutdown)))
            except Exception as exc:
                safety_failure = exc
                refreshed = False
        else:
            refreshed = False

        if pending is not None and matched and self._pending_matches(pending, frame):
            with self._cv:
                # Re-read all state after the optional Gate refresh.  A stop,
                # silence, or disconnect that won the race must not publish a
                # positive status/diagnostic result.
                active = (not pending.done.is_set() and pending.error is None
                          and pending.generation == self._generation
                          and self.clock() < pending.deadline
                          and not (self._closing or self._silence or self._disconnected
                                   or self._fatal or self._shutdown))
                if safety_failure is not None:
                    pending.error = RuntimeError(f"safety_status_failed: {safety_failure}")
                    active = False
                if self._pending is pending:
                    self._pending = None
                pending.response = frame
                pending.done.set()
                if (active and (decoded is None or refreshed) and pending.ack is not None
                        and pending.ack.generation == self._generation):
                    if struct.unpack_from("<H", frame.payload)[0] != 0:
                        ack_failure = "diagnostic ACK rejected"
                    elif (pending.ack.kind == ACK_COMPLETE and self._diag is not None
                          and not self._closing and not self._silence
                          and not self._disconnected and not self._fatal):
                        diag = self._diag
                        if (diag.result is not None and diag.result.get("persisted") is True
                                and diag.stream_id == pending.ack.stream_id
                                and diag.generation == pending.ack.generation):
                            diagnostic_candidate = diag
                self._cv.notify_all()

        if safety_failure is not None:
            self._fault(f"safety_status_failed: {safety_failure}", fatal=True)
        if response_timeout:
            self._fault("ordinary response timeout")
        if stop_evidence is not None:
            self._record("stop_response", **stop_evidence, **self._frame_fields(frame))
        if frame.frame_type == TYPE_RESPONSE:
            self._record("response_matched" if matched else "response_unmatched",
                         **self._frame_fields(frame))
        if diagnostic_candidate is not None:
            diag = diagnostic_candidate
            ticket = _AuditTicket()
            accepted = self._record("diagnostic_complete", durable=True, ticket=ticket,
                                    diagnostic=diag.result, result=0, **self._frame_fields(frame))
            with self._cv:
                if accepted and self._diagnostic_current_locked(diag):
                    self._audit_waits.append((diag, "complete", diag.result, ticket))
                    self._cv.notify_all()
        if ack_failure:
            self._diagnostic_failure(ack_failure)

    def _pending_matches(self, pending, frame):
        with self._cv:
            return self._pending is pending and pending.sent and (
                frame.sequence, frame.command, frame.axis) == (
                pending.frame.sequence, pending.frame.command, pending.frame.axis)

    def _rx_loop(self):
        parser = StreamingParser()
        while not self._shutdown:
            try:
                data = self.transport.read(512)
                if not data:
                    # Serial timeout means no bytes, not disconnect.
                    with self._cv:
                        self._cv.wait(.005)
                    continue
                self._record("rx_raw", direction="rx", data_hex=bytes(data).hex())
                previous = parser.invalid_frames
                for frame in parser.feed(data):
                    self._route_frame(frame)
                if parser.invalid_frames != previous:
                    self._record("parser_invalid", count=parser.invalid_frames - previous)
            except Exception as exc:
                if not self._shutdown and not self._closing:
                    self._fault(f"read_failed: {exc}", disconnect=True)
                return

    def _persist_diagnostic(self, diag, blob):
        """Worker-only disk I/O; success means validate + fsync + atomic replace."""
        decoded = cli_contract.decode_diagnostic_blob(blob)
        target = self.output_dir / f"diagnostic-{diag.stream_id:04x}-{diag.generation}-{decoded['state_sequence']}.bin"
        fd, temp = tempfile.mkstemp(prefix=".diagnostic-", suffix=".tmp", dir=self.output_dir)
        try:
            with os.fdopen(fd, "wb") as file:
                if file.write(blob) != len(blob):
                    raise OSError("short diagnostic file write")
                file.flush()
                os.fsync(file.fileno())
            with self._cv:
                if diag.generation != self._generation or self._closing or self._silence:
                    raise RuntimeError("diagnostic persistence generation invalidated")
            os.replace(temp, target)
        finally:
            if os.path.exists(temp):
                os.unlink(temp)
        return dict(decoded, stream_id=diag.stream_id, path=str(target), persisted=True)

    def _persistence_loop(self):
        while True:
            with self._cv:
                while not self._persist_tasks and not self._shutdown:
                    self._cv.wait()
                if self._shutdown:
                    return
                diag, blob = self._persist_tasks.popleft()
            try:
                result, error = self._persist_diagnostic(diag, blob), None
            except Exception as exc:
                result, error = None, str(exc)
            with self._cv:
                self._persist_results.append((diag, result, error))
                self._cv.notify_all()

    def _process_persistence_results(self):
        with self._cv:
            results = list(self._persist_results)
            self._persist_results.clear()
        for diag, result, error in results:
            with self._cv:
                current = (self._diag is diag and diag.generation == self._generation
                           and not self._closing and not self._silence and not self._disconnected)
            if not current:
                self._record("diagnostic_persistence_stale", stream_id=diag.stream_id)
            elif error is not None:
                self._diagnostic_failure(error, diag.stream_id)
            else:
                ticket = _AuditTicket()
                accepted = self._record("diagnostic_persisted", ticket=ticket, diagnostic=result)
                with self._cv:
                    if accepted and self._diagnostic_current_locked(diag):
                        self._audit_waits.append((diag, "persisted", result, ticket))
                        self._cv.notify_all()

    def _diagnostic_current_locked(self, diag):
        return (self._diag is diag and diag.generation == self._generation
                and not (self._closing or self._silence or self._disconnected
                         or self._fatal or self._shutdown or self._logging_failed))

    def _process_audit_results(self):
        with self._cv:
            remaining = collections.deque()
            for diag, phase, result, ticket in self._audit_waits:
                if not self._diagnostic_current_locked(diag):
                    continue
                if not (ticket.logged.is_set() and ticket.delivered.is_set()):
                    remaining.append((diag, phase, result, ticket))
                    continue
                if phase == "persisted":
                    diag.result = result
                    # Real ordinary request: an unresolved slot still blocks it.
                    self._queue_ack_locked(diag.stream_id, ACK_COMPLETE, ALL_FRAGMENTS, diag.generation)
                else:
                    self.diagnostics.append(result)
                    self._retired_streams.append(diag.stream_id)
                    self._diag = None
                    self._cv.notify_all()
            self._audit_waits = remaining

    def _check_heartbeat_gap(self, now=None):
        with self._cv:
            expired = (self.heartbeat and not self._closing and not self._silence
                       and not self._gap_revoked
                       and (self.clock() if now is None else now) - self._last_heartbeat > self.HEARTBEAT_MAX_GAP)
            if expired:
                self._gap_revoked = True
        if expired:
            self._fault("heartbeat gap exceeded 200ms")
        return expired

    def _select_tx_locked(self, now):
        if self._silence or self._disconnected or self._shutdown:
            return None
        if self._stops:
            frame = self._new_frame_locked(self._stops.popleft())
            self._stop_outstanding[(frame.sequence, frame.command, frame.axis)] = (
                self._stop_batch, now + self.response_timeout, frame)
            return frame, None, "stop"
        if self._closing:
            return None
        if self.heartbeat and now >= self._next_heartbeat and not self._fatal:
            return self._new_frame_locked(COMMANDS["HEARTBEAT"]), None, "heartbeat"
        if self._pending is not None:
            return None
        while self._acks:
            ack = self._acks.popleft()
            if ack.generation != self._generation:
                continue
            frame = self._new_frame_locked(COMMANDS["ACK_REBOOT_DIAGNOSTIC"], payload=struct.pack("<HBH", ack.stream_id, ack.kind, ack.index))
            pending = _Pending(frame, now + self.response_timeout, self._generation, ack)
            self._pending = pending
            return frame, pending, "ordinary"
        if self._diag is None and self._normal is not None and not self._fatal:
            pending, self._normal = self._normal, None
            self._pending = pending
            return pending.frame, pending, "ordinary"
        return None

    def _send(self, frame, pending, kind):
        write_started = False
        full_write = False
        bookkeeping_failed = False
        count = None
        with self._cv:
            stop_batch = self._stop_batch
        try:
            raw = encode_frame(frame)
            timing = {}
            if pending is not None:
                timing["timeout_ms"] = max(.001, (pending.deadline - self.clock()) * 1000)
            elif kind == "stop":
                timing["timeout_ms"] = self.response_timeout * 1000
            self._record("tx_attempt", direction="tx_attempt", data_hex=raw.hex(),
                         **self._frame_fields(frame), **timing)
            self._check_audit_health()
            gap_before_write = kind != "stop" and self._check_heartbeat_gap()
            with self._cv:
                cancelled = (gap_before_write or self._shutdown or self._silence or self._disconnected
                             or (kind != "stop" and (self._closing or self._fatal or self._logging_failed))
                             or (pending is not None and (pending.done.is_set()
                                                        or pending.generation != self._generation)))
                if cancelled:
                    if pending is not None and not pending.sent and self._pending is pending:
                        self._pending = None
                        pending.error = RuntimeError("request cancelled before transmission")
                        pending.done.set()
                elif pending is not None:
                    # Reserve the exact wire identity before entering the
                    # SafetyGate.  RX may race a bounded write and is held as
                    # early_response until write_finished is known.
                    pending.sent = True
            if cancelled:
                self._record("tx_cancelled", direction="tx_cancelled", **self._frame_fields(frame))
                return

            # STOP frames intentionally bypass SafetyGate.  Every other frame
            # uses one atomic gate -> bounded write -> record_sent transaction.
            try:
                if kind == "stop":
                    write_started = True
                    count = self.transport.write(raw)
                    if count != len(raw):
                        raise OSError(f"short write: {count!r} of {len(raw)} bytes")
                    full_write = True
                    write_started = False
                else:
                    with self._send_guard(frame.command, frame.axis, frame.payload):
                        write_started = True
                        count = self.transport.write(raw)
                        if count != len(raw):
                            raise OSError(f"short write: {count!r} of {len(raw)} bytes")
                        full_write = True
                        write_started = False
            finally:
                if full_write:
                    # Actual TX evidence is emitted only after a complete
                    # write.  tx_attempt remains the admission attempt.
                    self._record("tx_raw", direction="tx", data_hex=raw.hex(),
                                 **self._frame_fields(frame), **timing)
                    self._record("tx_frame", **self._frame_fields(frame))

            sent_at = self.clock()
            gap = self._check_heartbeat_gap(sent_at)
            if kind == "heartbeat":
                with self._cv:
                    self._last_heartbeat = sent_at
                    self._next_heartbeat = sent_at + self.HEARTBEAT_PERIOD
                    if not gap:
                        self._gap_revoked = False
            if kind == "stop":
                self._record("stop_sent", batch_id=stop_batch, **self._frame_fields(frame))
                with self._cv:
                    if not self._stops:
                        self._stop_drained.set()
                        self._cv.notify_all()
        except Exception as exc:
            # A full write followed by record_sent failure is still an actual
            # TX, but the safety projection is no longer trustworthy.
            if full_write and kind != "stop":
                bookkeeping_failed = True
            if not full_write:
                self._record("tx_failed", direction="tx_failed", error=str(exc),
                             write_started=write_started, written_count=count,
                             **self._frame_fields(frame))
            if kind == "stop":
                with self._cv:
                    self._stop_failed = True
                    self._cv.notify_all()
                self._record("stop_failed", batch_id=stop_batch, error=str(exc), **self._frame_fields(frame))
            if pending is not None and not full_write and not write_started:
                with self._cv:
                    if self._pending is pending:
                        self._pending = None
                    pending.sent = False
                    pending.error = exc
                    pending.done.set()
            # An attempted/short write is ambiguous; retain its reservation.
            self._fault(f"transmit_failed: {exc}", disconnect=write_started,
                        fatal=bookkeeping_failed)
        finally:
            early_response = None
            early_received_at = None
            with self._cv:
                if pending is not None and pending.sent:
                    pending.write_finished = True
                    early_response = pending.early_response
                    early_received_at = pending.early_received_at
                    pending.early_response = None
                    pending.early_received_at = None
            if early_response is not None:
                self._route_response(early_response, received_at=early_received_at)

    def _tx_loop(self):
        while not self._shutdown:
            try:
                self._check_audit_health()
                self._process_persistence_results()
                self._process_audit_results()
                now = self.clock()
                if not self._closing:
                    expired = self.safety.check_deadline()
                    if expired and not self._deadline_revoked:
                        self._deadline_revoked = True
                        self._fault("motion safety deadline expired")
                    elif not expired:
                        self._deadline_revoked = False
                self._check_heartbeat_gap(now)
                with self._cv:
                    pending = self._pending
                    diag = self._diag
                    expired_stops = [(key, value) for key, value in self._stop_outstanding.items()
                                     if now >= value[1]]
                    for key, (batch, _, _) in expired_stops:
                        del self._stop_outstanding[key]
                        if batch == self._stop_batch:
                            self._stop_failed = True
                    if expired_stops:
                        self._cv.notify_all()
                for _, (batch, _, stop_frame) in expired_stops:
                    self._record("stop_timeout", batch_id=batch, **self._frame_fields(stop_frame))
                if pending is not None and not pending.done.is_set() and now >= pending.deadline:
                    self._timeout_pending(pending)
                if diag is not None and now - diag.last_received > self.DIAGNOSTIC_IDLE_TIMEOUT:
                    self._diagnostic_failure("diagnostic receive/persistence deadline exceeded", diag.stream_id)
                with self._cv:
                    selected = self._select_tx_locked(now)
                    if selected is None:
                        self._cv.wait(.01)
                if selected is not None:
                    self._send(*selected)
            except Exception as exc:
                self._fault(f"scheduler_failed: {exc}", fatal=True)
                # Including sequence exhaustion: do not busy-loop an unrecoverable scheduler.
                with self._cv:
                    self._cv.wait(.05)

    def close(self):
        if not self._close_lock.acquire(blocking=False):
            return
        try:
            if self._closed:
                return
            deadline = time.monotonic() + self.CLOSE_TIMEOUT
            with self._cv:
                self._closing = True
            self.emergency_stop("client closing")
            if self._started and not self._silence and not self._disconnected:
                self.wait_stops(min(.2, max(0, deadline - time.monotonic())))
            with self._cv:
                self._shutdown = True
                self._cv.notify_all()
            protocol_threads = [t for t in self._threads if t.name not in ("protocol-log", "protocol-callback")]
            for thread in protocol_threads:
                if thread is not threading.current_thread():
                    thread.join(max(0, deadline - time.monotonic()))
            with self._event_cv:
                self._closed = True
                self.healthy = False
                self._audit_stopping = True
                self._event_cv.notify_all()
            if not self._started:
                self._logs_drained.set()
                self._callbacks_drained.set()
            # Even a user-supplied transport.close cannot extend the absolute
            # shutdown budget. Normal bounded adapters finish immediately.
            def close_transport():
                try:
                    self.transport.close()
                except BaseException as exc:
                    self._audit_failure(f"transport_close_failed: {exc}")
            closer = threading.Thread(name="protocol-transport-close", target=close_transport, daemon=True)
            self._threads.append(closer)
            closer.start()
            for thread in self._threads:
                if thread is not threading.current_thread():
                    thread.join(max(0, deadline - time.monotonic()))
            with self._event_cv:
                complete = (self._logs_drained.is_set() and self._callbacks_drained.is_set()
                            and not self._log_queue and not self._callback_queue
                            and self._log_active_since is None and self._callback_active_since is None
                            and not any(t.is_alive() for t in self._threads))
            if not complete:
                self._audit_failure("audit_drain_timeout")
            with self._event_cv:
                self._logging_complete = complete and not self._logging_failed
        finally:
            self._close_lock.release()
