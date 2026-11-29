"""Offline UI/report tests: no serial, sockets, hardware or production edits."""
from __future__ import annotations

import builtins
import io
import json
import struct
import tempfile
import unittest
import zlib
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tests.serial_protocol_assistant import cli_report as report, cli_ui as ui
from tests.serial_protocol_assistant import pipe_robot_serial_harness_stage2 as wire
from tests.serial_protocol_assistant.cli_contract import CaseResult, CaseSpec, Verdict


def case(verdict=Verdict.PASS, case_id='case.1', stage='sim', commands=()):
    return CaseResult(case_id, '中文测试用例', 'protocol', verdict, stage,
                      '中文证据详情', {'commands': list(commands)})


def status_frame(frame_type=wire.TYPE_RESPONSE, axis=1, sequence=7):
    # Zero feedback validity is deliberate: zero position/velocity is not valid.
    return wire.Frame(frame_type, sequence, wire.COMMANDS['GET_STATUS'], axis,
                      struct.pack('<HHHHIqqiii', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))


class FakeClient:
    stage = 'sim'

    def __init__(self):
        self.requests = []
        self.stops = []
        self.next_response = None
        self.clear_response_payloads = {}

    def request(self, command, axis=0, payload=b''):
        self.requests.append((command, axis, payload))
        if self.next_response is not None:
            return self.next_response
        if command == wire.COMMANDS['GET_STATUS']:
            return status_frame(axis=axis)
        data = b'\x00\x00'
        if command == wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC']:
            action = struct.unpack('<HB', payload)[1]
            data = self.clear_response_payloads.get(action, struct.pack('<H', 0x0019 if action == wire.REQUEST_CLEAR else 0))
        if command == wire.COMMANDS['GET_MODE']:
            data += b'\x01'
        elif command == wire.COMMANDS['GET_DEVICE_INFO']:
            data += b'\x01' + bytes(4)
        elif command == wire.COMMANDS['GET_AUX_STATUS']:
            data += bytes(17)
        elif command == wire.COMMANDS['GET_REBOOT_DIAGNOSTIC']:
            data += bytes(7)
        return wire.Frame(wire.TYPE_RESPONSE, 1, command, axis, data)

    def emergency_stop(self, reason):
        self.stops.append(reason)

    def wait_diagnostic(self):
        return None


class UIConfirmationTests(unittest.TestCase):
    def test_confirmation_is_exact_chinese_token(self):
        for text in ('', 'y', 'yes', 'YES', '--yes', '确认 ', ' 确认', '确认\n', '确定', '确认'):
            with self.subTest(text=text), patch('builtins.input', return_value=text):
                self.assertEqual(ui.confirm('现场授权'), text == '确认')

    def test_eof_cancels_and_ctrl_c_propagates(self):
        with patch('builtins.input', side_effect=EOFError):
            self.assertFalse(ui.confirm('现场授权'))
        with patch('builtins.input', side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            ui.confirm('现场授权')

    def test_wizard_passes_confirmation_and_shows_operator_contract(self):
        spec = CaseSpec('query.1', 'protocol', '状态查询', 'safe', 'protocol_hw',
                        (wire.COMMANDS['GET_STATUS'],), '验证路由', '固定机构', '有效位及响应')
        expected = [case()]
        def run_hardware(client, **kwargs):
            self.assertEqual(kwargs['suite'], 'full')
            self.assertEqual(kwargs['mode'], 'bench')
            self.assertTrue(kwargs['confirm'](spec))
            return expected
        out = io.StringIO()
        with patch.object(ui, '_scenarios', return_value=SimpleNamespace(run_hardware=run_hardware)), \
                patch('builtins.input', return_value='确认'), redirect_stdout(out):
            self.assertEqual(ui.run_wizard(FakeClient()), expected)
        for label in ('目的', '用户动作', '预期', '失败处理', '验证路由', '固定机构', '有效位及响应'):
            self.assertIn(label, out.getvalue())

    def test_wizard_missing_profile_blocks_motion_without_scene_call(self):
        with patch.object(ui, '_scenarios') as scenarios, redirect_stdout(io.StringIO()):
            results = ui.run_wizard(FakeClient(), mode='motion')
        scenarios.assert_not_called()
        self.assertEqual(results[0].verdict, Verdict.BLOCKED)

    def test_wizard_preserves_ctrl_c(self):
        scenes = SimpleNamespace(run_hardware=lambda *a, **kw: (_ for _ in ()).throw(KeyboardInterrupt()))
        with patch.object(ui, '_scenarios', return_value=scenes), redirect_stdout(io.StringIO()), \
                self.assertRaises(KeyboardInterrupt):
            ui.run_wizard(FakeClient())


class ShellTests(unittest.TestCase):
    def run_commands(self, commands, client=None, safety=None):
        client = client or FakeClient()
        output = io.StringIO()
        with patch('builtins.input', side_effect=commands), redirect_stdout(output):
            results = ui.run_shell(client, safety=safety)
        return client, results, output.getvalue()

    def test_forbidden_raw_send_yes_and_direct_motion_never_request(self):
        client, results, _ = self.run_commands(['raw A5 5A', 'send 0x10 1', 'hex 0000', '--yes',
                                                'enable 1', 'mode 1 5', 'aux forward', 'motion 1', 'quit'])
        self.assertEqual(client.requests, [])
        self.assertEqual(client.stops, [])
        self.assertTrue(all(r.verdict == Verdict.BLOCKED for r in results))

    def test_queries_show_unknown_not_zero_feedback(self):
        client, results, output = self.run_commands(['help', 'status 1', 'info', 'mode 1', 'aux', 'diag', 'quit'])
        self.assertIn('未知 / 无有效反馈', output)
        self.assertEqual([r.verdict for r in results], [Verdict.PASS] * 5)
        self.assertTrue(all(r.stage == 'sim' for r in results))
        self.assertNotIn(wire.COMMANDS['CLEAR_WATCHDOG'], [r[0] for r in client.requests])
        self.assertNotIn(wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC'], [r[0] for r in client.requests])

    def test_periodic_status_cannot_be_query_response(self):
        client = FakeClient()
        client.next_response = status_frame(wire.TYPE_STATUS)
        _, results, _ = self.run_commands(['status 1', 'quit'], client)
        self.assertEqual(results[0].verdict, Verdict.BLOCKED)

    def test_stop_is_manual_required_not_physical_pass(self):
        client, results, _ = self.run_commands(['stop', 'quit'])
        self.assertEqual(len(client.stops), 1)
        self.assertEqual(results[0].verdict, Verdict.MANUAL_REQUIRED)
        self.assertIn('物理', results[0].detail)

    def test_clear_watchdog_needs_confirmation_and_never_auto_enables(self):
        client, results, _ = self.run_commands(['watchdog clear', '', 'watchdog clear', '确认', 'quit'])
        self.assertEqual(results[0].verdict, Verdict.SKIP)
        self.assertEqual(results[1].verdict, Verdict.PASS)
        self.assertEqual(client.requests, [(wire.COMMANDS['CLEAR_WATCHDOG'], 0, b'')])

    def test_diagnostic_clear_two_confirmations(self):
        client, results, _ = self.run_commands(['diag clear 0', '确认', '确认', 'quit'])
        actions = [struct.unpack('<HB', payload)[1] for cmd, _, payload in client.requests]
        self.assertEqual(actions, [wire.REQUEST_CLEAR, wire.CONFIRM_CLEAR])
        self.assertEqual(results[0].verdict, Verdict.PASS)

    def test_diagnostic_clear_cancel_never_final_confirms(self):
        client, results, _ = self.run_commands(['diag clear 0', '确认', '', 'quit'])
        actions = [struct.unpack('<HB', payload)[1] for cmd, _, payload in client.requests]
        self.assertEqual(actions, [wire.REQUEST_CLEAR, wire.CANCEL_CLEAR])
        self.assertEqual(results[0].verdict, Verdict.SKIP)

    def test_diagnostic_clear_first_refusal_never_sends(self):
        client, results, _ = self.run_commands(['diag clear 0', '', 'quit'])
        self.assertEqual(results[0].verdict, Verdict.SKIP)
        self.assertEqual(client.requests, [])

    def test_diagnostic_request_clear_requires_exact_pending_not_ok(self):
        for payload in (b'\0\0', struct.pack('<H', 1), struct.pack('<H', 0x0018),
                        struct.pack('<H', 0x001A), struct.pack('<H', 0xFFFF),
                        b'\x19', b'\x19\0\0'):
            with self.subTest(payload=payload):
                client = FakeClient()
                client.clear_response_payloads[wire.REQUEST_CLEAR] = payload
                client, results, output = self.run_commands(['diag clear 0', '确认', 'quit'], client)
                self.assertEqual(results[0].verdict, Verdict.BLOCKED)
                self.assertEqual(len(client.requests), 1)
                self.assertEqual(struct.unpack('<HB', client.requests[0][2])[1], wire.REQUEST_CLEAR)
                self.assertNotIn('最终确认？', output)

    def test_diagnostic_terminal_clear_requires_exact_ok(self):
        for action, answer in ((wire.CONFIRM_CLEAR, '确认'), (wire.CANCEL_CLEAR, '')):
            for payload in (struct.pack('<H', 0x0019), struct.pack('<H', 1), b'\0', b'\0\0\0'):
                with self.subTest(action=action, payload=payload):
                    client = FakeClient()
                    client.clear_response_payloads[action] = payload
                    _, results, _ = self.run_commands(['diag clear 0', '确认', answer, 'quit'], client)
                    self.assertEqual(results[0].verdict, Verdict.BLOCKED)
                    self.assertEqual([struct.unpack('<HB', p)[1] for _, _, p in client.requests],
                                     [wire.REQUEST_CLEAR, action])

    def test_diagnostic_clear_nonzero_stream_blocked_without_confirmation_or_send(self):
        client, results, _ = self.run_commands(['diag clear 1', 'diag clear 0xFFFF', 'quit'])
        self.assertEqual([r.verdict for r in results], [Verdict.BLOCKED, Verdict.BLOCKED])
        self.assertEqual(client.requests, [])
        with patch('builtins.input', side_effect=AssertionError('must not confirm')), self.assertRaises(ValueError):
            ui._clear_diagnostic(client, 1)

    def test_diagnostic_clear_does_not_claim_new_event_announcement_erased(self):
        class NativeClearLifecycle(FakeClient):
            # Faithful frozen host-service lifecycle, not a blanket OK mock.
            # A newer event between request/confirm owns the announcement.
            latest = 41
            announcement_pending = True
            snapshot = None

            def request(self, command, axis=0, payload=b''):
                response = super().request(command, axis, payload)
                if command == wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC']:
                    action = struct.unpack('<HB', payload)[1]
                    if action == wire.REQUEST_CLEAR:
                        self.snapshot = self.latest
                        self.latest += 1  # asynchronous new event after REQUEST
                    elif action == wire.CONFIRM_CLEAR and self.latest == self.snapshot:
                        self.announcement_pending = False
                return response

        client = NativeClearLifecycle()
        _, results, output = self.run_commands(['diag clear 0', '确认', '确认', 'quit'], client)
        self.assertEqual(results[0].verdict, Verdict.PASS)
        self.assertTrue(client.announcement_pending)
        self.assertEqual(client.latest, 42)
        self.assertIn('CLEAR_PENDING', output)
        self.assertIn('新事件/公告可能保留', results[0].detail)
        self.assertIn('未证明诊断已全空', results[0].detail)

    def test_eof_returns_and_interrupt_io_failures_escape_to_main(self):
        with patch('builtins.input', side_effect=EOFError), redirect_stdout(io.StringIO()):
            self.assertEqual(ui.run_shell(FakeClient()), [])
        with patch('builtins.input', side_effect=KeyboardInterrupt), redirect_stdout(io.StringIO()), \
                self.assertRaises(KeyboardInterrupt):
            ui.run_shell(FakeClient())
        client = FakeClient()
        client.request = lambda *a, **kw: (_ for _ in ()).throw(OSError('日志失败'))
        with self.assertRaises(OSError):
            self.run_commands(['status 1'], client)


class ReportTests(unittest.TestCase):
    def write(self, results, manifest=None):
        with tempfile.TemporaryDirectory(prefix='cli-report-test-') as directory:
            result = report.write_report(Path(directory), results, manifest or {})
            document = json.loads(Path(result['report_json']).read_text(encoding='utf-8'))
            text = Path(result['report_markdown']).read_text(encoding='utf-8')
            coverage = json.loads(Path(result['coverage_json']).read_text(encoding='utf-8'))
            return result, document, text, coverage

    def test_each_verdict_exit_mapping_no_false_pass(self):
        for verdict, code in ((Verdict.PASS, 0), (Verdict.FAIL, 1), (Verdict.SKIP, 2),
                              (Verdict.BLOCKED, 2), (Verdict.MANUAL_REQUIRED, 2), (Verdict.INCONCLUSIVE, 2)):
            with self.subTest(verdict=verdict):
                result, _, _, _ = self.write([case(verdict)])
                self.assertEqual(result['exit_code'], code)
        self.assertEqual(self.write([])[0]['exit_code'], 2)
        self.assertEqual(self.write([case(), case(Verdict.FAIL, 'failed')])[0]['exit_code'], 1)

    def test_utf8_and_return_api(self):
        result, document, text, coverage = self.write([case()], {'operator': '测试员'})
        self.assertEqual(set(result), {'exit_code', 'summary', 'coverage', 'report_json',
                                       'report_markdown', 'coverage_json'})
        self.assertEqual(document['manifest']['operator'], '测试员')
        self.assertIn('中文测试用例', text)
        self.assertIn('中文证据详情', text)
        self.assertEqual(tuple(coverage['stages']), report.STAGES)
        self.assertEqual(document['exit_codes']['INTERRUPTED'], 130)

    def test_missing_duplicates_unknown_stage_never_pass(self):
        result = self.write([case()], {'required_case_ids': ['case.1', 'missing']})[0]
        self.assertEqual(result['exit_code'], 2)
        self.assertEqual(result['summary']['missing_required'], ['missing'])
        self.assertEqual(self.write([case(), case()])[0]['exit_code'], 2)
        self.assertEqual(self.write([case(stage='hil_magic')])[0]['exit_code'], 2)
        self.assertEqual(self.write([case()], {'required_case_ids': []})[0]['exit_code'], 2)

    def test_actual_command_coverage_prefers_executed_over_planned(self):
        result = CaseResult('motor.axis', '有界运动', 'motor', Verdict.PASS, 'driver_feedback',
                            evidence={'commands': [0x10, 0x11, 0x21], 'executed_commands': [0x10]})
        _, _, _, coverage = self.write([result], {'case_specs': [
            {'case_id': 'motor.axis', 'commands': [0x10, 0x11, 0x21]}]})
        commands = {r['command']: r['covered'] for r in coverage['stages']['driver_feedback']['commands']}
        self.assertTrue(commands['0x10'])
        self.assertFalse(commands['0x11'])
        self.assertFalse(commands['0x21'])

    def test_command_pass_coverage_requires_asserted_execution_when_available(self):
        for executed, asserted, expected in (([0x10, 0x11, 0x21], [0x10], {'0x10'}),
                                              ([0x10], [0x10, 0x11, 0x21], {'0x10'}),
                                              ([0x10, 0x11, 0x21], [], set())):
            with self.subTest(executed=executed, asserted=asserted):
                result = CaseResult('motor.axis', '仅统计已执行且已断言', 'motor', Verdict.PASS,
                                    'driver_feedback', evidence={'commands': [0x10, 0x11, 0x21],
                                                                'executed_commands': executed,
                                                                'asserted_commands': asserted})
                _, _, _, coverage = self.write([result], {'case_specs': [
                    {'case_id': 'motor.axis', 'commands': [0x10, 0x11, 0x21]}]})
                covered = {r['command'] for r in coverage['stages']['driver_feedback']['commands'] if r['covered']}
                self.assertEqual(covered, expected)

    def test_hardware_spec_only_and_empty_executed_commands_do_not_cover(self):
        for stage in ('protocol_hw', 'driver_feedback', 'physical_hil', 'firmware_ctest'):
            for evidence in ({}, {'commands': [0x10], 'executed_commands': []}):
                result = CaseResult('hardware.case', '没有实际发送证据', 'motor', Verdict.PASS, stage,
                                    evidence=evidence)
                _, _, _, coverage = self.write([result], {'case_specs': [
                    {'case_id': 'hardware.case', 'commands': [0x10]}]})
                self.assertEqual(coverage['stages'][stage]['covered_commands'], 0)

    def test_optional_skip_not_counted_as_pass(self):
        result, _, _, coverage = self.write([case(), case(Verdict.SKIP, 'optional')],
                                             {'required_case_ids': ['case.1']})
        self.assertEqual(result['exit_code'], 0)
        self.assertEqual(coverage['stages']['sim']['counts'], {'PASS': 1, 'SKIP': 1})

    def test_stage_coverage_is_not_promoted(self):
        result, _, _, coverage = self.write([case(commands=[wire.COMMANDS['GET_STATUS']]),
                                            case(Verdict.BLOCKED, 'hw', 'protocol_hw', [wire.COMMANDS['GET_STATUS']])])
        self.assertEqual(result['exit_code'], 2)
        self.assertEqual(coverage['stages']['sim']['covered_commands'], 1)
        self.assertEqual(coverage['stages']['protocol_hw']['covered_commands'], 0)
        self.assertEqual(coverage['stages']['physical_hil']['covered_commands'], 0)

    def test_report_file_failure_propagates(self):
        with tempfile.TemporaryDirectory(prefix='cli-report-test-') as directory:
            path = Path(directory) / 'not-a-directory'
            path.write_text('blocked', encoding='utf-8')
            with self.assertRaises(OSError):
                report.write_report(path, [case()], {})


class ReplayTests(unittest.TestCase):
    def replay(self, records):
        with tempfile.TemporaryDirectory(prefix='cli-replay-test-') as directory:
            path = Path(directory) / 'raw.jsonl'
            text = records if isinstance(records, str) else '\n'.join(json.dumps(r) for r in records)
            path.write_text(text, encoding='utf-8')
            results = report.replay_log(path, Path(directory) / 'report')
            document = json.loads((Path(directory) / 'report' / 'report.json').read_text(encoding='utf-8'))
            return results, document['summary']['exit_code']

    def record(self, direction, frame, time_ms=0, **extras):
        return {'direction': direction, 'raw_hex': wire.encode_frame(frame).hex(),
                'monotonic_ms': time_ms, **extras}

    def request_response(self, response=None, timeout=100, response_time=20):
        request = wire.make_request(wire.COMMANDS['STOP'], 1, sequence=7)
        response = response or wire.Frame(wire.TYPE_RESPONSE, 7, wire.COMMANDS['STOP'], 1, b'\x00\x00')
        return [self.record('tx', request, timeout_ms=timeout), self.record('rx', response, response_time)]

    def test_replay_clear_request_defaults_to_pending_and_terminals_to_ok(self):
        for terminal in (wire.CONFIRM_CLEAR, wire.CANCEL_CLEAR):
            records = []
            for sequence, (action, result) in enumerate(((wire.REQUEST_CLEAR, 0x0019), (terminal, 0)), 7):
                tx = wire.make_request(wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC'], 0,
                                       struct.pack('<HB', 0, action), sequence=sequence)
                rx = wire.Frame(wire.TYPE_RESPONSE, sequence, tx.command, 0, struct.pack('<H', result))
                records.extend([self.record('tx', tx, (sequence - 7) * 30, timeout_ms=100),
                                self.record('rx', rx, (sequence - 7) * 30 + 20)])
            with self.subTest(terminal=terminal):
                rows, code = self.replay(records)
                self.assertEqual(code, 0)
                self.assertEqual([r.evidence['result'] for r in rows if r.case_id.startswith('replay.response.')],
                                 [0x0019, 0])

    def test_replay_clear_wrong_lifecycle_results_fail(self):
        for action, wrong in ((wire.REQUEST_CLEAR, 0), (wire.CONFIRM_CLEAR, 0x0019), (wire.CANCEL_CLEAR, 0x0019)):
            with self.subTest(action=action):
                tx = wire.make_request(wire.COMMANDS['CLEAR_REBOOT_DIAGNOSTIC'], 0,
                                       struct.pack('<HB', 0, action), sequence=7)
                rx = wire.Frame(wire.TYPE_RESPONSE, 7, tx.command, 0, struct.pack('<H', wrong))
                rows, code = self.replay([self.record('tx', tx, timeout_ms=100), self.record('rx', rx, 20)])
                self.assertEqual(code, 1)
                self.assertFalse(any(r.verdict == Verdict.PASS for r in rows))

    def test_stop_all_fixed_vectors_follow_frozen_response_contract(self):
        # These are independent captured bytes, not values re-encoded by the
        # serializer under test.  The C contract permits only 0x0011/0x0012
        # for a two-byte STOP_ALL terminal; normal aggregate responses are ten bytes (overall result plus four axis results).
        tx_hex = 'a55a01010100310000009e2a'
        valid_rx = (
            'a55a018101003100020012008561',  # COMMAND_CANCELLED (0x0012)
            'a55a0181010031000a0000000000000000000000f919',  # all four axes OK
            'a55a0181010031000a000d0000000100000000006932',  # aggregate partial failure
        )
        for rx_hex in valid_rx:
            with self.subTest(rx_hex=rx_hex):
                rows, code = self.replay([
                    {'direction': 'tx', 'raw_hex': tx_hex, 'monotonic_ms': 0, 'timeout_ms': 100},
                    {'direction': 'rx', 'raw_hex': rx_hex, 'monotonic_ms': 20},
                ])
                self.assertEqual(code, 0, [(r.case_id, r.detail) for r in rows])
                response = next(r for r in rows if r.case_id.startswith('replay.response.'))
                self.assertTrue(response.evidence['timing_verified'])

        invalid = [
            {'direction': 'tx', 'raw_hex': tx_hex, 'monotonic_ms': 0, 'timeout_ms': 100},
            # UNKNOWN_COMMAND (0x0003) is not a legal short STOP_ALL result.
            {'direction': 'rx', 'raw_hex': 'a55a018101003100020003008931', 'monotonic_ms': 20},
        ]
        rows, code = self.replay(invalid)
        self.assertEqual(code, 1)
        self.assertTrue(any(r.verdict == Verdict.FAIL for r in rows))
        self.assertFalse(any(r.case_id.startswith('replay.response.') and
                             r.verdict == Verdict.PASS for r in rows))

    def test_get_mode_axis3_not_supported_is_protocol_only_without_expected_result(self):
        tx_hex = 'a55a010107005003000071b0'
        rx_hex = 'a55a0181070050030200070047aa'
        rows, code = self.replay([
            {'direction': 'tx', 'raw_hex': tx_hex, 'monotonic_ms': 0, 'timeout_ms': 100},
            {'direction': 'rx', 'raw_hex': rx_hex, 'monotonic_ms': 20},
        ])
        self.assertEqual(code, 0, [(r.case_id, r.detail) for r in rows])
        response = next(r for r in rows if r.case_id.startswith('replay.response.'))
        self.assertEqual(response.evidence['result'], 0x0007)
        self.assertEqual(response.evidence['expectation_source'], 'none')
        self.assertFalse(response.evidence['business_result_asserted'])
        self.assertIn('未断言业务结果', response.detail)

    def test_explicit_result_expectation_is_asserted(self):
        tx_hex = 'a55a010107005003000071b0'
        rx_hex = 'a55a0181070050030200070047aa'
        base = [
            {'direction': 'tx', 'raw_hex': tx_hex, 'monotonic_ms': 0, 'timeout_ms': 100},
            {'direction': 'rx', 'raw_hex': rx_hex, 'monotonic_ms': 20},
        ]
        expected = [dict(record) for record in base]
        expected[0]['expected_result'] = 0x0007
        rows, code = self.replay(expected)
        self.assertEqual(code, 0, [(r.case_id, r.detail) for r in rows])
        response = next(r for r in rows if r.case_id.startswith('replay.response.'))
        self.assertTrue(response.evidence['business_result_asserted'])
        self.assertEqual(response.evidence['expected_result'], 0x0007)

        wrong = [dict(record) for record in base]
        wrong[0]['expected_result'] = 0x0000
        rows, code = self.replay(wrong)
        self.assertEqual(code, 1)
        self.assertTrue(any(r.verdict == Verdict.FAIL for r in rows))

    def test_native_client_axis3_not_supported_log_replays_without_business_false_fail(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        from tests.serial_protocol_assistant.cli_simulator import MemoryTransport, ScenarioDevice
        with tempfile.TemporaryDirectory(prefix='cli-mode3-replay-') as folder:
            client = ProtocolClient(MemoryTransport(ScenarioDevice(announce_on_heartbeat=False)),
                                    Path(folder), response_timeout=0.5, heartbeat=False)
            client.start()
            try:
                response = client.request(wire.COMMANDS['GET_MODE'], axis=3)
                self.assertEqual(response.payload, b'\x07\x00')
            finally:
                client.close()
            rows = report.replay_log(Path(folder) / 'raw.jsonl')
        response_rows = [r for r in rows if r.case_id.startswith('replay.response.')
                         and r.evidence.get('commands') == [wire.COMMANDS['GET_MODE']]
                         and r.evidence.get('axis') == 3]
        self.assertTrue(response_rows, [(r.case_id, r.detail) for r in rows])
        self.assertFalse(any(r.verdict == Verdict.FAIL for r in rows),
                         [(r.case_id, r.detail) for r in rows])
        self.assertEqual(response_rows[0].evidence['result'], 0x0007)
        self.assertFalse(response_rows[0].evidence['business_result_asserted'])

    def test_native_client_shell_clear_pending_log_replays_offline(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        from tests.serial_protocol_assistant.cli_simulator import MemoryTransport, ScenarioDevice
        with tempfile.TemporaryDirectory(prefix='cli-clear-replay-') as folder:
            client = ProtocolClient(MemoryTransport(ScenarioDevice(announce_on_heartbeat=False)),
                                    Path(folder), response_timeout=0.5, heartbeat=False)
            client.start()
            try:
                with patch('builtins.input', side_effect=['diag clear 0', '确认', '确认', 'quit']), redirect_stdout(io.StringIO()):
                    results = ui.run_shell(client)
                self.assertEqual(results[0].verdict, Verdict.PASS)
                self.assertIn('CLEAR_PENDING', results[0].detail)
            finally:
                client.close()
            rows = report.replay_log(Path(folder) / 'raw.jsonl')
            self.assertTrue(all(r.verdict == Verdict.PASS for r in rows), [(r.case_id, r.detail) for r in rows])
            self.assertTrue(any(r.case_id.startswith('replay.response.') and r.evidence['result'] == 0x0019 for r in rows))
            self.assertEqual(report.write_report(Path(folder) / 'replay', rows, {})['exit_code'], 0)

    def test_matching_offline_response_passes_only_sim(self):
        results, code = self.replay(self.request_response())
        self.assertEqual(code, 0)
        self.assertTrue(all(r.stage == 'sim' and r.evidence['offline'] for r in results))

    def test_native_client_raw_schema_is_supported(self):
        records = self.request_response()
        for record in records:
            record['kind'] = record['direction'] + '_raw'
            record['data_hex'] = record.pop('raw_hex')
            record['timestamp'] = record.pop('monotonic_ms') / 1000
        self.assertEqual(self.replay(records)[1], 0)

    def test_invalid_json_crc_hex_and_empty_never_pass(self):
        valid = self.request_response()
        bad = dict(valid[0])
        bad['raw_hex'] = bad['raw_hex'][:-2] + '00'
        for records in ('{invalid json', [bad], [{'event': 'rx', 'hex': 'not hex'}], '', '[]'):
            with self.subTest(records=records):
                results, code = self.replay(records)
                self.assertIn(code, (1, 2))
                self.assertTrue(any(r.verdict != Verdict.PASS for r in results))

    def test_wrong_sequence_command_axis_and_late_response_fail(self):
        for frame in (wire.Frame(wire.TYPE_RESPONSE, 8, wire.COMMANDS['STOP'], 1, b'\x00\x00'),
                      wire.Frame(wire.TYPE_RESPONSE, 7, wire.COMMANDS['STOP_ALL'], 0, b'\x00\x00'),
                      wire.Frame(wire.TYPE_RESPONSE, 7, wire.COMMANDS['STOP'], 2, b'\x00\x00')):
            with self.subTest(frame=frame):
                self.assertEqual(self.replay(self.request_response(frame))[1], 1)
        self.assertEqual(self.replay(self.request_response(response_time=101))[1], 1)

    def test_missing_timing_evidence_is_inconclusive(self):
        records = self.request_response()
        records[0].pop('timeout_ms')
        results, code = self.replay(records)
        self.assertEqual(code, 2)
        self.assertTrue(any(r.case_id == 'replay.timing' for r in results))

    def test_status_route_never_satisfies_query(self):
        query = wire.make_request(wire.COMMANDS['GET_STATUS'], 1, sequence=7)
        results, code = self.replay([self.record('tx', query, timeout_ms=100),
                                     self.record('rx', status_frame(wire.TYPE_STATUS), 20)])
        self.assertEqual(code, 2)
        self.assertTrue(any(r.case_id.startswith('replay.missing') for r in results))
        bad_status = status_frame(wire.TYPE_STATUS, axis=0)
        self.assertEqual(self.replay([self.record('rx', bad_status)])[1], 1)

    def test_explicit_timeout_and_later_response_never_pass(self):
        records = self.request_response()
        records.insert(1, {'kind': 'request_timeout', 'sequence': 7, 'command': wire.COMMANDS['STOP'],
                           'axis': 1, 'monotonic_ms': 10})
        self.assertEqual(self.replay(records)[1], 1)

    def blob(self, schema=2):
        body = struct.pack('<IBBBB', 1, 4, 0, 0, 0) + bytes(96 + 24 + 12) + b'\x00\x00'
        return body + struct.pack('<IHHI', 0x44494147, schema, len(body) + 12, zlib.crc32(body) & 0xFFFFFFFF)

    def diagnostic_records(self, blob):
        chunks = [blob[i:i + wire.DIAG_DATA_MAX] for i in range(0, len(blob), wire.DIAG_DATA_MAX)]
        return [self.record('rx', wire.make_diagnostic_frame(3, i, len(chunks), chunk), i * 10)
                for i, chunk in enumerate(chunks)]

    def test_diagnostic_schema_crc_and_missing_fragments(self):
        valid = self.blob()
        results, code = self.replay(self.diagnostic_records(valid))
        self.assertEqual(code, 0)
        self.assertTrue(any(r.case_id == 'replay.blob.3' for r in results))
        for blob in (self.blob(schema=1), valid[:-1] + bytes([valid[-1] ^ 1]), b'not a real blob'):
            self.assertEqual(self.replay(self.diagnostic_records(blob))[1], 1)
        self.assertEqual(self.replay(self.diagnostic_records(valid)[:-1])[1], 2)

    def test_duplicate_conflicting_diagnostic_fragment_fails(self):
        records = self.diagnostic_records(self.blob())
        conflicting = self.record('rx', wire.make_diagnostic_frame(3, 0, len(records), b'x' * 54), 1)
        records.insert(1, conflicting)
        self.assertEqual(self.replay(records)[1], 1)

    def test_replay_never_imports_serial(self):
        original = builtins.__import__
        def guard(name, *args, **kwargs):
            if name == 'serial' or name.startswith('serial.'):
                raise AssertionError('offline replay attempted a serial import')
            return original(name, *args, **kwargs)
        with patch('builtins.__import__', side_effect=guard):
            self.assertEqual(self.replay(self.request_response())[1], 0)


class IntegrationBoundaryTests(unittest.TestCase):
    """Current interfaces exercised offline; no pyserial or socket transport."""

    def diagnostic_blob(self):
        body = struct.pack('<IBBBB', 1, 4, 0, 0, 0) + bytes(96 + 24 + 12) + b'\0\0'
        return body + struct.pack('<IHHI', 0x44494147, 2, len(body) + 12,
                                  zlib.crc32(body) & 0xffffffff)

    def diagnostic_client(self, record):
        client = FakeClient()
        client.next_response = wire.Frame(wire.TYPE_RESPONSE, 7,
                                          wire.COMMANDS['GET_REBOOT_DIAGNOSTIC'], 0,
                                          b'\0\0' + struct.pack('<HHHB', 42, 3, 0, 1))
        client.wait_diagnostic = lambda: record
        return client

    def test_actual_persisted_diagnostic_shape_revalidates_blob(self):
        with tempfile.TemporaryDirectory(prefix='cli-ui-diag-') as folder:
            path = Path(folder) / 'diagnostic.bin'
            path.write_bytes(self.diagnostic_blob())
            client = self.diagnostic_client(dict(stream_id=42, path=str(path), persisted=True,
                                                schema_version=1, crc32=0))
            with redirect_stdout(io.StringIO()):
                verdict, _, evidence = ui._diagnostic(client)
            self.assertEqual(verdict, Verdict.PASS)
            self.assertNotEqual(evidence['decoded']['crc32'], 0)
            self.assertEqual(client.requests, [(wire.COMMANDS['GET_REBOOT_DIAGNOSTIC'], 0, b'\x02\x00')])

    def test_diagnostic_wrong_stream_or_decoded_only_never_passes(self):
        for record in (dict(stream_id=41, blob=self.diagnostic_blob()),
                       dict(stream_id=42, decoded=dict(schema_version=1, crc32=123))):
            verdict, _, _ = ui._diagnostic(self.diagnostic_client(record))
            self.assertEqual(verdict, Verdict.INCONCLUSIVE)

    def test_diagnostic_corrupt_blob_or_file_error_is_not_hidden(self):
        blob = bytearray(self.diagnostic_blob()); blob[-1] ^= 1
        with self.assertRaises(ValueError):
            ui._diagnostic(self.diagnostic_client(dict(stream_id=42, blob=bytes(blob))))
        with tempfile.TemporaryDirectory(prefix='cli-ui-diag-') as folder:
            with self.assertRaises(OSError):
                ui._diagnostic(self.diagnostic_client(dict(stream_id=42, path=str(Path(folder) / 'missing.bin'))))

    def test_all_stop_variants_have_truthful_global_evidence_and_revoke(self):
        for command in ('stop', 'stop 1', 'stop 2', 'stop all', 'aux stop'):
            revocations = []
            gate = SimpleNamespace(revoke=revocations.append)
            client = FakeClient()
            with patch('builtins.input', side_effect=[command, 'quit']), redirect_stdout(io.StringIO()):
                rows = ui.run_shell(client, gate)
            self.assertEqual(rows[0].evidence['commands'], [wire.COMMANDS['AUX_STOP'], wire.COMMANDS['STOP_ALL']])
            self.assertEqual(rows[0].evidence['stop_scope'], 'global')
            self.assertEqual(rows[0].verdict, Verdict.MANUAL_REQUIRED)
            self.assertEqual(len(client.stops), 1)
            self.assertTrue(revocations)
            self.assertFalse(client.requests)

    def test_shell_motion_has_explicit_axis_filter_and_revokes(self):
        calls, revocations = [], []
        gate = SimpleNamespace(profile={'axes': {'2': {'test_velocity': 5}}}, mode='motion', revoke=revocations.append)
        def run_hardware(client, suite, mode, safety, confirm, axes=None):
            calls.append((suite, mode, axes, safety))
            return [case(Verdict.MANUAL_REQUIRED, 'axis.2', 'physical_hil')]
        with patch.object(ui, '_scenarios', return_value=SimpleNamespace(run_hardware=run_hardware)), \
                patch('builtins.input', return_value='确认'), redirect_stdout(io.StringIO()):
            rows = ui._motion(FakeClient(), gate, 2)
        self.assertEqual(calls, [('motor', 'motion', (2,), gate)])
        self.assertEqual(rows[0].verdict, Verdict.MANUAL_REQUIRED)
        self.assertTrue(revocations)

    def test_shell_motion_current_scenario_api_selects_only_authorized_axis(self):
        from tests.serial_protocol_assistant import cli_scenarios as scenarios
        seen, revocations = [], []
        gate = SimpleNamespace(profile={'axes': {'2': {'test_velocity': 5}}}, mode='motion',
                               revoke=revocations.append)
        def hardware_case(client, spec, mode, safety, confirm, checks, evidence):
            seen.append(spec.case_id)
            raise scenarios._HardwareOutcome(Verdict.BLOCKED, 'offline selection probe; no execution')
        with patch.object(scenarios, '_hardware_case', side_effect=hardware_case), \
                patch('builtins.input', return_value='确认'), redirect_stdout(io.StringIO()):
            client = FakeClient()
            rows = ui._motion(client, gate, 2)
        self.assertEqual(seen, ['motor.axis2'])
        self.assertEqual([r.case_id for r in rows], ['motor.axis2'])
        self.assertEqual(rows[0].verdict, Verdict.BLOCKED)
        self.assertFalse(client.requests)
        self.assertTrue(revocations)

    def test_shell_motion_kwargs_only_cannot_fallback_to_all_axes(self):
        calls, revocations = [], []
        gate = SimpleNamespace(profile={'axes': {'1': {}}}, mode='motion', revoke=revocations.append)
        def run_hardware(client, **kwargs):
            calls.append(kwargs); return [case()]
        with patch.object(ui, '_scenarios', return_value=SimpleNamespace(run_hardware=run_hardware)), \
                patch('builtins.input', return_value='确认'), redirect_stdout(io.StringIO()):
            rows = ui._motion(FakeClient(), gate, 1)
        self.assertEqual(rows[0].verdict, Verdict.BLOCKED)
        self.assertFalse(calls)
        self.assertTrue(revocations)

    def test_shell_motion_ctrl_c_reaches_main_and_revokes(self):
        revocations = []
        gate = SimpleNamespace(profile={'axes': {'3': {}}}, mode='motion', revoke=revocations.append)
        def run_hardware(client, suite, mode, safety, confirm, axis=None):
            self.assertEqual(axis, 3)
            raise KeyboardInterrupt
        with patch.object(ui, '_scenarios', return_value=SimpleNamespace(run_hardware=run_hardware)), \
                patch('builtins.input', return_value='确认'), redirect_stdout(io.StringIO()), \
                self.assertRaises(KeyboardInterrupt):
            ui._motion(FakeClient(), gate, 3)
        self.assertTrue(revocations)

    def test_template_null_limits_and_false_estop_rejected(self):
        from tests.serial_protocol_assistant.cli_safety import validate_profile, SafetyError
        path = Path(__file__).resolve().parents[2] / 'Docs' / '测试' / 'hardware_test_profile.template.json'
        profile = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(profile['schema_version'], 1)
        self.assertEqual(profile['device_id'], '')
        self.assertEqual(profile['operator'], '')
        self.assertIs(profile['emergency_stop_confirmed'], False)
        for axis, limits in profile['axes'].items():
            self.assertEqual(limits['velocity_unit'], 'rpm' if axis == '3' else 'pps')
            for name in ('test_velocity', 'max_relative_displacement', 'absolute_min', 'absolute_max',
                         'max_run_ms', 'stop_timeout_ms', 'zero_velocity_tolerance',
                         'position_stability_tolerance', 'stable_observation_ms'):
                self.assertIsNone(limits[name])
        self.assertIsNone(profile['aux']['max_run_ms'])
        self.assertIsNone(profile['aux']['stop_timeout_ms'])
        self.assertEqual(profile['aux']['stop_verification'], 'manual_hil')
        with self.assertRaises(SafetyError):
            validate_profile(profile)

    def test_documented_cli_syntax_parses_without_connecting(self):
        from tests.serial_protocol_assistant.cli import parser
        examples = ['ports', 'sim --suite full', '--list-cases', 'run --suite protocol --list-cases',
                    'wizard --port COM5 --mode bench --suite full --baud 115200 --response-timeout 2.0',
                    'shell --port COM5 --mode motion --profile profile.json',
                    'run --tcp socket://127.0.0.1:8765 --mode bench --suite protocol',
                    'replay raw.jsonl --output-dir replay-output']
        import shlex
        for command in examples:
            parser().parse_args(shlex.split(command))
        self.assertEqual(parser().parse_args(['wizard']).suite, 'full')
        self.assertEqual(parser().parse_args(['run']).suite, 'protocol')
        self.assertEqual(parser().parse_args(['shell']).mode, 'bench')
        guide = Path(__file__).resolve().parents[2] / 'Docs' / '测试' / 'CLI固件测试操作指南.md'
        text = guide.read_text(encoding='utf-8')
        for term in ('firmware_ctest', 'MANUAL_REQUIRED', '100 ms', '500 ms', 'RTS/DTR',
                     '不自动导入', 'REQUEST_CLEAR', 'CONFIRM_CLEAR', 'CANCEL_CLEAR'):
            self.assertIn(term, text)

    def test_duplicate_across_stages_is_not_coverage(self):
        with tempfile.TemporaryDirectory(prefix='cli-coverage-') as folder:
            response = report.write_report(Path(folder),
                [case(stage='sim', commands=[0x40]), case(stage='protocol_hw', commands=[0x40])], {})
            self.assertEqual(response['exit_code'], 2)
            for stage in ('sim', 'protocol_hw'):
                self.assertEqual(response['coverage']['stages'][stage]['covered_commands'], 0)

    def test_external_evidence_requirement_remains_manual_not_assumed_pass(self):
        with tempfile.TemporaryDirectory(prefix='cli-evidence-') as folder:
            response = report.write_report(Path(folder),
                [case(), case(Verdict.MANUAL_REQUIRED, 'required.physical', 'physical_hil')],
                {'required_evidence': ['独立现场签名记录'], 'external_attachments': ['not-auto-imported']})
            self.assertEqual(response['exit_code'], 2)
            self.assertFalse(response['summary']['all_required_passed'])
            self.assertEqual(response['coverage']['stages']['physical_hil']['counts'], {'MANUAL_REQUIRED': 1})

    def test_only_periodic_status_replay_is_not_overall_pass(self):
        with tempfile.TemporaryDirectory(prefix='cli-status-only-') as folder:
            path = Path(folder) / 'raw.jsonl'
            path.write_text(json.dumps({'direction': 'rx', 'data_hex': wire.encode_frame(status_frame(wire.TYPE_STATUS)).hex()}), encoding='utf-8')
            rows = report.replay_log(path)
            self.assertTrue(any(r.verdict == Verdict.INCONCLUSIVE for r in rows))
            self.assertEqual(report.write_report(Path(folder), rows, {})['exit_code'], 2)

    def test_native_memory_client_log_timing_and_missing_metadata(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        from tests.serial_protocol_assistant.cli_simulator import MemoryTransport
        with tempfile.TemporaryDirectory(prefix='cli-memory-replay-') as folder:
            client = ProtocolClient(MemoryTransport(), Path(folder), heartbeat=False)
            client.start()
            try:
                response = client.request(wire.COMMANDS['GET_STATUS'], 1)
                self.assertEqual(response.axis, 1)
                client.emergency_stop('offline test')
                self.assertTrue(client.wait_stops(1.0))
            finally:
                client.close()
            rows = report.replay_log(Path(folder) / 'raw.jsonl')
            self.assertFalse(any(r.verdict == Verdict.FAIL for r in rows), [r.detail for r in rows])
            self.assertTrue(all(r.verdict == Verdict.PASS for r in rows))
            self.assertTrue(all(r.stage == 'sim' and r.evidence['offline'] for r in rows))
            # Reproduce old native logs without inventing runtime defaults.
            records = [json.loads(line) for line in (Path(folder) / 'raw.jsonl').read_text(encoding='utf-8').splitlines()]
            for record in records:
                for field in ('timeout_ms', 'request_timeout_ms', 'response_timeout_ms'):
                    record.pop(field, None)
            no_timeout = Path(folder) / 'raw-no-timeout.jsonl'
            no_timeout.write_text('\n'.join(json.dumps(r) for r in records), encoding='utf-8')
            incomplete = report.replay_log(no_timeout)
            self.assertTrue(any(r.case_id == 'replay.timing' and r.verdict == Verdict.INCONCLUSIVE for r in incomplete))
            self.assertEqual(report.write_report(Path(folder) / 'incomplete', incomplete, {})['exit_code'], 2)


    def test_native_heartbeat_and_automatic_diagnostic_raw_log_replay(self):
        from tests.serial_protocol_assistant.cli_client import ProtocolClient
        from tests.serial_protocol_assistant.cli_simulator import MemoryTransport
        with tempfile.TemporaryDirectory(prefix='cli-hb-replay-') as folder:
            client = ProtocolClient(MemoryTransport(), Path(folder), heartbeat=True)
            client.start()
            try:
                record = client.wait_diagnostic(2.0)
                self.assertIsNotNone(record)
                self.assertTrue(record['persisted'])
                response = client.request(wire.COMMANDS['GET_STATUS'], 2)
                self.assertEqual(response.axis, 2)
                client.emergency_stop('offline heartbeat test')
                self.assertTrue(client.wait_stops(1.0))
            finally:
                client.close()
            rows = report.replay_log(Path(folder) / 'raw.jsonl')
            self.assertFalse(any(r.verdict == Verdict.FAIL for r in rows), [r.detail for r in rows])
            self.assertTrue(any(r.case_id.startswith('replay.blob.') and r.verdict == Verdict.PASS for r in rows))
            self.assertTrue(all(r.verdict == Verdict.PASS for r in rows))
            self.assertEqual(report.write_report(Path(folder) / 'replay', rows, {})['exit_code'], 0)
            # Heartbeat is a one-way TX, not a request requiring ordinary ACK.
            self.assertFalse(any(r.case_id.endswith('.2.0') and r.case_id.startswith('replay.missing.') for r in rows))

    def test_stop_all_inconsistent_axis_terminals_fail_replay(self):
        with tempfile.TemporaryDirectory(prefix='cli-stop-all-') as folder:
            for payload in (b'\0\0', struct.pack('<HHHH', 0, 0, 1, 0)):
                request = wire.make_request(wire.COMMANDS['STOP_ALL'], 0, sequence=7)
                response = wire.Frame(wire.TYPE_RESPONSE, 7, wire.COMMANDS['STOP_ALL'], 0, payload)
                records = [{'direction': direction, 'raw_hex': wire.encode_frame(frame).hex(),
                            'monotonic_ms': stamp, 'timeout_ms': 100}
                           for direction, frame, stamp in [('tx', request, 0), ('rx', response, 1)]]
                path = Path(folder) / 'raw.jsonl'
                path.write_text('\n'.join(json.dumps(r) for r in records), encoding='utf-8')
                self.assertTrue(any(r.verdict == Verdict.FAIL for r in report.replay_log(path)))


class TransmissionAuditTests(unittest.TestCase):
    replay = ReplayTests.replay
    record = ReplayTests.record
    request_response = ReplayTests.request_response

    def native_exchange(self, *, timeout=100, response_time=20, commit_time=30):
        tx, rx = self.request_response(timeout=timeout, response_time=response_time)
        attempt = {**tx, 'kind': 'tx_attempt', 'direction': 'tx_attempt'}
        commit = {**tx, 'kind': 'tx_raw', 'direction': 'tx', 'monotonic_ms': commit_time}
        return [attempt, rx, commit]

    def test_response_before_postwrite_commit_is_correlated_using_attempt_time(self):
        rows, code = self.replay(self.native_exchange())
        self.assertEqual(code, 0)
        response = next(r for r in rows if r.case_id.startswith('replay.response.'))
        self.assertTrue(response.evidence['timing_verified'])
        self.assertEqual(response.evidence['tx_line'], 1)
        self.assertEqual(response.evidence['commit_line'], 3)

    def test_late_response_cannot_use_later_commit_time_to_pass(self):
        rows, code = self.replay(self.native_exchange(timeout=10, response_time=20, commit_time=30))
        self.assertEqual(code, 1)
        self.assertFalse(any(r.case_id.startswith('replay.response.') and r.verdict == Verdict.PASS for r in rows))

    def test_aborted_failed_or_missing_commit_never_counts_as_transmitted(self):
        records = self.native_exchange()
        request = wire.make_request(wire.COMMANDS['STOP'], 1, sequence=7)
        key = {'sequence': request.sequence, 'command': request.command, 'axis': request.axis}
        for kind in ('tx_cancelled', 'tx_failed', None):
            with self.subTest(kind=kind):
                data = [records[0]]
                if kind is not None:
                    data.append({'kind': kind, **key, 'monotonic_ms': 1})
                rows, code = self.replay(data)
                self.assertEqual(code, 1 if kind == 'tx_failed' else 2)
                self.assertFalse(any(r.case_id.startswith('replay.missing.') for r in rows))
                self.assertFalse(any(r.verdict == Verdict.PASS for r in rows))
                # A forged response does not complete an unsent request.
                rows, code = self.replay(data + [records[1]])
                self.assertEqual(code, 1)
                self.assertFalse(any(r.case_id.startswith('replay.response.') for r in rows))

    def test_conflicting_or_orphan_commit_fails(self):
        records = self.native_exchange()
        cancelled = {'kind': 'tx_cancelled', 'sequence': 7, 'command': wire.COMMANDS['STOP'],
                     'axis': 1, 'monotonic_ms': 1}
        altered = {**records[2], 'raw_hex': wire.encode_frame(wire.make_request(wire.COMMANDS['STOP'], 2, sequence=7)).hex()}
        for data in ([records[0], cancelled, records[2]], [records[0], altered],
                     [records[0], records[2], records[2]],
                     [records[0], {**records[2], 'timeout_ms': 200}]):
            self.assertEqual(self.replay(data)[1], 1)

    def test_intent_direction_alias_does_not_grant_transmission(self):
        for marker in ('kind', 'event'):
            records = self.native_exchange()
            records[0].pop('kind')
            records[0][marker] = 'tx_attempt'
            records[0]['direction'] = 'tx'
            rows, code = self.replay(records[:2])
            self.assertEqual(code, 1)
            self.assertFalse(any(r.case_id.startswith('replay.response.') for r in rows))

    def test_timestamp_only_native_log_keeps_timing_inconclusive(self):
        tx, rx = self.request_response()
        records = []
        for source in (tx, rx):
            records.append({'timestamp': source['monotonic_ms'] / 1000,
                            'kind': source['direction'] + '_raw', 'direction': source['direction'],
                            'data_hex': source['raw_hex']})
        rows, code = self.replay(records)
        self.assertEqual(code, 2)
        self.assertTrue(any(r.case_id == 'replay.timing' for r in rows))
        self.assertFalse(next(r for r in rows if r.case_id.startswith('replay.response.')).evidence['timing_verified'])

    def test_canonical_manifest_timeout_and_early_alias_are_supported(self):
        for field in ('request_timeout_ms', 'response_timeout_ms'):
            records = self.request_response()
            records[0].pop('timeout_ms')
            wrapped = {'records': records, 'manifest': {field: 100}}
            self.assertEqual(self.replay(json.dumps(wrapped))[1], 0)
        records = self.request_response()
        records[0]['response_timeout_ms'] = 200
        self.assertEqual(self.replay(records)[1], 1)

    def test_invalid_event_and_reverse_time_fail_as_results(self):
        for data in ([{'direction': []}], self.native_exchange(response_time=20, commit_time=10)):
            rows, code = self.replay(data)
            self.assertEqual(code, 1)
            self.assertTrue(any(r.verdict == Verdict.FAIL for r in rows))


if __name__ == '__main__':
    unittest.main()
