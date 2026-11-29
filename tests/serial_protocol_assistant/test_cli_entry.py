"""Entry-point checks: offline isolation, default safety and honest exit codes."""
import contextlib
import io
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from tests.serial_protocol_assistant import cli
from tests.serial_protocol_assistant.cli_contract import CaseResult, CaseSpec, Verdict
from tests.serial_protocol_assistant.test_cli_safety import filled_profile


class EntryTests(unittest.TestCase):
    def invoke(self, args):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return cli.main(args)

    def scenario_module(self):
        module = types.ModuleType('tests.serial_protocol_assistant.cli_scenarios')
        spec = CaseSpec('offline.vector','protocol','独立向量','none','sim',(1,))
        module.get_cases = lambda suite='full': [spec]
        module.run_simulation = lambda suite='full',output_dir=None: [CaseResult(spec.case_id,spec.title,spec.suite,Verdict.PASS,'sim')]
        module.run_hardware = lambda *a,**k: []
        return module

    def test_no_command_returns_help_without_connection(self):
        self.assertEqual(self.invoke([]),2)

    def test_list_cases_no_transport(self):
        with patch.dict(sys.modules, {'tests.serial_protocol_assistant.cli_scenarios':self.scenario_module()}), \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            self.assertEqual(self.invoke(['run','--list-cases']),0)
            transport.assert_not_called()

    def test_offline_sim_no_pyserial_and_independent_unique_reports(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch.dict(sys.modules, {'tests.serial_protocol_assistant.cli_scenarios':self.scenario_module(), 'serial':None}), \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            for _ in range(2):
                self.assertEqual(self.invoke(['sim','--output-dir',folder]),0)
            transport.assert_not_called()
            sessions=list(Path(folder).iterdir()); self.assertEqual(len(sessions),2)
            for session in sessions:
                report=json.loads((session/'report.json').read_text(encoding='utf-8'))
                self.assertFalse(report['manifest']['hardware_connected'])

    def test_motion_missing_profile_blocks_before_open(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            self.assertEqual(self.invoke(['run','--port','COM5','--mode','motion','--output-dir',folder]),2)
            transport.assert_not_called()

    def test_blank_template_and_wrong_units_block_before_open(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            profile=filled_profile(); profile['axes']['3']['velocity_unit']='pps'
            path=Path(folder)/'bad.json'; path.write_text(json.dumps(profile),encoding='utf-8')
            self.assertEqual(self.invoke(['wizard','--port','COM5','--mode','motion','--profile',str(path),'--output-dir',folder]),2)
            transport.assert_not_called()

    def test_refused_readiness_never_opens_port(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch.dict(sys.modules, {'tests.serial_protocol_assistant.cli_scenarios':self.scenario_module()}), \
             patch('tests.serial_protocol_assistant.cli_ui.confirm',return_value=False), \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            self.assertEqual(self.invoke(['run','--port','COM5','--output-dir',folder]),2)
            transport.assert_not_called()

    def test_tcp_is_not_real_hardware_motion(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch('tests.serial_protocol_assistant.cli_client.SocketTransport') as transport:
            profile=Path(folder)/'filled.json'; profile.write_text(json.dumps(filled_profile()),encoding='utf-8')
            self.assertEqual(self.invoke(['run','--tcp','socket://127.0.0.1:9234','--mode','motion','--profile',str(profile),'--output-dir',folder]),2)
            transport.assert_not_called()

    def test_output_failure_blocks_before_transport(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport') as transport:
            path=Path(folder)/'file'; path.write_text('not a directory')
            self.assertEqual(self.invoke(['run','--port','COM5','--output-dir',str(path)]),2)
            transport.assert_not_called()

    def test_no_global_yes_or_infinite_timeout(self):
        for args in (['run','--yes'],['run','--response-timeout','nan'],['run','--response-timeout','inf'],['run','--response-timeout','0']):
            with self.subTest(args=args), self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                cli.main(args)

    def test_missing_replay_file_not_pass(self):
        with tempfile.TemporaryDirectory() as folder, patch.dict(sys.modules,{'serial':None}):
            self.assertEqual(self.invoke(['replay',str(Path(folder)/'missing.jsonl'),'--output-dir',folder]),2)


class CleanupAndCoverageTests(unittest.TestCase):
    invoke = EntryTests.invoke
    scenario_module = EntryTests.scenario_module
    # Controlled fake transport; these checks never open a real COM port.
    def run_fake(self, folder, *, unresolved=False, stop_ok=True, missing=False,
                 operation="run", interrupt=False, profile=None, stop_raises=False, logging_complete=True):
        scenario=self.scenario_module()
        if missing:
            original=scenario.get_cases()
            scenario.get_cases=lambda suite="full": original + [CaseSpec("missing.vector","protocol","必须执行", "none", "protocol_hw")]
        row=CaseResult("offline.vector","query","protocol",Verdict.PASS,"protocol_hw")
        def hardware(*a,**k):
            if interrupt: raise KeyboardInterrupt()
            return [row]
        scenario.run_hardware=hardware
        class Client:
            def __init__(self,*a,**k):
                self.healthy=True; self.ordinary_unresolved=unresolved
                self.events=[]; self.closed=False; self.wait_count=0; self.logging_complete=logging_complete
            def start(self): pass
            def emergency_stop(self,reason): self.events.append(dict(kind="stop_sent",reason=reason))
            def wait_stops(self,timeout):
                self.wait_count+=1
                if stop_raises and self.wait_count > 1: raise OSError("stop waiter fault")
                return True if self.wait_count==1 else stop_ok
            def close(self): self.closed=True; self.healthy=False
        instances=[]
        def factory(*a,**k):
            instance=Client(*a,**k); instances.append(instance); return instance
        args=[operation,"--port","COM5","--suite","protocol","--output-dir",folder]
        if profile:
            args += ["--profile",str(profile)]
        with patch.dict(sys.modules,{'tests.serial_protocol_assistant.cli_scenarios':scenario}), \
             patch('tests.serial_protocol_assistant.cli_client.SerialTransport'), \
             patch('tests.serial_protocol_assistant.cli_client.ProtocolClient',side_effect=factory), \
             patch('tests.serial_protocol_assistant.cli_ui.confirm',return_value=True), \
             patch('tests.serial_protocol_assistant.cli_ui.run_wizard',side_effect=hardware):
            result=self.invoke(args)
        self.assertTrue(instances[0].closed)
        return result

    def test_stop_failure_or_unresolved_slot_not_success(self):
        for unresolved,stop_ok in ((True,True),(False,False)):
            with self.subTest(unresolved=unresolved,stop_ok=stop_ok), tempfile.TemporaryDirectory() as folder:
                self.assertEqual(self.run_fake(folder,unresolved=unresolved,stop_ok=stop_ok),2)

    def test_missing_hardware_or_wizard_case_is_detected(self):
        for operation in ("run","wizard"):
            with self.subTest(operation=operation), tempfile.TemporaryDirectory() as folder:
                self.assertEqual(self.run_fake(folder,missing=True,operation=operation),2)
                report=json.loads(next(Path(folder).glob("*/report.json")).read_text(encoding="utf-8"))
                self.assertIn("missing.vector",report["summary"]["missing_required"])

    def test_normal_close_false_health_does_not_fail_healthy_run(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(self.run_fake(folder),0)
            report=json.loads(next(Path(folder).glob("*/report.json")).read_text(encoding="utf-8"))
            self.assertTrue(report["manifest"]["client_healthy_before_close"])
            self.assertTrue(report["manifest"]["stop_evidence"])

    def test_stop_wait_exception_still_closes_and_not_pass(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(self.run_fake(folder,stop_raises=True),2)

    def test_incomplete_background_audit_cannot_pass(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(self.run_fake(folder,logging_complete=False),2)
            report=json.loads(next(Path(folder).glob("*/report.json")).read_text(encoding="utf-8"))
            self.assertFalse(report["manifest"]["logging_complete_at_exit"])
            audit=[row for row in report["results"] if row["case_id"]=="audit_incomplete"]
            self.assertEqual(len(audit),1)
            self.assertEqual(audit[0]["verdict"],"INCONCLUSIVE")

    def test_interrupt_returns130_and_closes(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(self.run_fake(folder,interrupt=True),130)

    def test_profile_required_external_evidence_not_protocol_pass(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"profile.json"; path.write_text(json.dumps(filled_profile()),encoding="utf-8")
            self.assertEqual(self.run_fake(folder,profile=path),2)
            report=json.loads(next(Path(folder).glob("*/report.json")).read_text(encoding="utf-8"))
            self.assertGreater(report["summary"]["counts"].get("MANUAL_REQUIRED",0),0)


if __name__ == '__main__': unittest.main()