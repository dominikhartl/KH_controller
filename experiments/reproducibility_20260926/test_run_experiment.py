"""Offline collector checks; no network or device calls."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('run_experiment', Path(__file__).with_name('run_experiment.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def state(acid=100, mode=2):
    return {'busy': False, 'measuring': False, 'schedMode': mode,
            'config': {'max_acid_ml': 22, 'hcl_volume': acid, 'titration_vol': 9.8}}


class CollectorTests(unittest.TestCase):
    def make_collector(self, directory, fault=False, kh=8.4):
        collector = module.Collector.__new__(module.Collector)
        collector.output = Path(directory)
        collector.state = state()
        collector.expected_config = module.fixed_config(collector.state)
        collector.log = None
        collector.wait_state = lambda predicate, timeout: collector.state
        collector.sent = []
        collector.send_once = collector.sent.append
        sequence = iter([{'type': 'state', 'busy': True, 'measuring': True},
                         {'type': 'state', 'busy': False, 'measuring': False}])
        def receive():
            collector.state.update(next(sequence))
            return collector.state
        collector.receive = receive
        collector.event = lambda *args, **kwargs: None
        collector.diagnostics = lambda directory: {'measurement': {
            'run_id': 2, 'raw_run': True, 'hardware_fault': fault, 'kh_value': kh}}
        collector.fetch = lambda *args: b''
        return collector

    def test_extended_run_checks_remaining_reagent(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            collector.total_runs = 5
            collector.state['config']['hcl_volume'] = 43
            collector.expected_config = module.fixed_config(collector.state)
            with self.assertRaises(RuntimeError):
                collector.run_once(4, 1)
            self.assertEqual(collector.sent, [])

    def test_published_experiment_uses_one_normal_command(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            collector.raw_runs = False
            old = collector.diagnostics
            def normal(directory):
                result = old(directory)
                result['measurement']['raw_run'] = False
                return result
            collector.diagnostics = normal
            collector.run_once(1, 1)
            self.assertEqual(collector.sent, [{'type':'cmd','cmd':'k'}])

    def test_one_command_on_success(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            self.assertEqual(collector.run_once(1, 1), 2)
            self.assertEqual(collector.sent, [{'type': 'cmd', 'cmd': 'measure_raw'}])
            outcome = json.loads((Path(directory)/'run_01/outcome.json').read_text())
            self.assertTrue(outcome['observed_measuring'])
            self.assertTrue(outcome['completed'])

    def test_fault_and_null_result_stop_without_retry(self):
        for fault, kh in [(True, 8.4), (False, None)]:
            with self.subTest(fault=fault, kh=kh), tempfile.TemporaryDirectory() as directory:
                collector = self.make_collector(directory, fault, kh)
                with self.assertRaises(RuntimeError):
                    collector.run_once(1, 1)
                self.assertEqual(len(collector.sent), 1)
                outcome = json.loads((Path(directory)/'run_01/outcome.json').read_text())
                self.assertFalse(outcome['completed'])
                self.assertEqual(outcome['run_id'], 2)

    def test_busy_restoration_is_deferred_without_send(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            collector.state['busy'] = True
            collector.connect = lambda: None
            schedule = {'type':'schedule','mode':1,'intervalHours':3,'anchorTime':1200,'slots':[]}
            self.assertFalse(collector.restore(schedule))
            self.assertEqual(collector.sent, [])
            pending = json.loads((Path(directory)/'restore_pending.json').read_text())
            self.assertEqual(pending['schedule'], schedule)

    def test_schedule_settings_and_reagent_preconditions(self):
        baseline = module.fixed_config(state())
        module.validate_run_state(state(66), baseline, 3)
        module.validate_run_state(state(44), baseline, 2)
        module.validate_run_state(state(22), baseline, 1)
        bad_states = [state(65), state(100, 1), state()]
        bad_states[-1]['config']['titration_vol'] = 10
        for bad in bad_states:
            with self.assertRaises(RuntimeError):
                module.validate_run_state(bad, baseline, 3)

    def test_override_validates_saved_schedule(self):
        schedule = {'type':'schedule','mode':1,'intervalHours':3,'anchorTime':1200,'slots':[]}
        self.assertEqual(module.validate_schedule(schedule), schedule)
        with self.assertRaises(ValueError):
            module.validate_schedule({'mode':1})

    def test_changed_settings_send_no_command(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            collector.state['config']['titration_vol'] = 11
            with self.assertRaises(RuntimeError):
                collector.run_once(1, 1)
            self.assertEqual(collector.sent, [])

    def test_disconnect_does_not_resend(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            def disconnected(): raise ConnectionError('injected')
            collector.receive = disconnected
            with self.assertRaises(ConnectionError): collector.run_once(1, 1)
            self.assertEqual(len(collector.sent), 1)

    def test_fifty_minute_limit_never_retries(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            with patch.object(module.time, 'monotonic', side_effect=[0, 3001]):
                with self.assertRaisesRegex(TimeoutError, '50-minute'):
                    collector.run_once(1, 1)
            self.assertEqual(len(collector.sent), 1)

    def test_reboot_uptime_regression_stops(self):
        with tempfile.TemporaryDirectory() as directory:
            collector = self.make_collector(directory)
            collector.last_uptime = 100
            collector.boot_failed = False
            class Socket:
                def recv(self): return '{"type":"state","uptime":1}'
            collector.ws = Socket()
            with self.assertRaisesRegex(RuntimeError, 'reboot'):
                module.Collector.receive(collector)
            self.assertTrue(collector.boot_failed)


if __name__ == '__main__':
    unittest.main()
