import unittest
from unittest.mock import patch
from pathlib import Path
import tempfile
from mix10 import TimelyCollector
class TimingTests(unittest.TestCase):
 def test_late_next_command_is_not_sent(self):
  with tempfile.TemporaryDirectory() as d:
   c=TimelyCollector('invalid',Path(d)); c.last_completion=100
   with patch('mix10.time.time',return_value=7301), patch('run_experiment.Collector.send_once') as send:
    with self.assertRaises(RuntimeError): c.send_once({'type':'cmd','cmd':'measure_raw'})
    send.assert_not_called()
   c.close()
 def test_timely_command_and_restoration_allowed(self):
  with tempfile.TemporaryDirectory() as d:
   c=TimelyCollector('invalid',Path(d)); c.last_completion=100
   with patch('mix10.time.time',return_value=150), patch('run_experiment.Collector.send_once') as send:
    c.send_once({'type':'cmd','cmd':'measure_raw'}); self.assertEqual(send.call_count,1)
   with patch('mix10.time.time',return_value=500), patch('run_experiment.Collector.send_once') as send:
    c.send_once({'type':'schedule','mode':1}); self.assertEqual(send.call_count,1)
   c.close()
class PublishedTimingTests(unittest.TestCase):
 def test_late_published_run_stops(self):
  with tempfile.TemporaryDirectory() as d:
   c=TimelyCollector('invalid',Path(d)); c.last_completion=100
   with patch('mix10.time.time',return_value=7301), patch('run_experiment.Collector.send_once') as send:
    with self.assertRaises(RuntimeError): c.send_once({'type':'cmd','cmd':'k'})
    send.assert_not_called()
   c.close()
class RelaxedTimingTests(unittest.TestCase):
 def test_sleep_gap_is_logged_and_allowed(self):
  with tempfile.TemporaryDirectory() as d:
   c=TimelyCollector('invalid',Path(d)); c.last_completion=100
   with patch('mix10.time.time',return_value=1844.3), patch('run_experiment.Collector.send_once') as send:
    c.send_once({'type':'cmd','cmd':'k'})
    send.assert_called_once()
   c.close()
   self.assertIn('inter_run_gap', (Path(d)/'journal.jsonl').read_text())
 def test_negative_gap_still_stops(self):
  with tempfile.TemporaryDirectory() as d:
   c=TimelyCollector('invalid',Path(d)); c.last_completion=100
   with patch('mix10.time.time',return_value=99), patch('run_experiment.Collector.send_once') as send:
    with self.assertRaises(RuntimeError): c.send_once({'type':'cmd','cmd':'k'})
    send.assert_not_called()
   c.close()
if __name__=='__main__': unittest.main()
