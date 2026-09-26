import unittest
from mix10 import predecessor_ready
class SequenceTests(unittest.TestCase):
 def test_running_does_not_start_successor(self):
  self.assertFalse(predecessor_ready({'status':'running','completed_runs':2}))
 def test_only_completed_and_restored_block_starts_successor(self):
  self.assertTrue(predecessor_ready({'status':'complete','completed_runs':3,'settings_restored':True}))
 def test_failed_or_incomplete_restoration_blocks_successor(self):
  for s in ({'status':'stopped'}, {'status':'complete','completed_runs':2,'settings_restored':True}, {'status':'complete','completed_runs':3,'settings_restored':False}):
   with self.assertRaises(RuntimeError): predecessor_ready(s)
if __name__=='__main__': unittest.main()
