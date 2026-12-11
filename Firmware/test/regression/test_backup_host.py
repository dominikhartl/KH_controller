"""Inspect backup host selection without making any network requests."""
import os
import pathlib
import runpy
import sys
import types
import unittest
from unittest.mock import patch
SCRIPT=pathlib.Path(__file__).resolve().parents[2]/'save_history.py'
class Env:
    def __init__(self, port): self.port=port
    def subst(self, key): return self.port if key=='$UPLOAD_PORT' else '/unused'
    def AddPostAction(self,*args): pass
class BackupHostTests(unittest.TestCase):
    def host(self,port,override=''):
        module=types.ModuleType('SCons.Script'); module.COMMAND_LINE_TARGETS=[]
        with patch.dict(sys.modules,{'SCons':types.ModuleType('SCons'),'SCons.Script':module}), patch.dict(os.environ,{'KH_BACKUP_HOST':override}):
            return runpy.run_path(str(SCRIPT),init_globals={'env':Env(port),'Import':lambda _:None})['DEVICE_HOST']
    def test_serial_ports_use_http_default(self):
        for port in ('/dev/cu.usbserial-1','COM3',''):
            self.assertEqual(self.host(port),'khpro.local')
    def test_ota_and_explicit_override(self):
        self.assertEqual(self.host('192.0.2.1'),'192.0.2.1')
        self.assertEqual(self.host('/dev/cu.usbserial-1','192.0.2.2'),'192.0.2.2')
if __name__=='__main__': unittest.main()
