"""Run the production backup script against isolated files and a fake HTTP server."""
import contextlib
import os
import json
import io
from pathlib import Path
import runpy
import sys
import tempfile
import types
import urllib.request
import unittest
from unittest.mock import patch
SCRIPT = Path(__file__).resolve().parents[2] / 'save_history.py'
FILES = ['kh.csv','ph.csv','gran.csv','precision.csv','last_titration.prog','attempts.csv']
class Response(io.BytesIO):
    status = 200
class Environment:
    def __init__(self, root): self.root = root
    def subst(self, key):
        return {'$PROJECT_DIR':str(self.root), '$BUILD_DIR':str(self.root/'build'), '$UPLOAD_PORT':'test.invalid'}[key]
    def AddPostAction(self, *args): pass
    def AddPreAction(self,*args): pass
class BackupTests(unittest.TestCase):
    def run_script(self, root, fail=False, absent=False):
        module = types.ModuleType('SCons.Script'); module.COMMAND_LINE_TARGETS=['uploadfs']
        calls=[]
        def fetch(url, timeout):
            name=(url if isinstance(url,str) else url.full_url).rsplit('/',1)[1]; calls.append(name)
            if name=='begin':return Response(json.dumps({'schema':2,'token':42,'files':[] if absent else [{'path':'/history/'+n,'size':len('retained-'+n)} for n in FILES]+[{'path':'/diagnostics/faults-a.bin','size':len('retained-faults-a.bin')}]}).encode())
            if name in ('renew','end'):return Response(b'{}')
            if name=='recovery-files': return Response(b'{"schema":1,"files":["faults-a.bin"]}')
            if fail and name=='precision.csv': raise TimeoutError('injected interruption')
            return Response(('retained-'+name).encode())
        with patch.dict(os.environ,{'KH_BACKUP_PASSWORD':'test-password'}), patch.dict(sys.modules, {'SCons':types.ModuleType('SCons'), 'SCons.Script':module}), patch('urllib.request.urlopen', fetch), patch('atexit.register'), contextlib.redirect_stdout(io.StringIO()):
            result=runpy.run_path(str(SCRIPT),init_globals={'env':Environment(root),'Import':lambda name:None})
        return result,calls
    def test_authoritative_empty_manifest_is_valid(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);(root/'data/www').mkdir(parents=True)
            (root/'data/www/app.js').write_text('original')
            result,calls=self.run_script(root,absent=True)
            self.assertEqual(calls,['begin','renew'])
            self.assertEqual(list((root/'data/history').iterdir()),[])
            result['restore_originals']()
    def test_failure_never_builds_partial_history_or_removes_ui(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); (root/'data/www').mkdir(parents=True)
            source=root/'data/www/app.js'; source.write_text('original')
            with self.assertRaisesRegex(RuntimeError,'upload cancelled'): self.run_script(root,True)
            self.assertEqual(source.read_text(),'original')
            self.assertFalse((root/'data/history').exists())
            self.assertFalse((root/'data/www/app.js.gz').exists())
    def test_preserves_every_file_including_program_and_attempts(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); (root/'data/www').mkdir(parents=True)
            (root/'data/www/app.js').write_text('original')
            result,calls=self.run_script(root)
            self.assertEqual(calls,["begin"]+FILES+["faults-a.bin","renew"])
            self.assertEqual((root/"data/diagnostics/faults-a.bin").read_bytes(),b"retained-faults-a.bin")
            for name in FILES:
                self.assertEqual((root/'data/history'/name).read_bytes(),('retained-'+name).encode())
                self.assertEqual((root/'build/history_backup'/name).read_bytes(),('retained-'+name).encode())
            result['restore_originals']()
            self.assertEqual((root/'data/www/app.js').read_text(),'original')
if __name__=='__main__': unittest.main()
