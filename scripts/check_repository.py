#!/usr/bin/env python3
"""One host regression entry point. Add --build and/or --browser for those checks."""
from pathlib import Path
import argparse,os,subprocess,sys,tempfile
root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--build',action='store_true');parser.add_argument('--browser',action='store_true');args=parser.parse_args()
checks=[];node=os.environ.get('NODE','node');pio=os.environ.get('PIO','pio')
for p in sorted((root/'Firmware/test').rglob('test*.py')):checks.append((str(p.relative_to(root)),[sys.executable,str(p)]))
with tempfile.TemporaryDirectory(prefix='kh-check-') as d:
 for p in sorted((root/'Firmware/test').rglob('*.cpp')):
  if 'test_native' in p.parts:continue
  binary=str(Path(d)/str(len(checks)))
  compile_args=['c++','-std=c++17','-pthread','-I',str(root/'Firmware/src')]
  if p.name=='test_checked_preferences.cpp':compile_args+=['-I',str(root/'Firmware/test/review/stubs')]
  compile_args+=[str(p),'-o',binary]
  checks.append((str(p.relative_to(root))+' compile',compile_args));checks.append((p.name,[binary]))
  if p.name=='motor_schedule_test.cpp':checks.append(('civil DST transitions',[binary,'dst']))
 checks += [('JS syntax',[node,'--check','Firmware/data/www/app.js']),('Activity UI',[node,'Firmware/test/activity/test_activity.js']),('Review UI states',[node,'Firmware/test/review/test_ui_state.js']),('Native firmware policies',[pio,'test','-d','Firmware','-e','native'])]
 if args.browser:checks.append(('Browser integration',[node,'Firmware/test/ui/test_ui.cjs']))
 if args.build:checks.append(('ESP32 build',[pio,'run','-d','Firmware','-e','serial']))
 failed=[]
 for name,command in checks:
  try:
   result=subprocess.run(command,cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
   if result.returncode:failed.append(name);print('FAIL',name,'\n'+result.stdout[-14000:],flush=True)
   else:print('PASS',name,flush=True)
  except OSError as error:failed.append(name);print('FAIL',name,error,flush=True)
 print(f'{len(checks)-len(failed)}/{len(checks)} checks passed')
 if failed:print('Failed:',', '.join(failed))
 sys.exit(bool(failed))
