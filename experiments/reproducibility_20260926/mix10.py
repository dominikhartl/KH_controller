#!/usr/bin/env python3
"""Bounded mixing experiment (5 or 10 seconds). Never retry physical commands."""
import argparse, json, time, urllib.request, urllib.error
from pathlib import Path
from resume_remaining import ReconnectingCollector
from run_experiment import fixed_config, idle, schedule_of, utc, write_json, validate_run_state, validate_schedule

class TimelyCollector(ReconnectingCollector):
    last_completion = None
    max_gap_seconds = 7200
    def send_once(self, message):
        if message.get('cmd') in ('measure_raw', 'k') and self.last_completion is not None:
            gap = time.time() - self.last_completion
            self.event('inter_run_gap',seconds=gap,exceeds_tight_protocol=gap>90,max_seconds=self.max_gap_seconds)
            if not 0 <= gap <= self.max_gap_seconds:
                raise RuntimeError('Inter-run gap outside 0..%s seconds: %.1f; no next run' % (self.max_gap_seconds,gap))
        return super().send_once(message)
    def fetch(self, route, destination, allow_missing=False):
        try:
            with urllib.request.urlopen('http://' + self.host + route, timeout=3) as r:
                data=r.read(); status=r.status
        except urllib.error.HTTPError as e:
            if not allow_missing or e.code != 404: raise
            data=b''; status=404
        destination.write_bytes(data)
        self.event('http_saved',route=route,status=status,bytes=len(data),file=str(destination))
        return data
    def fresh(self):
        self.connect()
        return self.wait_state(lambda m:'config' in m and 'schedMode' in m,20)

def predecessor_ready(summary):
    if summary.get('status') == 'stopped':
        raise RuntimeError('Predecessor stopped; successor will not start')
    if summary.get('status') != 'complete':
        return False
    if summary.get('completed_runs') != 3 or summary.get('settings_restored') is not True:
        raise RuntimeError('Predecessor completion/restoration not verified')
    return True

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--restore-schedule',type=Path); p.add_argument('--start',action='store_true'); p.add_argument('--output',type=Path,required=True)
    p.add_argument('--mix-ms',type=int,choices=(5000,10000),default=10000)
    p.add_argument('--drop-ul',type=int,choices=(20,33,50,100),default=33)
    p.add_argument('--runs',type=int,choices=(2,3,5),default=3)
    p.add_argument('--max-gap-seconds',type=int,choices=(90,7200),default=7200)
    p.add_argument('--publish',action='store_true',help='Use single normal measurements, publishing accepted results to history and MQTT')
    p.add_argument('--after',type=Path,help='Wait for this predecessor summary to complete and restore')
    a=p.parse_args()
    if not a.start: p.error('--start required')
    if a.after:
        print('Waiting for predecessor: '+str(a.after),flush=True)
        deadline=time.monotonic()+4*3600
        while not predecessor_ready(json.loads(a.after.read_text())):
            if time.monotonic()>deadline: raise TimeoutError('Predecessor wait exceeded four hours')
            time.sleep(1)
    a.output.mkdir(parents=True,exist_ok=False)
    c=TimelyCollector('khpro.local',a.output)
    c.total_runs=a.runs
    c.max_gap_seconds=a.max_gap_seconds
    c.raw_runs=not a.publish
    summary={'status':'preparing','completed_runs':0,'started_utc':utc(),'requested_runs':a.runs,'published':a.publish,'max_gap_seconds':a.max_gap_seconds}
    write_json(a.output/'summary.json',summary)
    schedule=None; original=None; changed=False
    try:
        c.fresh()
        if not idle(c.state): raise RuntimeError('Device busy; no changes or commands sent')
        original=fixed_config(c.state)
        baseline=json.loads((Path(__file__).parent/'baseline_01/fixed_config.json').read_text())
        if original != baseline: raise RuntimeError('Settings differ from baseline; inspect before testing')
        schedule=validate_schedule(json.loads(a.restore_schedule.read_text())) if a.restore_schedule else schedule_of(c.state)
        write_json(a.output/'initial_state.json',c.state)
        write_json(a.output/'original_schedule.json',schedule)
        write_json(a.output/'original_config.json',original)
        c.histories(a.output/'history_before')
        initial=c.diagnostics(a.output)
        c.fresh()
        if not idle(c.state) or fixed_config(c.state)!=original: raise RuntimeError('State changed during preparation')
        changed=True
        write_json(a.output/'restoration_pending.json',{'schedule':schedule,'mix_delay':original['mix_delay'],'drop_ul':original['drop_ul']})
        c.send_once({'type':'schedule','mode':2})
        c.wait_state(lambda m:m.get('schedMode')==2 and idle(c.state),20)
        c.send_once({'type':'config','key':'mix_delay','value':a.mix_ms})
        c.fresh()
        if a.drop_ul != original['drop_ul']:
            c.send_once({'type':'config','key':'drop_ul','value':a.drop_ul})
            c.fresh()
        expected=dict(original,mix_delay=a.mix_ms,drop_ul=a.drop_ul)
        c.expected_config=expected
        write_json(a.output/'configured_state.json',c.state)
        validate_run_state(c.state,expected,a.runs)
        write_json(a.output/'fixed_config.json',expected)
        previous=initial.get('measurement',{}).get('run_id',0)
        for number in range(1,a.runs+1):
            summary.update(status='running',active_run=number); write_json(a.output/'summary.json',summary)
            c.connect()
            previous=c.run_once(number,previous)
            outcome=json.loads((a.output/('run_%02d'%number)/'outcome.json').read_text())
            c.last_completion=outcome['measurement']['timestamp']
            summary['completed_runs']=number; write_json(a.output/'summary.json',summary)
        c.histories(a.output/'history_after')
        summary['status']='complete'
    except BaseException as e:
        summary.update(status='stopped',error=type(e).__name__+': '+str(e))
        c.event('experiment_stopped',error=summary['error'])
    finally:
        summary['settings_restored']=False
        if changed:
            try:
                c.last_uptime=None; c.fresh()
                if not idle(c.state): raise RuntimeError('Still busy; restoration deferred')
                c.send_once({'type':'config','key':'mix_delay','value':original['mix_delay']})
                c.fresh()
                if c.state['config']['drop_ul'] != original['drop_ul']:
                    c.send_once({'type':'config','key':'drop_ul','value':original['drop_ul']})
                    c.fresh()
                if fixed_config(c.state)!=original: raise RuntimeError('Configuration restoration mismatch')
                if not c.restore(schedule): raise RuntimeError('Schedule restoration pending')
                summary['settings_restored']=True
                (a.output/'restoration_pending.json').unlink()
            except BaseException as e:
                summary['restore_error']=str(e)
        summary['ended_utc']=utc(); write_json(a.output/'summary.json',summary); c.close()
    print(json.dumps(summary),flush=True)
    return 0 if summary['status']=='complete' and summary['settings_restored'] else 1
if __name__=='__main__': raise SystemExit(main())
