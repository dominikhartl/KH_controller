#!/usr/bin/env python3
"""Collect three raw runs, once each. Importing this module never contacts a device.

Use --start only after reviewing the saved device settings and experiment bounds.
If interrupted while busy, inspect restore_pending.json and restore its schedule
only after independently confirming idle. Never rerun this output directory.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import urllib.error
import urllib.request
import websocket

EXPECTED_FIRMWARE = '0.6.0-repeatability'
RUN_TIMEOUT_SECONDS = 50 * 60
MAX_ACID_ML_PER_RUN = 22
VOLATILE_CONFIG_KEYS = {"hcl_volume", "sample_cal_age", "titration_cal_age"}
HISTORY_FILES = ('kh.csv', 'ph.csv', 'gran.csv', 'precision.csv',
                 'last_titration.prog', 'attempts.csv')


def utc():
    return datetime.now(timezone.utc).isoformat()


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def idle(state):
    # Missing status must never be interpreted as idle.
    return state.get('busy') is False and state.get('measuring') is False


def schedule_of(state):
    required = ('schedMode', 'intervalHours', 'anchorTime', 'schedule')
    if not all(key in state for key in required):
        raise RuntimeError('Full schedule is unavailable')
    return {'type': 'schedule', 'mode': state['schedMode'],
            'intervalHours': state['intervalHours'], 'anchorTime': state['anchorTime'],
            'slots': list(state['schedule'])}


def validate_schedule(schedule):
    if not isinstance(schedule, dict) or set(schedule) != {'type', 'mode', 'intervalHours', 'anchorTime', 'slots'}:
        raise ValueError('Schedule override must contain the complete saved schedule')
    if schedule['type'] != 'schedule' or schedule['mode'] not in (0, 1, 2):
        raise ValueError('Invalid schedule type or mode')
    if schedule['intervalHours'] not in (1, 2, 3, 4, 6, 8, 12, 24):
        raise ValueError('Invalid interval')
    if not isinstance(schedule['anchorTime'], int) or not 0 <= schedule['anchorTime'] < 1440:
        raise ValueError('Invalid anchor')
    slots = schedule['slots']
    if not isinstance(slots, list) or len(slots) > 8 or any(not isinstance(t, int) or not 0 <= t < 1440 for t in slots):
        raise ValueError('Invalid schedule slots')
    return schedule


def fixed_config(state):
    config = state.get('config')
    if not isinstance(config, dict):
        raise RuntimeError('Full device settings unavailable')
    return {key: value for key, value in config.items() if key not in VOLATILE_CONFIG_KEYS}


def validate_run_state(state, expected_config, remaining_runs):
    if not idle(state) or state.get('schedMode') != 2:
        raise RuntimeError('Every run requires idle status and disabled timer (schedMode 2)')
    if fixed_config(state) != expected_config:
        raise RuntimeError('Device settings/calibration changed; no command sent')
    config = state['config']
    bound = config.get('max_acid_ml')
    if not finite(bound) or not 0 < bound <= MAX_ACID_ML_PER_RUN:
        raise RuntimeError('Configured acid limit exceeds the 22 mL per-run bound or is unavailable')
    acid = config.get('hcl_volume')
    if not finite(acid) or acid < remaining_runs * MAX_ACID_ML_PER_RUN:
        raise RuntimeError('Insufficient recorded HCl for remaining runs at 22 mL each')


class Collector:
    def __init__(self, host, output):
        self.host, self.output = host, output
        self.ws = None
        self.state = {}
        self.log = None
        self.last_uptime = None
        self.boot_failed = False
        self.expected_config = None
        self.journal = (output / 'journal.jsonl').open('a', buffering=1)

    def event(self, kind, **data):
        self.journal.write(json.dumps({'utc': utc(), 'kind': kind, **data}, allow_nan=False) + '\n')
        self.journal.flush()

    def connect(self):
        if self.ws:
            try:
                self.ws.close()
            except Exception:
                pass
        self.ws = websocket.create_connection('ws://' + self.host + '/ws', timeout=5)
        self.ws.settimeout(2)
        self.state = {}
        self.event('websocket_connected')

    def receive(self):
        try:
            raw = self.ws.recv()
        except websocket.WebSocketTimeoutException:
            return None
        if not raw:
            raise ConnectionError('WebSocket disconnected')
        if isinstance(raw, bytes):
            raw = raw.decode('utf-8', 'replace')
        record = {'utc': utc(), 'payload': raw}
        if self.log:
            self.log.write(json.dumps(record) + '\n')
            self.log.flush()
        try:
            message = json.loads(raw)
        except (ValueError, TypeError):
            self.event('invalid_websocket_json', payload=raw)
            return None
        if not isinstance(message, dict):
            return None
        if message.get('type') == 'state':
            uptime = message.get('uptime')
            if finite(uptime):
                if self.last_uptime is not None and uptime < self.last_uptime:
                    self.boot_failed = True
                    raise RuntimeError('Device reboot detected; stopping experiment')
                self.last_uptime = uptime
            firmware = message.get('fwVersion')
            if firmware is not None and firmware != EXPECTED_FIRMWARE:
                raise RuntimeError('Unexpected firmware: ' + str(firmware))
            self.state.update(message)
        return message

    def wait_state(self, predicate, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            message = self.receive()
            if message and message.get('type') == 'state' and predicate(message):
                return dict(self.state)
        raise TimeoutError('Required fresh state was not observed')

    def send_once(self, message):
        # A send failure has ambiguous delivery. Caller must never retry a command.
        self.event('send_once', message=message)
        self.ws.send(json.dumps(message))

    def fetch(self, route, destination, allow_missing=False):
        url = 'http://' + self.host + route
        try:
            with urllib.request.urlopen(url, timeout=20) as response:
                status = response.status
                data = response.read()
                if status not in (200, 204):
                    raise RuntimeError('Unexpected HTTP status ' + str(status))
        except urllib.error.HTTPError as error:
            if not allow_missing or error.code != 404:
                raise
            status, data = 404, b''
        destination.write_bytes(data)
        self.event('http_saved', route=route, status=status, bytes=len(data), file=str(destination))
        if status != 200:
            write_json(destination.with_suffix(destination.suffix + '.status.json'), {'status': status})
        return data

    def diagnostics(self, directory):
        data = self.fetch('/api/diagnostics', directory / 'diagnostics.json')
        result = json.loads(data)
        if result.get('firmware') != EXPECTED_FIRMWARE:
            raise RuntimeError('Unexpected diagnostics firmware')
        return result

    def histories(self, directory):
        directory.mkdir(exist_ok=True)
        for name in HISTORY_FILES:
            self.fetch('/history/' + name, directory / name, allow_missing=True)

    def run_once(self, number, previous_id):
        directory = self.output / ('run_%02d' % number)
        directory.mkdir()
        self.log = (directory / 'websocket.jsonl').open('a', buffering=1)
        outcome = {'run': number, 'started_utc': utc(), 'command_sent': False,
                   'observed_measuring': False, 'completed': False}
        write_json(directory / 'outcome.json', outcome)
        try:
            self.wait_state(lambda msg: 'config' in msg and 'schedMode' in msg and idle(self.state), 30)
            validate_run_state(self.state, self.expected_config, getattr(self, 'total_runs', 3) + 1 - number)
            write_json(directory / 'state_before.json', self.state)
            outcome['command_sent'] = True  # Ambiguous delivery still counts as one command.
            write_json(directory / 'outcome.json', outcome)
            self.send_once({'type': 'cmd', 'cmd': 'measure_raw' if getattr(self, 'raw_runs', True) else 'k'})
            deadline = time.monotonic() + RUN_TIMEOUT_SECONDS
            last_idle_check = float("-inf")
            while time.monotonic() < deadline:
                message = self.receive()
                if message and message.get('type') == 'state' and message.get('measuring') is True:
                    outcome['observed_measuring'] = True
                if not outcome['observed_measuring'] and time.monotonic() > deadline - RUN_TIMEOUT_SECONDS + 60:
                    raise TimeoutError('Raw command did not enter measuring state within 60 seconds; no retry')
                if outcome['observed_measuring'] and idle(self.state) and time.monotonic() - last_idle_check >= 3:
                    last_idle_check = time.monotonic()
                    result = self.diagnostics(directory)
                    measurement = result.get('measurement', {})
                    run_id = measurement.get('run_id')
                    if not run_id or run_id == previous_id:
                        continue
                    if measurement.get('raw_run') is not getattr(self, 'raw_runs', True):
                        raise RuntimeError('New result does not match requested raw/published mode')
                    outcome['run_id'] = run_id
                    outcome['measurement'] = measurement
                    write_json(directory / 'state_after.json', self.state)
                    self.fetch('/api/adc', directory / 'adc.json')
                    self.fetch('/history/attempts.csv', directory / 'attempts.csv')
                    if measurement.get('hardware_fault') is not False:
                        raise RuntimeError('Hardware fault or missing hardware-fault status')
                    if not finite(measurement.get('kh_value')):
                        raise RuntimeError('Nonfinite or missing KH result')
                    outcome['completed'] = True
                    self.event('run_completed', run=number, run_id=run_id, measurement=measurement)
                    return run_id
            raise TimeoutError('50-minute run limit reached; no further command will be sent')
        except BaseException as error:
            outcome['error'] = type(error).__name__ + ': ' + str(error)
            self.event('run_stopped', run=number, error=outcome['error'])
            raise
        finally:
            outcome['ended_utc'] = utc()
            write_json(directory / 'outcome.json', outcome)
            self.log.close()
            self.log = None

    def restore(self, schedule):
        # A new connection provides a fresh full state; never abort an existing run.
        pending = {'utc': utc(), 'schedule': schedule, 'reason': 'Idle restoration not yet confirmed'}
        write_json(self.output / 'restore_pending.json', pending)
        try:
            # Reboot detection stopped the experiment; restoration may still safely happen idle.
            self.last_uptime = None
            self.connect()
            self.wait_state(lambda msg: 'schedMode' in msg, 20)
            if not idle(self.state):
                raise RuntimeError('Device still busy; schedule restoration deferred, no abort sent')
            self.send_once(schedule)
            def restored(msg):
                if 'schedMode' not in msg:
                    return False
                return schedule_of(self.state) == schedule
            self.wait_state(restored, 20)
            write_json(self.output / 'restored_state.json', self.state)
            (self.output / 'restore_pending.json').unlink()
            self.event('schedule_restored', schedule=schedule)
            return True
        except BaseException as error:
            pending['reason'] = type(error).__name__ + ': ' + str(error)
            write_json(self.output / 'restore_pending.json', pending)
            self.event('restore_pending', **pending)
            return False

    def close(self):
        if self.ws:
            self.ws.close()
        self.journal.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='khpro.local')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--restore-schedule', type=Path, help='Authorized original schedule JSON to restore instead of the actual initial schedule')
    parser.add_argument('--start', action='store_true', help='Explicitly authorize this invocation to send exactly three raw commands at most')
    args = parser.parse_args()
    if not args.start:
        parser.error('--start is required; no device contacted')
    override = validate_schedule(json.loads(args.restore_schedule.read_text())) if args.restore_schedule else None
    args.output.mkdir(parents=True, exist_ok=False)
    collector = Collector(args.host, args.output)
    schedule = None
    schedule_may_have_changed = False
    summary = {'started_utc': utc(), 'requested_runs': 3, 'completed_runs': 0, 'status': 'starting'}
    try:
        collector.log = (args.output / 'initial_websocket.jsonl').open('a', buffering=1)
        collector.connect()
        collector.wait_state(lambda msg: 'fwVersion' in msg and 'schedMode' in msg, 30)
        if collector.state.get('fwVersion') != EXPECTED_FIRMWARE or not idle(collector.state):
            raise RuntimeError('Device must be idle with firmware ' + EXPECTED_FIRMWARE)
        write_json(args.output / 'initial_state.json', collector.state)
        actual_schedule = schedule_of(collector.state)
        write_json(args.output / 'initial_schedule.json', actual_schedule)
        schedule = override if override is not None else actual_schedule
        write_json(args.output / 'original_schedule.json', schedule)
        write_json(args.output / 'restoration_source.json', {'override': str(args.restore_schedule) if args.restore_schedule else None})
        # The override covers the timer pause already performed by the supervising operator.
        schedule_may_have_changed = override is not None
        collector.expected_config = fixed_config(collector.state)
        write_json(args.output / 'fixed_config.json', collector.expected_config)
        initial = collector.diagnostics(args.output)
        collector.fetch('/api/adc', args.output / 'initial_adc.json')
        collector.histories(args.output / 'history_before')
        collector.wait_state(lambda msg: idle(collector.state), 30)
        schedule_may_have_changed = True
        collector.send_once({'type': 'schedule', 'mode': 2})
        collector.wait_state(lambda msg: msg.get('schedMode') == 2 and idle(collector.state), 30)
        validate_run_state(collector.state, collector.expected_config, 3)
        write_json(args.output / 'paused_schedule_state.json', collector.state)
        collector.log.close()
        collector.log = None
        previous_id = initial.get('measurement', {}).get('run_id')
        for number in range(1, 4):
            previous_id = collector.run_once(number, previous_id)
            summary['completed_runs'] = number
            write_json(args.output / 'summary.json', summary)
        collector.histories(args.output / 'history_after')
        summary['status'] = 'complete'
    except BaseException as error:
        summary['status'] = 'stopped'
        summary['error'] = type(error).__name__ + ': ' + str(error)
        collector.event('experiment_stopped', error=summary['error'])
    finally:
        if collector.log:
            collector.log.close()
            collector.log = None
        if schedule_may_have_changed:
            summary['schedule_restored'] = collector.restore(schedule)
        else:
            summary['schedule_restored'] = None  # No configuration was sent.
        summary['ended_utc'] = utc()
        write_json(args.output / 'summary.json', summary)
        collector.close()
    print(json.dumps(summary, indent=2))
    return 0 if summary['status'] == 'complete' and summary.get('schedule_restored') else 1


if __name__ == '__main__':
    raise SystemExit(main())
