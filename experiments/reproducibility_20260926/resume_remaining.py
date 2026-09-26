#!/usr/bin/env python3
"""Continue only runs 2 and 3 after recovering run 1; never resend a command."""
import argparse
import json
from pathlib import Path
import time
import websocket
from run_experiment import Collector, EXPECTED_FIRMWARE, finite, fixed_config, idle, utc, write_json, validate_schedule

class ReconnectingCollector(Collector):
    def __init__(self, host, output):
        super().__init__(host, output)
        self.last_observation = time.monotonic()
        self.last_progress = 0

    def receive(self):
        try:
            message = super().receive()
            if message is not None:
                self.last_observation = time.monotonic()
                if message.get('type') == 'state' and time.monotonic() - self.last_progress >= 5:
                    write_json(self.output / 'progress.json', {'observed_utc': utc(), 'state': self.state})
                    self.last_progress = time.monotonic()
                return message
            if time.monotonic() - self.last_observation < 30:
                return None
            reason = 'No telemetry for 30 seconds'
        except (websocket.WebSocketConnectionClosedException, ConnectionError, OSError) as error:
            reason = type(error).__name__ + ': ' + str(error)
        # Reconnect only observation. Never call send_once from this path.
        self.event('observation_reconnect', reason=reason)
        for attempt in range(6):
            try:
                self.connect()  # clears stale state, preserves uptime/reboot tracking
                self.last_observation = time.monotonic()
                return None
            except (websocket.WebSocketException, OSError) as error:
                self.event('reconnect_failed', attempt=attempt + 1, error=str(error))
                time.sleep(1)
        raise ConnectionError('Observation reconnect failed six times; no more runs')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not args.start:
        parser.error('--start required')
    base = Path(__file__).resolve().parent
    recovered = json.loads((base/'baseline_01/recovered_run_01/diagnostics.json').read_text())['measurement']
    assert recovered['raw_run'] is True and recovered['hardware_fault'] is False and finite(recovered['kh_value'])
    old_summary = json.loads((base/'baseline_01/summary.json').read_text())
    assert old_summary['status'] == 'stopped'
    schedule = validate_schedule(json.loads((base/'original_schedule.json').read_text()))
    expected = json.loads((base/'baseline_01/fixed_config.json').read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    c = ReconnectingCollector('khpro.local', args.output)
    c.expected_config = expected
    summary = {'started_utc': utc(), 'status': 'starting', 'completed_runs_total': 1,
               'remaining_commands_max': 2, 'recovered_run_1': recovered}
    write_json(args.output/'summary.json', summary)
    try:
        c.connect()
        c.wait_state(lambda msg: 'config' in msg and 'schedMode' in msg, 40)
        assert c.state.get('fwVersion') == EXPECTED_FIRMWARE
        assert idle(c.state) and c.state['schedMode'] == 2
        assert fixed_config(c.state) == expected
        assert c.state.get('runId') == recovered['run_id'], 'Another run occurred; do not continue'
        write_json(args.output/'initial_state.json', c.state)
        write_json(args.output/'original_schedule.json', schedule)
        previous_id = recovered['run_id']
        for number in (2, 3):
            summary['status'] = 'running'
            summary['active_run'] = number
            write_json(args.output/'summary.json', summary)
            c.connect()  # request fresh full state immediately, not at the 30s broadcast
            previous_id = c.run_once(number, previous_id)
            summary['completed_runs_total'] = number
            write_json(args.output/'summary.json', summary)
        c.histories(args.output/'history_after')
        summary['status'] = 'complete'
    except BaseException as error:
        summary['status'] = 'stopped'
        summary['error'] = type(error).__name__ + ': ' + str(error)
        c.event('continuation_stopped', error=summary['error'])
    finally:
        summary['schedule_restored'] = c.restore(schedule)
        summary['ended_utc'] = utc()
        write_json(args.output/'summary.json', summary)
        c.close()
    print(json.dumps(summary, indent=2))
    return 0 if summary['status'] == 'complete' and summary['schedule_restored'] else 1

if __name__ == '__main__':
    raise SystemExit(main())
