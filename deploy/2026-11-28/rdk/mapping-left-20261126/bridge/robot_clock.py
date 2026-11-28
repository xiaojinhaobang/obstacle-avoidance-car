#!/usr/bin/env python3
"""ntpd-aware startup gate and last-synchronized-time floor; no robot control."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time


def assess(peers, variables, now):
    selected_row = next((x.split() for x in peers.splitlines() if x.startswith('*')), None)
    selected = selected_row[0][1:] if selected_row else None
    fields = dict(re.findall(r'(\w+)=([^,\s]+)', variables))
    reasons = []
    try:
        stratum = int(fields.get('stratum', '16'))
        offset_ms = float(fields.get('offset', 'nan'))
        tc = int(fields.get('tc', '6'))
        ref = int(fields.get('reftime', '0').split('.')[0], 16) - 2208988800
        ref = min((ref + era * (1 << 32) for era in range(-1, 3)), key=lambda x: abs(now-x))
        age = now - ref
        if selected_row and len(selected_row) >= 7:
            when = selected_row[4]
            reachable = int(selected_row[6], 8) != 0
            match = re.fullmatch(r'(\d+)([mhd]?)', when)
            peer_age = int(match[1]) * {'': 1, 'm': 60, 'h': 3600, 'd': 86400}[match[2]] if match else (0 if when == '-' and reachable else math.inf)
            poll = int(selected_row[5])
        else:
            peer_age, poll, reachable = math.inf, 64, False
    except (ValueError, OverflowError):
        return {'ready': False, 'reasons': ['NTP_STATE_UNPARSABLE']}
    if selected is None or fields.get('leap') != '00' or not 1 <= stratum < 16:
        reasons.append('NTP_NOT_SYNCHRONIZED')
    if not math.isfinite(offset_ms) or abs(offset_ms) >= 50:
        reasons.append('NTP_OFFSET_NOT_BELOW_50MS')
    if not reachable or peer_age > 3 * poll:
        reasons.append('SELECTED_NTP_PEER_STALE_OR_UNREACHABLE')
    # ntpd's reference epoch tracks the clock/filter update, not every received
    # packet. Check actual peer receipt freshness separately; allow one 8-stage
    # filter window for the system reference, while rejecting a wrong calendar.
    if not -2 <= age <= max(180, 8 * poll):
        reasons.append('NTP_REFERENCE_STALE_OR_LOCAL_DATE_WRONG')
    return {'ready': not reasons, 'reasons': reasons, 'peer': selected, 'stratum': stratum,
            'offset_ms': offset_ms, 'reference_age_s': age, 'peer_age_s': peer_age,
            'peer_poll_s': poll, 'utc_epoch': now}


def status():
    try:
        peers = subprocess.run(['ntpq', '-pn'], capture_output=True, text=True, timeout=3)
        rv = subprocess.run(['ntpq', '-c', 'rv'], capture_output=True, text=True, timeout=3)
        if peers.returncode or rv.returncode:
            return {'ready': False, 'reasons': ['NTP_QUERY_FAILED']}
        return assess(peers.stdout, rv.stdout, time.time())
    except (OSError, subprocess.TimeoutExpired):
        return {'ready': False, 'reasons': ['NTP_QUERY_UNAVAILABLE']}


def wait_ready(timeout=90, stable_seconds=3):
    start = time.monotonic()
    stable_at = previous_offset = None
    latest = {}
    while time.monotonic() - start < timeout:
        latest = status()
        mono, wall = time.monotonic(), time.time()
        offset = wall - mono
        if not latest['ready'] or (previous_offset is not None and abs(offset-previous_offset) >= .02):
            stable_at = None
        elif stable_at is None:
            stable_at = mono
        previous_offset = offset
        if stable_at is not None and mono - stable_at >= stable_seconds:
            latest['stable_seconds'] = mono - stable_at
            return latest
        time.sleep(.25)
    raise RuntimeError('CLOCK_NOT_READY: ' + json.dumps(latest))


def save_good(path, result):
    if not result.get('ready'):
        raise RuntimeError('refusing to save unsynchronized time')
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    data = {**result, 'utc_epoch': time.time(), 'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}
    temp = p.with_name(p.name + '.tmp')
    with temp.open('w') as f:
        os.chmod(temp, 0o600)
        json.dump(data, f)
        f.flush()
        os.fsync(f.fileno())
    temp.replace(p)
    directory = os.open(str(p.parent), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def restore_decision(saved, now):
    epoch = float(saved['utc_epoch'])
    if not math.isfinite(epoch) or epoch <= 0 or not saved.get('ready'):
        raise ValueError('invalid saved synchronized time')
    return epoch if epoch > now + 1 else None


def main():
    p = argparse.ArgumentParser()
    p.add_argument('action', choices=['status', 'wait', 'save', 'restore'])
    p.add_argument('--timeout', type=float, default=90)
    p.add_argument('--state', default='/var/lib/robot-clock/last-good-utc.json')
    p.add_argument('--save', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    a = p.parse_args()
    if a.action == 'restore':
        if not Path('/dev/rtc0').exists():
            raise RuntimeError('RTC_NOT_INITIALIZED: restore must run after hobot-modules-load.service')
        path = Path(a.state)
        if not path.exists():
            print(json.dumps({'restored': False, 'reason': 'no saved time'}))
            return
        before = time.time()
        target = restore_decision(json.loads(path.read_text()), before)
        if target is not None and not a.dry_run:
            time.clock_settime(time.CLOCK_REALTIME, target)
        print(json.dumps({'restored': target is not None and not a.dry_run, 'target_epoch': target,
                          'before_epoch': before, 'after_epoch': time.time(), 'monotonic_s': time.monotonic(),
                          'rtc_present': True, 'dry_run': a.dry_run}))
        return
    result = wait_ready(a.timeout) if a.action == 'wait' else status()
    if (a.save or a.action == 'save') and result['ready']:
        save_good(a.state, result)
    print(json.dumps(result))
    if not result['ready']:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
