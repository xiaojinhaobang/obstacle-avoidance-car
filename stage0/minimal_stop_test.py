"""Operator-started, direct MCU stop test. No ROS bridge claim."""
import argparse
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from command_gate import ZERO_FRAME, speed_frame
from protocol import Parser

DEVICE = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
MOTION_SECONDS = 5


def run(port, case):
    parser = Parser()
    rows, writes = [], []
    latest = {}
    seq = None
    def read(phase):
        nonlocal seq
        now = time.monotonic()
        for ident, payload in parser.feed(port.read(port.in_waiting or 1)):
            rows.append([now, phase, ident, payload.hex()])
            latest[ident] = (now, payload)
            if ident == 10:
                left, right, current, flags = struct.unpack('<hhBB', payload)
                if seq is not None and ((current-seq) % 256 != 1 or flags & 128):
                    raise RuntimeError('encoder gap or MCU reboot')
                seq = current
                if not flags & 127 or max(abs(left), abs(right)) > 28:
                    raise RuntimeError('invalid interval or excessive measured wheel speed')
                if phase == 'baseline' and (left or right):
                    raise RuntimeError('wheels not stationary')
            if ident == 9 and payload[:2] != bytes([56, 1]):
                raise RuntimeError('IMU offline')
        return now
    def send(data):
        if port.write(data) != len(data):
            raise RuntimeError('short command write')
        writes.append([time.monotonic(), data.hex()])
    def fresh(now):
        if any(k not in latest or now-latest[k][0] > limit for k, limit in [(10,.25),(13,.3),(9,1.5)]):
            raise RuntimeError('telemetry missing or stale')
    fault, guard, moved = None, None, False
    try:
        until = time.monotonic()+2
        while time.monotonic() < until:
            read('baseline')
        fresh(time.monotonic())
        initial = struct.unpack('<HHBB', latest[13][1])[0]
        # Independent process sends zero if this process stalls; never sends motion.
        guard_code = 'import os,sys,time; time.sleep(7); fd=int(sys.argv[1]); z=bytes.fromhex(sys.argv[2]); [(os.write(fd,z),time.sleep(.02)) for _ in range(20)]'
        guard = subprocess.Popen(['python3','-c',guard_code,str(port.fileno()),ZERO_FRAME.hex()],
                                 pass_fds=(port.fileno(),), start_new_session=True)
        until, next_tx = time.monotonic()+.5, 0
        while time.monotonic() < until:
            now = read('handshake'); fresh(now)
            if now >= next_tx:
                send(ZERO_FRAME); next_tx=now+.02
        count, age, state, reason = struct.unpack('<HHBB', latest[13][1])
        if state != 1 or count == initial:
            raise RuntimeError('zero handshake not accepted')
        until, next_tx = time.monotonic()+MOTION_SECONDS, 0
        while time.monotonic() < until:
            now=read('motion'); fresh(now)
            if struct.unpack('<HHBB', latest[13][1])[2] != 1:
                raise RuntimeError('MCU permission lost')
            if now >= next_tx:
                send(speed_frame(20,20)); next_tx=now+.02
        boundary = time.monotonic()
        until, next_tx = boundary+1, 0
        while time.monotonic() < until:
            now=read('stopping'); fresh(now)
            if case == 'zero' and now >= next_tx:
                send(ZERO_FRAME); next_tx=now+.02
        enc=[(t,struct.unpack('<hhBB',bytes.fromhex(p))) for t,phase,i,p in rows if i==10]
        moved=any(l or r for t,(l,r,s,f) in enc if boundary-MOTION_SECONDS <= t < boundary)
        tail=[v for t,v in enc if t >= boundary+.5]
        if not moved:
            raise RuntimeError('no encoder motion observed; stop test inconclusive')
        if len(tail)<8 or any(l or r for l,r,s,f in tail):
            raise RuntimeError('standstill not observed in final 0.5 seconds')
        if case == 'timeout':
            status=[struct.unpack('<HHBB',bytes.fromhex(p)) for t,phase,i,p in rows if i==13 and t>=boundary+.5]
            if not status or any(s!=2 or reason!=2 for c,a,s,reason in status):
                raise RuntimeError('MCU timeout state not observed')
    except BaseException as exc:
        fault=type(exc).__name__+': '+str(exc)
    finally:
        try:
            until=time.monotonic()+.4
            while time.monotonic()<until:
                send(ZERO_FRAME); time.sleep(.02)
            if guard is not None:
                guard.terminate(); guard.wait(timeout=1)
        except BaseException as exc:
            fault=fault or 'cleanup: '+str(exc)
        port.close()
    return dict(case=case, pass_test=fault is None, fault=fault, motion_observed=moved,
                rows=rows, writes=writes, serial_closed=not port.is_open,
                scope='direct MCU command/timeout and encoder standstill; not ROS bridge validation')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', choices=['zero','timeout'])
    p.add_argument('--device', default=DEVICE)
    a=p.parse_args()
    if not a.run:
        p.print_help(); return
    import serial
    if subprocess.run(['fuser',a.device],capture_output=True).stdout.strip():
        raise SystemExit('serial occupied; no takeover')
    print('Wheels must be raised; operator must be able to disconnect power.',flush=True)
    report=Path.home()/('stop-'+str(time.time_ns())+'.json')
    # Establish a writable evidence destination before opening the actuator port.
    with report.open('x') as output:
        output.write(json.dumps({'status': 'prepared; test not completed'}))
    result=run(serial.Serial(a.device,115200,timeout=.005,write_timeout=.02,exclusive=True),a.run)
    print(json.dumps({k:v for k,v in result.items() if k not in ('rows','writes')}))
    report.write_text(json.dumps(result,indent=2))
    print('Evidence: '+str(report.resolve()))
    raise SystemExit(0 if result['pass_test'] else 2)


if __name__ == '__main__':
    main()
