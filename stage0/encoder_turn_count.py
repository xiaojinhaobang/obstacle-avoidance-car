#!/usr/bin/env python3
"""Manual wheel-turn counter, no serial write/ROS/motor interface."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import time
import serial
import yaml
from protocol import Parser,ProtocolError


class DeltaCounter:
    def __init__(self):
        self.previous=None
        self.counts=[0,0]
        self.mcu_elapsed_s=0.
        self.failed=False

    def add(self,data,integrate):
        if self.failed:raise ProtocolError('ENCODER_FAULT_LATCHED')
        left,right,seq,flags=struct.unpack('<hhBB',data)
        ticks=flags&127
        try:
            if not ticks:raise ProtocolError('ZERO_ENCODER_INTERVAL')
            if self.previous is not None:
                if flags&128:raise ProtocolError('MCU_REBOOT')
                if (seq-self.previous)%256!=1:raise ProtocolError('ENCODER_SEQUENCE_GAP')
            self.previous=seq
            if integrate:
                self.counts[0]+=left;self.counts[1]+=right;self.mcu_elapsed_s+=ticks*.005
            return left,right,seq,ticks
        except ProtocolError:
            self.failed=True
            raise


def main():
    p=argparse.ArgumentParser();p.add_argument('--facts',required=True);p.add_argument('--wheel',choices=['left','right'],required=True)
    p.add_argument('--output-prefix',required=True);p.add_argument('--seconds',type=float,default=120)
    a=p.parse_args();assert 0<a.seconds<=180
    blob=Path(a.facts).read_bytes();facts=yaml.safe_load(blob);dev=facts['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip(),'serial occupied'
    prefix=Path(a.output_prefix);stop=Path(str(prefix)+'-stop');assert not stop.exists(),'use new output prefix'
    parser=Parser();counter=DeltaCounter();began=time.monotonic();ready=None;last=None;fault=None;rows=[];last_report=0
    def state():return {'state':fault or ('READY_ZERO' if ready is not None else 'CHECKING_STATIC'),
         'fault':fault,'operator_wheel':a.wheel,'counts_in_protocol_fields':counter.counts,
         'mcu_elapsed_s':counter.mcu_elapsed_s,'encoder_frames':len(rows),'motor_commands_sent':False}
    def save():
        temp=Path(str(prefix)+'-current.tmp');temp.write_text(json.dumps(state()));temp.replace(Path(str(prefix)+'-current.json'))
    try:
        with serial.Serial(dev,facts['mcu_protocol']['baudrate_from_driver'],timeout=.01,exclusive=True) as port:
            while True:
                now=time.monotonic()
                if stop.exists() or (ready is not None and now-ready>=a.seconds):break
                for ident,data in parser.feed(port.read(port.in_waiting or 1)):
                    if ident==11:raise ProtocolError('MCU_ENCODER_OVERFLOW')
                    if ident!=10:continue
                    values=counter.add(data,ready is not None);last=time.monotonic()
                    rows.append([time.time(),last,*values,ready is not None])
                    if ready is None and (values[0] or values[1]):raise ProtocolError('WHEEL_MOVEMENT_DURING_BASELINE')
                now=time.monotonic()
                if last is None and now-began>2:raise ProtocolError('NO_ENCODER_DATA')
                if last is not None and now-last>.5:raise ProtocolError('ENCODER_STREAM_STALE')
                if ready is None and now-began>=2:
                    if len(rows)<20:raise ProtocolError('BASELINE_ENCODER_RATE_TOO_LOW')
                    ready=now;save();print(json.dumps(state()),flush=True)
                if now-last_report>1:save();last_report=now
    except ProtocolError as e:fault=str(e)
    finally:
        save();result=state();result.update(rows=rows,columns=['host_wall_s','host_mono_s','field_left_delta','field_right_delta','seq','5ms_ticks','counted'],
           facts_sha256=hashlib.sha256(blob).hexdigest(),discarded_bytes=parser.discarded,
           physical_wheel_mapping='operator confirmation and observed channel response required',
           measured_revolutions=None,counts_per_revolution=None)
        Path(str(prefix)+'-result.json').write_text(json.dumps(result,indent=2));print(json.dumps(state()),flush=True)
    if fault:raise SystemExit(2)


if __name__=='__main__':main()
