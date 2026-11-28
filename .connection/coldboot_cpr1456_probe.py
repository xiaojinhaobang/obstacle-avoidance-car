import subprocess, json
from pathlib import Path
remote = r"""
import sys,time,json,struct,subprocess,collections
sys.path.insert(0,'/root/navigation_validation/stage0')
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu
import serial
dev='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip(),'serial occupied'
timed=TimedImu();samples=[];fault=None
p=Parser();counts=collections.Counter();diag=[];enc=[];gaps=[];previous=None
start=time.monotonic()
with serial.Serial(dev,115200,timeout=.02,exclusive=True) as port:
 while time.monotonic()-start<5:
  for ident,data in p.feed(port.read(port.in_waiting or 1)):
   counts[hex(ident)]+=1
   if fault is None:
    try:
     sample=timed.feed(ident,data)
     if sample is not None:samples.append(sample)
    except ProtocolError as ex:fault=str(ex)
   if ident==9:diag.append(list(data))
   if ident==10:
    row=struct.unpack('<hhBB',data);enc.append(row)
    if previous is not None and (row[2]-previous)%256!=1:gaps.append([previous,row[2]])
    previous=row[2]
result={'seconds':time.monotonic()-start,'frame_counts':dict(counts),'diagnostics':diag,'encoder_frames':len(enc),'encoder_nonzero_frames':sum(bool(x[0] or x[1]) for x in enc),'encoder_sequence_gaps':gaps,'discarded_bytes':p.discarded,'serial_closed':True,'motor_commands_sent':False,'imu_online':bool(diag) and all(x[0]==56 and x[1]==1 for x in diag)}
result.update(complete_timed_samples=len(samples),timing_fault=fault,mcu_delta_us_min_max=[min(x.delta_us for x in samples if x.delta_us is not None),max(x.delta_us for x in samples if x.delta_us is not None)] if len(samples)>1 else None,imu_frequency_hz=(len(samples)-1)*1e6/samples[-1].elapsed_us if len(samples)>1 else None,boot_id=open('/proc/sys/kernel/random/boot_id').read().strip(),uptime_s=float(open('/proc/uptime').read().split()[0]))
print(json.dumps(result))
"""
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'],input=remote,text=True,capture_output=True,timeout=25)
if r.returncode:
 print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout)
Path('.connection/logs/2026-11-16-cpr1456-coldboot-probe.json').write_text(json.dumps(d,indent=2),encoding='utf-8')
print(json.dumps(d))
