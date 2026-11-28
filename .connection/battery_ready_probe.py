import subprocess, json
from pathlib import Path
remote = r"""
import sys,time,json,struct,subprocess,collections,math,statistics,yaml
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
facts=yaml.safe_load(open('/root/navigation_validation/stage0/timed_candidate_facts.yaml').read());candidate=facts['stage0_candidate']
result['candidate_geometry']={k:candidate[k] for k in ['encoder_ticks_per_revolution_initial','left_radius_m','right_radius_m','track_m']}
z=[math.degrees(math.radians(x.gyro[2]*candidate['gyro_range_dps']/32768)-candidate['gyro_bias_rad_s'][2]) for x in samples]
result['gyro_z_mean_deg_s']=statistics.mean(z) if z else None
result['gyro_z_rms_deg_s']=math.sqrt(statistics.mean(x*x for x in z)) if z else None
result['ready_for_reviewed_straight_trial']=bool(result['imu_online'] and fault is None and len(samples)>400 and len(enc)>80 and not gaps and not result['encoder_nonzero_frames'] and z and abs(statistics.mean(z))<.02 and result['candidate_geometry']=={'encoder_ticks_per_revolution_initial':1456,'left_radius_m':.0335,'right_radius_m':.0335,'track_m':.11})
print(json.dumps(result))
"""
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'],input=remote,text=True,capture_output=True,timeout=25)
if r.returncode:
 print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout)
Path('.connection/logs/2026-11-16-battery-ready-probe01.json').write_text(json.dumps(d,indent=2),encoding='utf-8')
print(json.dumps(d))
