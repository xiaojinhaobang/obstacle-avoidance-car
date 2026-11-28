import subprocess,json
from pathlib import Path
code=r"""
import serial,time,collections,struct,math,json,statistics,subprocess,pathlib
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip(),'serial occupied'
s=serial.Serial('/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',115200,timeout=0.01);b=bytearray();frames=collections.defaultdict(list);bad=0;start=time.monotonic()
try:
 while time.monotonic()-start<30:
  b.extend(s.read(s.in_waiting or 1))
  while len(b)>=11:
   f=bytes(b[:11])
   if f[0]==85 and f[2]==6 and f[10]==187 and sum(f[3:9])%256==f[9]:frames[f[1]].append([time.monotonic()-start,list(f[3:9])]);del b[:11]
   else:bad+=1;del b[0]
finally:s.close()
def vectors(id,scale):return [[t,*[x*scale for x in struct.unpack('<hhh',bytes(d))]] for t,d in frames[id]]
a=vectors(3,2*9.80665/32768);g=vectors(4,math.radians(500)/32768)
def metrics(v):
 return {'count':len(v),'hz':(len(v)-1)/(v[-1][0]-v[0][0]) if len(v)>1 else None,'max_gap_sec':max((v[i][0]-v[i-1][0] for i in range(1,len(v))),default=0),'mean':[statistics.mean(x[i] for x in v) for i in range(1,4)] if v else [],'std':[statistics.pstdev(x[i] for x in v) for i in range(1,4)] if v else []}
result={'duration_sec':time.monotonic()-start,'accel':metrics(a),'gyro':metrics(g),'bad_bytes':bad,'diagnostics':frames[9],'nonzero_wheel_frames':sum(any(d[i]!=0 for i in [1,2,4,5]) for t,d in frames[2]),'wheel_frames':len(frames[2])}
if g:
 result['gyro_half_means']=[[statistics.mean(x[i] for x in g if lo<=x[0]<hi) for i in range(1,4)] for lo,hi in [(0,15),(15,31)]]
 result['gyro_block_means']=[[statistics.mean(x[i] for x in g if lo<=x[0]<lo+5) for i in range(1,4)] for lo in range(0,30,5)]
if a:result['accel_norm_mean']=statistics.mean(math.sqrt(sum(z*z for z in x[1:])) for x in a)
pathlib.Path('/tmp/imu_bias_capture_20261115.json').write_text(json.dumps({'result':result,'accel_samples':a,'gyro_samples':g},indent=2));print(json.dumps(result))
"""
r=subprocess.run(['ssh','-o','ConnectTimeout=6','rdkx5','sudo -n python3 -'],input=code,text=True,capture_output=True,timeout=45)
Path('.connection/logs/2026-11-15-imu-bias-capture.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},indent=2),encoding='utf-8');print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
