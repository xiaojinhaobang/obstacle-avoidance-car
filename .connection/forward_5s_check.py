import subprocess,json
from pathlib import Path
remote=r"""
import serial,time,json,subprocess,statistics
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip(),'serial port occupied'
s=serial.Serial('/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',115200,timeout=0.005)
buf=bytearray();allframes=[];writes=[];result={}
def poll():
 buf.extend(s.read(s.in_waiting or 1))
 while len(buf)>=11:
  f=bytes(buf[:11])
  if f[0]==85 and f[1:3]==bytes([2,6]) and f[10]==187 and sum(f[3:9])%256==f[9]:
   l=int.from_bytes(f[4:6],'little')*(1 if f[3]==255 else -1);r=int.from_bytes(f[7:9],'little')*(1 if f[6]==255 else -1)
   allframes.append({'t':time.monotonic(),'left_mm_s':l,'right_mm_s':r});del buf[:11]
  else:del buf[0]
def frame(l,r):
 data=bytes([255 if l>=0 else 0,abs(l)&255,abs(l)>>8,255 if r>=0 else 0,abs(r)&255,abs(r)>>8]);return bytes([85,1,6])+data+bytes([sum(data)%256,187])
def interval(seconds,left=None,right=None):
 start=time.monotonic();next_send=start;begin=len(allframes)
 while time.monotonic()-start<seconds:
  now=time.monotonic()
  if left is not None and now>=next_send:
   s.write(frame(left,right));writes.append({'t':now,'left':left,'right':right});next_send+=0.05
  poll()
 return allframes[begin:]
try:
 baseline=interval(2)
 assert len(baseline)>=20,'too few feedback frames'
 assert all(x['left_mm_s']==0 and x['right_mm_s']==0 for x in baseline[-10:]),'wheels not stationary: aborting before motion'
 result['baseline_last10_zero']=True
 for name,l,r in [('forward',50,50)]:
  moving=interval(5,l,r)
  stopped=interval(2,0,0)
  good=all(x['left_mm_s']==0 and x['right_mm_s']==0 for x in stopped[-5:]) and len(stopped)>=10
  result[name]={'command_mm_s':[l,r],'duration_sec':5,'feedback_count':len(moving),'moving_feedback':moving,'stop_last5':stopped[-5:],'stop_zero':good}
  assert good,'stop not confirmed; aborting next motion'
finally:
 try:interval(1.5,0,0)
 finally:s.close()
result['write_count']=len(writes);result['all_writes']=writes;print(json.dumps(result))
"""
r=subprocess.run(['ssh','-o','BatchMode=yes','rdkx5','sudo -n python3 -'],input=remote,text=True,capture_output=True,timeout=25)
Path('.connection/logs/2026-11-13-forward-5s.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},indent=2),encoding='utf-8')
if r.returncode==0:
 d=json.loads(r.stdout)
 for name in ['forward']:
  x=d[name];feedback=x['moving_feedback'];print(json.dumps({'direction':name,'command_mm_s':x['command_mm_s'],'feedback_count':len(feedback),'left_range':[min(z['left_mm_s'] for z in feedback),max(z['left_mm_s'] for z in feedback)],'right_range':[min(z['right_mm_s'] for z in feedback),max(z['right_mm_s'] for z in feedback)],'stop_zero':x['stop_zero'],'last5_moving':feedback[-5:]}))
else:print(r.stdout);print(r.stderr)
raise SystemExit(r.returncode)
