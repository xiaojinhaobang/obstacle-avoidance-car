import sys,time,os,signal,subprocess,json,struct,collections,select
from pathlib import Path
sys.path.insert(0,'/root/navigation_validation/stage0')
from protocol import Parser

def frame(left,right):
 data=b''.join(bytes([255 if x>=0 else 0])+struct.pack('<H',abs(x)) for x in [left,right])
 return bytes([85,1,6])+data+bytes([sum(data)&255,187])
ZERO=frame(0,0)
GUARD="""import os,sys,time,signal
signal.signal(signal.SIGHUP,signal.SIG_IGN)
fd=int(sys.argv[1]);deadline=float(sys.argv[2]);zero=bytes.fromhex(sys.argv[3])
time.sleep(max(0,deadline-time.monotonic()))
for i in range(20):
 os.write(fd,zero);time.sleep(.02)
os.close(fd)
"""
def guardian(fd,deadline):
 return subprocess.Popen([sys.executable,'-c',GUARD,str(fd),str(deadline),ZERO.hex()],pass_fds=(fd,),start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)

def self_test():
 assert frame(20,0).hex()=='550106ff1400ff000012bb'
 assert frame(0,0).hex()=='550106ff0000ff0000febb'
 r,w=os.pipe();began=time.monotonic();g=guardian(w,began+.05);os.close(w)
 assert not select.select([r],[],[],.02)[0],'guard stop early'
 chunks=[]
 while True:
  data=os.read(r,4096)
  if not data:break
  chunks.append(data)
 g.wait(timeout=2);os.close(r)
 assert b''.join(chunks)==ZERO*20 and g.returncode==0
 return {'frame_vectors':'PASS','independent_stop_guard':'PASS','nonzero_frames_sent':0,'real_serial_opened':False}

if '--self-test' in sys.argv:
 print(json.dumps(self_test()));raise SystemExit(0)
import serial
signal.signal(signal.SIGHUP,signal.SIG_IGN)
dev='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip(),'serial occupied'
prefix=Path('/root/navigation_validation/logs')/('single-wheel-'+str(time.time_ns()));prefix.parent.mkdir(exist_ok=True)
parser=Parser();rows=[];writes=[];fault=None;previous=None;last=None;guard=None;motion_sent=False;stage='baseline';start=time.monotonic()
def send(port,data,label):
 count=port.write(data);assert count==len(data),'short serial write'
 writes.append([time.monotonic(),label,data.hex()])
def read_once(port,stage):
 global previous,last
 for ident,data in parser.feed(port.read(port.in_waiting or 1)):
  if ident==11:raise RuntimeError('ENCODER_OVERFLOW')
  if ident!=10:continue
  a,b,seq,flags=struct.unpack('<hhBB',data);now=time.monotonic()
  if previous is not None and (seq-previous)%256!=1:raise RuntimeError('ENCODER_SEQUENCE_GAP')
  if previous is not None and flags&128:raise RuntimeError('MCU_REBOOT')
  ticks=flags&127;assert ticks,'zero interval';previous=seq;last=now
  rows.append([now,stage,a,b,seq,ticks])
  if stage=='baseline' and (a or b):raise RuntimeError('MOVEMENT_DURING_BASELINE')
  if max(abs(a),abs(b))*.067*3.141592653589793/1456/(ticks*.005)>.08:raise RuntimeError('MEASURED_SPEED_OVER_0_08_MPS')
 if last is not None and time.monotonic()-last>.25:raise RuntimeError('ENCODER_STALE')
with serial.Serial(dev,115200,timeout=.01,write_timeout=.1,exclusive=True) as port:
 try:
  send(port,ZERO,'initial_zero')
  while time.monotonic()-start<1.0:read_once(port,'baseline')
  assert len(rows)>=15 and last is not None and time.monotonic()-last<.15,'baseline missing'
  deadline=time.monotonic()+10.0;guard=guardian(port.fileno(),deadline)
  assert guard.poll() is None,'stop guard launch failed'
  send(port,frame(0,20),'single_nonzero_right_field_20mmps_left_field_zero');motion_sent=True
  while time.monotonic()<deadline:read_once(port,'motion')
 except Exception as e:fault=type(e).__name__+': '+str(e)
 finally:
  stage='stopping';end=time.monotonic()+2.0;next_zero=0
  while time.monotonic()<end:
   if time.monotonic()>=next_zero:
    try:send(port,ZERO,'stop_zero')
    except Exception as e:fault=fault or 'STOP_WRITE_FAILED: '+str(e)
    next_zero=time.monotonic()+.04
   try:read_once(port,'stopping')
   except Exception as e:fault=fault or str(e)
  if guard is not None:
   try:guard.wait(timeout=1)
   except subprocess.TimeoutExpired:fault=fault or 'STOP_GUARD_TIMEOUT'
settled=[x for x in rows if x[0]>=time.monotonic()-.5]
result={'output_prefix':str(prefix),'fault':fault,'motion_sent':motion_sent,'target_protocol_field':'right','left_command_mps':0,'right_command_mps':.02,'motion_limit_s':10,'nonzero_frames':sum('single_nonzero' in x[1] for x in writes),'independent_zero_guard_exit':guard.returncode if guard else None,'encoder_counts_motion_and_settling':[sum(x[i] for x in rows if x[1]!='baseline') for i in [2,3]],'settled_frame_count':len(settled),'settled_zero':len(settled)>=5 and all(not(x[2] or x[3]) for x in settled),'discarded_bytes':parser.discarded,'rows':rows,'writes':writes,'serial_closed':True,'physical_wheel_observation':'awaiting operator'}
Path(str(prefix)+'-result.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k not in ['rows','writes']}))
