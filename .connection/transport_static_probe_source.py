
import time,serial,subprocess,yaml,json,collections,os,fcntl,array,termios,pathlib,sys
sys.path.insert(0,'/root/navigation_validation/stage0')
from protocol import Parser
root=pathlib.Path('/root/navigation_validation');f=yaml.safe_load((root/'stage0/timed_candidate_facts.yaml').read_bytes());dev=f['mcu_protocol']['stable_link'];target=str(pathlib.Path(dev).resolve())
assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip(),'serial occupied'
def owners():
 out=[]
 for p in pathlib.Path('/proc').iterdir():
  if not p.name.isdigit():continue
  try:
   if any(os.readlink(x)==target for x in (p/'fd').iterdir()):out.append([int(p.name),(p/'comm').read_text().strip()])
  except OSError:pass
 return out
def errors(fd):
 a=array.array('i',[0]*20)
 try:
  fcntl.ioctl(fd,0x545D,a,True)
  return dict(zip(['cts','dsr','rng','dcd','rx','tx','frame','overrun','parity','brk','buf_overrun'],a[:11]))
 except OSError as e:return {'unavailable_errno':e.errno}
p=Parser();chunks=[];frames=[];checks=[];began=time.monotonic();lastcheck=0
with serial.Serial(dev,f['mcu_protocol']['baudrate_from_driver'],timeout=.002,exclusive=True) as s:
 start_errors=errors(s.fileno());attrs=termios.tcgetattr(s.fileno());flags={'IXON':bool(attrs[0]&termios.IXON),'IXOFF':bool(attrs[0]&termios.IXOFF),'ISTRIP':bool(attrs[0]&termios.ISTRIP),'CRTSCTS':bool(attrs[2]&termios.CRTSCTS),'baudrate':s.baudrate,'ispeed_constant':attrs[4],'ospeed_constant':attrs[5]}
 while time.monotonic()-began<30:
  data=s.read(s.in_waiting or 1);t=time.monotonic()
  if data:chunks.append([time.time(),t,data.hex()])
  for ident,payload in p.feed(data):frames.append([t,ident,payload.hex()])
  if t-lastcheck>.5:
   checks.append([t,owners()]);lastcheck=time.monotonic()
 end_errors=errors(s.fileno())
seq=[]
for t,i,h in frames:
 if i==12:
  b=bytes.fromhex(h);seq.append([t,int.from_bytes(b[:4],'little'),int.from_bytes(b[4:],'little')])
gaps=[]
for a,b in zip(seq,seq[1:]):
 delta=((b[2]&32767)-(a[2]&32767))%32768
 if delta!=1:gaps.append({'before':a,'after':b,'sequence_delta':delta})
foreign={tuple(y) for x in checks for y in x[1] if y[0]!=os.getpid()}
r={'duration_s':time.monotonic()-began,'frame_counts':dict(collections.Counter(hex(x[1]) for x in frames)),'discarded_bytes':p.discarded,'metadata_sequence_gaps':gaps,'start_driver_errors':start_errors,'end_driver_errors':end_errors,'termios':flags,'foreign_serial_owners':sorted(foreign),'self_pid':os.getpid(),'ownership_checks':checks,'raw_chunks':chunks,'frames':frames}
(root/'logs/2026-11-16-transport-static30.json').write_text(json.dumps(r,indent=2));print(json.dumps({k:v for k,v in r.items() if k not in ('ownership_checks','raw_chunks','frames')}))
