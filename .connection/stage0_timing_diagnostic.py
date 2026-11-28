import subprocess,shlex,json
from pathlib import Path
code=r"""
import os,pty,tty,json,pathlib,subprocess,time,threading,struct,select,yaml,signal
root=pathlib.Path('/root/navigation_validation');facts=yaml.safe_load((root/'config/robot_facts.yaml').read_text());m,s=pty.openpty();tty.setraw(s);port=os.ttyname(s);os.close(s)
facts['mcu_protocol']['stable_link']=port;(root/'stage0/test_facts.yaml').write_text(yaml.safe_dump(facts))
stop=threading.Event();written=bytearray();sent=[]
def frame(i,values):
 d=struct.pack('<hhBB',*values) if i==10 else struct.pack('<hhh',*values)
 return bytes([85,i,6])+d+bytes([sum(d)%256,187])
def send():
 start=time.monotonic();seq=0;next_send=start;gap=False
 while not stop.is_set():
  now=time.monotonic();elapsed=now-start
  if now>=next_send:
   if elapsed>6 and not gap:seq=(seq+1)%256;gap=True
   count=20 if 3<elapsed<5 else 0
   try:
    os.write(m,frame(10,(count,count,seq,10)));sent.append({'seq':seq,'mono':time.monotonic(),'elapsed':elapsed});os.write(m,frame(3,(0,0,16384)));os.write(m,frame(4,(0,0,0)))
   except OSError:pass
   seq=(seq+1)%256;next_send+=0.05
  try:
   ready,_,_=select.select([m],[],[],0.005)
   if ready:written.extend(os.read(m,4096))
  except OSError:time.sleep(0.005)
thread=threading.Thread(target=send);thread.start()
try:
 p=subprocess.run(['python3',str(root/'stage0/reader.py'),'--facts',str(root/'stage0/test_facts.yaml'),'--seconds','9','--report','/tmp/stage0_pty_report.json'],text=True,capture_output=True,timeout=20)
finally:stop.set();thread.join();os.close(m)
pathlib.Path('/tmp/stage0_pty_reader.log').write_text(p.stdout+p.stderr)
assert p.returncode==0,(p.stdout,p.stderr)
r=json.loads(pathlib.Path('/tmp/stage0_pty_report.json').read_text());pathlib.Path('/tmp/stage0_sender_timing.json').write_text(json.dumps(sent));print(json.dumps({'first_received':r['timing_trace'][:6],'sent_near_receive':[x for x in sent if r['timing_trace'][0]['host_monotonic']-.2<x['mono']<r['timing_trace'][0]['host_monotonic']+.2]}),flush=True);assert r['fault']=='missing, duplicated or reordered encoder packet',r
assert len(r['trace'])>10 and r['imu_frames']>50 and r['trace'][-1][3]>0.01,r
assert len(written)==0,'reader unexpectedly wrote serial bytes'
print(json.dumps({'passed':True,'increment_frames':r['increments'],'imu_frames':r['imu_frames'],'odom_samples':len(r['trace']),'final_x_synthetic_m':r['trace'][-1][3],'latched_fault':r['fault'],'serial_bytes_written':len(written),'real_hardware_accessed':False}))
"""
env='source /opt/ros/humble/setup.bash && source /root/originbot-main/install/setup.bash && python3 -'
r=subprocess.run(['ssh','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=code,text=True,encoding='utf-8',capture_output=True,timeout=35);print(r.stdout);print(r.stderr);Path('.connection/logs/2026-11-15-stage0-timing-diagnostic.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr}),encoding='utf-8');r.check_returncode()
