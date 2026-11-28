import subprocess,shlex,json
from pathlib import Path
remote=r"""
import os,pty,subprocess,threading,time,signal,json,pathlib,select
root=pathlib.Path('/tmp/rdk_shutdown_tests');root.mkdir(exist_ok=True)
results=[]
for case,sig in [('feedback_sigint',signal.SIGINT),('silent_sigterm',signal.SIGTERM),('partial_sigint',signal.SIGINT),('disconnect_sigint',signal.SIGINT)]:
 master,slave=pty.openpty();port=os.ttyname(slave);stop=threading.Event();wire=bytearray()
 def traffic():
  while not stop.is_set():
   try:
    ready,_,_=select.select([master],[],[],0.02)
    if ready:wire.extend(os.read(master,4096))
    if case=='feedback_sigint':os.write(master,bytes.fromhex('550206ff0000ff0000febb'))
   except OSError:break
 thread=threading.Thread(target=traffic);thread.start()
 with open(root/(case+'.log'),'w') as log:
  proc=subprocess.Popen(['/root/originbot-main/install/originbot_base/lib/originbot_base/originbot_base','--ros-args','-p','port_name:='+port.removeprefix('/dev/'),'-p','use_imu:=false','-p','auto_stop_on:=false','-r','cmd_vel:=/cmd_vel_commissioning'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  try:
   deadline=time.monotonic()+8
   while time.monotonic()<deadline:
    assert proc.poll() is None,'node exited during startup'
    if 'OriginBot Start' in (root/(case+'.log')).read_text():break
    time.sleep(0.1)
   else:raise RuntimeError('startup timeout')
   time.sleep(0.3)
   if case=='partial_sigint':os.write(master,bytes([0x55,0x02]));time.sleep(0.2)
   if case=='disconnect_sigint':
    stop.set();thread.join();os.close(master);master=-1
    deadline=time.monotonic()+4
    while time.monotonic()<deadline:
     if 'Attempting to reconnect' in (root/(case+'.log')).read_text():break
     time.sleep(0.05)
   t=time.monotonic();proc.send_signal(sig);code=proc.wait(timeout=6);elapsed=time.monotonic()-t
   time.sleep(0.1)
  finally:
   if proc.poll() is None:proc.kill();proc.wait()
   stop.set();thread.join(timeout=1)
   if master>=0:os.close(master)
   os.close(slave)
 text=(root/(case+'.log')).read_text(errors='replace')
 frames=[]
 for i in range(len(wire)-10):
  f=wire[i:i+11]
  if f[0]==85 and f[10]==187 and sum(f[3:9])%256==f[9]:frames.append(f.hex())
 stop_frame='55010600000000000000bb'
 results.append({'case':case,'exit_code':code,'exit_sec':elapsed,'terminate': 'terminate called' in text,'shutdown_reconnect': 'Attempting to reconnect' in text.split('signal_handler')[-1] if 'signal_handler' in text else None,'stop_frame_captured':stop_frame in frames,'sent_frames':frames,'log_tail':text.splitlines()[-5:]})
 assert code==0 and 'terminate called' not in text,results[-1]
 if case!='disconnect_sigint':assert stop_frame in frames,results[-1]
print(json.dumps(results));(root/'results.json').write_text(json.dumps(results,indent=2))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && python3 -'
r=subprocess.run(['ssh','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=remote,text=True,capture_output=True,timeout=65)
Path('.connection/logs/2026-11-09-shutdown-pty.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},indent=2),encoding='utf-8');print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
