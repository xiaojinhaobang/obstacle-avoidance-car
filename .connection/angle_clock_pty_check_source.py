
import os,pty,tty,json,time,threading,struct,tempfile,pathlib,subprocess,yaml
root=pathlib.Path('/root/navigation_validation');results=[]
def frame(i,d):return bytes([85,i,6])+d+bytes([sum(d)%256,187])
for mode in ['clock_guard','angle_only','angle_sequence_gap']:
 folder=pathlib.Path(tempfile.mkdtemp(prefix='angle-clock-pty-'));m,s=pty.openpty();tty.setraw(s);f=yaml.safe_load((root/'stage0/timed_candidate_facts.yaml').read_bytes());f['mcu_protocol']['stable_link']=os.ttyname(s);os.close(s);facts=folder/'facts.yaml';facts.write_text(yaml.safe_dump(f));prefix=folder/'obs';stop=threading.Event();written=bytearray()
 def sender():
  start=time.monotonic();n=0;next_t=start;ready=False;did_gap=False
  while not stop.is_set():
   now=time.monotonic()
   cp=pathlib.Path(str(prefix)+'-current.json')
   if cp.exists():ready=json.loads(cp.read_text())['state']=='READY_ZERO'
   if now>=next_t:
    if mode=='angle_sequence_gap' and ready and now-start>1 and not did_gap:n+=1;did_gap=True
    z=round(f['stage0_candidate']['gyro_bias_rad_s'][2]*32768/(__import__('math').radians(500)))+(round(30*32768/500) if ready else 0)
    data=frame(12,struct.pack('<IH',n*10000,n%32768))+frame(3,struct.pack('<hhh',0,0,16384))+frame(4,struct.pack('<hhh',0,0,z))+frame(9,bytes([56,1,104,0,72,104]))
    try:os.write(m,data)
    except OSError:pass
    n+=1;next_t+=.01
   try:
    import select
    if select.select([m],[],[],.001)[0]:written.extend(os.read(m,4096))
   except OSError:time.sleep(.001)
 thread=threading.Thread(target=sender);thread.start()
 # Only the child clock is changed. No system time or real serial is touched.
 child='import time,runpy,sys,json,pathlib; sys.path.insert(0,"/root/navigation_validation/stage0"); b=time.monotonic(); switch=[None]; current=pathlib.Path('+repr(str(prefix)+'-current.json')+'); '+"\n"+'def fake_wall():\n now=time.monotonic()\n if switch[0] is None and current.exists() and json.loads(current.read_text()).get("state")=="READY_ZERO":switch[0]=now+.2\n return (1794825000 if switch[0] is not None and now>=switch[0] else 946684800)+(now-b)\ntime.time=fake_wall\n'+'sys.argv='+repr(['timed_yaw_observe.py','--facts',str(facts),'--output-prefix',str(prefix),'--seconds','1.5','--baseline-seconds','.5']+(['--angle-only'] if mode!='clock_guard' else []))+'; runpy.run_path('+repr(str(root/'stage0/timed_yaw_observe.py'))+',run_name="__main__")'
 try:p=subprocess.run(['python3','-c',child],capture_output=True,text=True,timeout=8)
 finally:stop.set();thread.join();os.close(m)
 assert pathlib.Path(str(prefix)+'-result.json').exists(),p.stderr
 r=json.loads(pathlib.Path(str(prefix)+'-result.json').read_text());expected={'clock_guard':'HOST_CLOCK_STEP_OVER_50MS','angle_only':None,'angle_sequence_gap':'IMU_SEQUENCE_GAP'}[mode];assert r['fault']==expected,(mode,r['fault'],p.stderr);assert not written
 if mode=='angle_only':assert 40<r['angle_z_deg']<48 and r['published_imu']==0 and r['angle_only']
 results.append({'case':mode,'pass':True,'fault':r['fault'],'angle_z_deg':r['angle_z_deg'],'serial_bytes_written':len(written),'real_hardware_accessed':False})
print(json.dumps(results))
