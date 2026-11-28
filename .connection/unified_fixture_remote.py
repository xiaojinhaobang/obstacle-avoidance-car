import os,sys,pty,time,threading,struct,subprocess,json,tempfile,math,signal
from pathlib import Path
import yaml,rclpy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String
root=Path('/root/navigation_validation/stage0/unified_candidate')
base=yaml.safe_load((root/'sensor_interfaces.yaml').read_text())
rclpy.init();node=rclpy.create_node('unified_interface_fixture');results=[]
def wire(i,p):return bytes([85,i,6])+p+bytes([sum(p)&255,187])
try:
 for case in ['normal_batched','encoder_gap','corrupt_after_ready','imu_offline','duplicate_publisher']:
  with tempfile.TemporaryDirectory(prefix='unified-fixture-') as temp:
   tmp=Path(temp);master,slave=pty.openpty();dev=os.ttyname(slave);os.close(slave)
   conf=yaml.safe_load(yaml.safe_dump(base));c=conf['stage0_unified_sensor_reader']['ros__parameters'];c.update(serial_device=dev,simulation_only=True,gyro_bias_rad_s=[0.,0.,0.])
   for key,suffix in [('odom_topic','odom'),('raw_imu_topic','raw'),('body_imu_topic','body'),('status_topic','status')]:c[key]='/fixture_'+case+'/'+suffix
   params=tmp/'params.yaml';params.write_text(yaml.safe_dump(conf));received={k:[] for k in ['odom','raw','body','status']}
   subs=[]
   for key,msgtype,param in [('odom',Odometry,'odom_topic'),('raw',Imu,'raw_imu_topic'),('body',Imu,'body_imu_topic'),('status',String,'status_topic')]:
    subs.append(node.create_subscription(msgtype,c[param],lambda m,key=key:received[key].append(m),1000))
   stop=threading.Event();start_feed=threading.Event();state={'i':0}
   def generator():
    start_feed.wait();i=0;batch=b'';next_at=time.monotonic()
    while not stop.is_set():
     now=time.monotonic()
     if now<next_at:time.sleep(min(.001,next_at-now));continue
     next_at+=.01;state['i']=i
     payload=wire(12,struct.pack('<IH',i*10000,i%32768))+wire(3,struct.pack('<hhh',0,0,16384))+wire(4,struct.pack('<hhh',0,0,0))
     if i%5==0:
      seq=(i//5+(1 if case=='encoder_gap' and i>=400 else 0))%256
      v=10 if i>=350 else 0
      payload+=wire(10,struct.pack('<hhBB',v,v,seq,10))
     if i%100==0:payload+=wire(9,bytes([0,0,104,0,72,104]) if case=='imu_offline' and i>=400 else bytes([56,1,104,0,72,104]))
     if case=='corrupt_after_ready' and i==400:payload=b'BAD'+payload
     batch+=payload
     if i<350 or i%5==0 or case!='normal_batched':
      try:os.write(master,batch)
      except OSError:pass
      batch=b''
     i+=1
   thread=threading.Thread(target=generator,daemon=True);thread.start();log=open(tmp/'process.log','w')
   proc=subprocess.Popen(['python3',str(root/'unified_sensor_reader.py'),'--seconds','7','--clock-timeout','10','--report',str(tmp/'report.json'),'--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   intruder=None
   try:
    until=time.monotonic()+24
    while proc.poll() is None and time.monotonic()<until:
     rclpy.spin_once(node,timeout_sec=.01)
     if node.count_publishers(c['odom_topic']):start_feed.set()
     if case=='duplicate_publisher' and state['i']>=400 and intruder is None:intruder=node.create_publisher(Imu,c['raw_imu_topic'],10)
    assert proc.poll() is not None,'fixture timeout'
    for _ in range(10):rclpy.spin_once(node,timeout_sec=.01)
    path=tmp/'report.json';assert path.exists(),(case,(tmp/'process.log').read_text())
    d=json.loads(path.read_text());fault=d['fault']
    expected={'normal_batched':None,'encoder_gap':'ENCODER_SEQUENCE_GAP','corrupt_after_ready':'PARSER_SYNC_LOSS_AFTER_READY','imu_offline':'IMU_IDENTITY_OR_STATUS_FAILED','duplicate_publisher':'DUPLICATE_OUTPUT_PUBLISHER'}[case]
    assert fault is None if expected is None else expected in fault,(case,fault)
    assert proc.returncode==(0 if expected is None else 2),(case,proc.returncode)
    assert received['odom'] and received['raw'] and received['body'],(case,{k:len(v) for k,v in received.items()})
    for key in ['odom','raw','body']:
     stamps=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in received[key]];assert all(b>a for a,b in zip(stamps,stamps[1:])),(case,key)
    for m in received['body']:
     assert m.header.frame_id=='base_link' and m.orientation_covariance[0]==-1 and m.linear_acceleration_covariance[0]==-1
    raw={(m.header.stamp.sec,m.header.stamp.nanosec):m.angular_velocity.z for m in received['raw']}
    assert all(raw[(m.header.stamp.sec,m.header.stamp.nanosec)]==m.angular_velocity.z for m in received['body'])
    if case=='normal_batched':
     speeds=[m.twist.twist.linear.x for m in received['odom'] if m.twist.twist.linear.x>0]
     assert speeds and max(abs(v-10*math.pi*.067/1456/.05) for v in speeds)<1e-10
    assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip(),'port not released'
    results.append({'case':case,'pass':True,'fault':fault,'messages':{k:len(v) for k,v in received.items()},'serial_released':True})
   finally:
    stop.set();start_feed.set();thread.join(timeout=1)
    if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=5)
    if intruder is not None:node.destroy_publisher(intruder)
    for s in subs:node.destroy_subscription(s)
    os.close(master);log.close()
  print(json.dumps({'progress':case,'pass':True}),flush=True)
 print(json.dumps({'pass':True,'real_hardware_opened':False,'cases':results}),flush=True)
finally:node.destroy_node();rclpy.shutdown()
