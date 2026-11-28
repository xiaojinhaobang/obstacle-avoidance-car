import os,time,pty,threading,struct,subprocess,signal,json,tempfile,math
from pathlib import Path
import yaml,rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
root=Path('/root/navigation_validation/stage0/duplex_candidate');base=yaml.safe_load((root/'duplex_interfaces.yaml').read_text())
sys_path=str(root)
import sys;sys.path.insert(0,sys_path)
from protocol import Parser
rclpy.init();node=rclpy.create_node('duplex_virtual_verifier');results=[]
def wire(ident,data):return bytes([85,ident,6])+data+bytes([sum(data)&255,187])
def change(client,value):
 request=SetParameters.Request();request.parameters=[Parameter('enable_motion',Parameter.Type.BOOL,value).to_parameter_msg()];f=client.call_async(request);end=time.monotonic()+2
 while not f.done() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
 assert f.done(),'parameter response timeout'
 return f.result().results[0]
try:
 for case in ['disabled','command_expiry','normal_zero','old_firmware','duplicate_source']:
  with tempfile.TemporaryDirectory(prefix='duplex-fixture-') as name:
   temp=Path(name);master,slave=pty.openpty();dev=os.ttyname(slave);os.close(slave)
   conf=yaml.safe_load(yaml.safe_dump(base));c=conf['stage0_duplex_base_bridge']['ros__parameters'];c.update(serial_device=dev,simulation_only=True,gyro_bias_rad_s=[0.,0.,0.])
   for key,suffix in [('odom_topic','odom'),('raw_imu_topic','raw'),('body_imu_topic','body'),('status_topic','status'),('command_topic','cmd')]:c[key]='/duplex_fixture_'+case+'/'+suffix
   params=temp/'params.yaml';params.write_text(yaml.safe_dump(conf));statuses=[];odom=[];body=[]
   subs=[node.create_subscription(String,c['status_topic'],lambda m:statuses.append(json.loads(m.data)),100),node.create_subscription(Odometry,c['odom_topic'],odom.append,1000),node.create_subscription(Imu,c['body_imu_topic'],body.append,1000)]
   pub=node.create_publisher(Twist,c['command_topic'],1);extra=None;stop=threading.Event();start=threading.Event();writes=[];mcu={'state':0,'reason':0,'count':0,'last':None,'wheel':[0,0]}
   def generate():
    start.wait();parser=Parser();i=0;next_at=time.monotonic();acc=[0.,0.];sent=[0,0]
    while not stop.is_set():
     if __import__('select').select([master],[],[],.001)[0]:
      try:data=os.read(master,8192)
      except OSError:data=b''
      for ident,payload in parser.feed(data):
       if ident!=1:continue
       v=[int.from_bytes(payload[1:3],'little')*(1 if payload[0] else -1),int.from_bytes(payload[4:6],'little')*(1 if payload[3] else -1)];now=time.monotonic();writes.append([now,*v])
       if v==[0,0] or mcu['state']==1:
        mcu.update(state=1,reason=1,count=(mcu['count']+1)%65536,last=now,wheel=v)
     now=time.monotonic()
     if mcu['state']==1 and now-mcu['last']>=.3:mcu.update(state=2,reason=2,wheel=[0,0])
     if now<next_at:continue
     next_at+=.01
     for j in range(2):acc[j]+=mcu['wheel'][j]/1000*.01/(math.pi*.067/1456)
     payload=wire(12,struct.pack('<IH',i*10000,i%32768))+wire(3,struct.pack('<hhh',0,0,16384))+wire(4,struct.pack('<hhh',0,0,0))
     if i%5==0:
      values=[round(x) for x in acc];payload+=wire(10,struct.pack('<hhBB',values[0]-sent[0],values[1]-sent[1],(i//5)%256,10));sent=values
     if i%100==0:payload+=wire(9,bytes([56,1,104,0,72,104]))
     if i%10==0 and case!='old_firmware':
      age=65535 if mcu['last'] is None else min(65535,int((now-mcu['last'])*1000))
      payload+=wire(13,struct.pack('<HHBB',mcu['count'],age,mcu['state'],mcu['reason']))
     try:os.write(master,payload)
     except OSError:pass
     i+=1
   thread=threading.Thread(target=generate,daemon=True);thread.start();log=open(temp/'process.log','w')
   proc=subprocess.Popen(['python3',str(root/'duplex_base_bridge.py'),'--seconds','9','--clock-timeout','10','--report',str(temp/'report.json'),'--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   client=node.create_client(SetParameters,'/stage0_duplex_base_bridge/set_parameters');enabled=None;phase='waiting';phase_at=None;lastpub=0;ever_active=False
   try:
    until=time.monotonic()+27
    while proc.poll() is None and time.monotonic()<until:
     rclpy.spin_once(node,timeout_sec=.01);now=time.monotonic()
     if node.count_publishers(c['odom_topic']):start.set()
     ready=statuses and statuses[-1]['state']=='READY'
     if ready and phase=='waiting' and client.service_is_ready():
      if case=='disabled':phase='disabled_check';phase_at=now
      else:
       answer=change(client,True);enabled=answer.successful
       if case=='old_firmware':assert not enabled;phase='old_rejected';phase_at=now
       else:assert enabled,answer.reason;phase='zero_handshake';phase_at=now
     if now-lastpub>=.04:
      msg=Twist()
      if phase in ['disabled_check','old_rejected','active']:msg.linear.x=.02
      if phase=='active' and case=='command_expiry' and now-phase_at>.4:phase='expired_wait'
      if phase=='active' and case=='normal_zero' and now-phase_at>.5:phase='normal_idle'
      if phase=='active' and case=='duplicate_source' and now-phase_at>.3 and extra is None:extra=node.create_publisher(Twist,c['command_topic'],1)
      if phase not in ['waiting','expired_wait']:pub.publish(msg)
      lastpub=now
     if phase=='zero_handshake' and statuses and statuses[-1]['command_gate']['state']=='IDLE':phase='active';phase_at=now;ever_active=True
    assert proc.poll() is not None,'fixture timeout'
    for _ in range(10):rclpy.spin_once(node,timeout_sec=.01)
    path=temp/'report.json';assert path.exists(),(case,(temp/'process.log').read_text())
    d=json.loads(path.read_text());gate=d['command_gate'];nonzero=[x for x in writes if x[1] or x[2]]
    assert d['fault'] is None,(case,d['fault'])
    assert odom and body,(case,len(odom),len(body))
    if case in ['disabled','old_firmware']:
     assert not writes and not nonzero,(case,writes)
    else:
     assert ever_active and nonzero,(case,gate,writes)
     assert all(abs(x[1])<=40 and abs(x[2])<=40 for x in nonzero)
     if case=='command_expiry':assert gate['state']=='FAULT' and 'EXPIRED' in gate['fault'],gate
     if case=='duplicate_source':assert gate['state']=='FAULT' and any(x in gate['fault'] for x in ['MULTIPLE','SOURCE_NOT_UNIQUE']),gate
     if case=='normal_zero':assert gate['state']=='IDLE' and gate['fault'] is None,gate
     assert writes[-1][1:]==[0,0]
    assert not subprocess.run(['fuser',dev],capture_output=True).stdout.strip()
    results.append({'case':case,'pass':True,'enabled':enabled,'gate_state':gate['state'],'gate_fault':gate['fault'],'nonzero_frames':len(nonzero),'total_frames':len(writes),'odom_messages':len(odom),'body_messages':len(body),'serial_released':True,'real_hardware_opened':False})
   finally:
    stop.set();start.set();thread.join(timeout=1)
    if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=5)
    for sub in subs:node.destroy_subscription(sub)
    node.destroy_publisher(pub)
    if extra is not None:node.destroy_publisher(extra)
    node.destroy_client(client)
    os.close(master);log.close()
  print(json.dumps({'progress':case,'pass':True}),flush=True)
 print(json.dumps({'pass':True,'cases':results,'real_hardware_opened':False}),flush=True)
finally:node.destroy_node();rclpy.shutdown()
