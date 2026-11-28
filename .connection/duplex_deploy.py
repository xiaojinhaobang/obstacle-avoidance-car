import io,tarfile,subprocess,json,hashlib
from pathlib import Path
files=['encoder_velocity.py', 'unified_sensor_core.py', 'unified_sensor_reader.py', 'duplex_base_bridge.py', 'command_gate.py', 'sensor_interfaces.yaml', 'duplex_interfaces.yaml', 'protocol.py', 'timed_protocol.py', 'body_yaw_math.py', 'robot_clock.py']
buf=io.BytesIO()
with tarfile.open(fileobj=buf,mode='w') as archive:
 for name in files:archive.add(Path('stage0')/name,arcname=name)
remote="""import sys,tarfile,io,json,hashlib,time,shutil,importlib
from pathlib import Path
for module in ['rclpy','serial','yaml','nav_msgs.msg','sensor_msgs.msg','std_msgs.msg','geometry_msgs.msg','rcl_interfaces.msg']:
 importlib.import_module(module)
root=Path('/root/navigation_validation/stage0/duplex_candidate');root.mkdir(parents=True,exist_ok=True)
written=[]
with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read()),mode='r:') as archive:
 for member in archive.getmembers():
  assert member.isfile() and '/' not in member.name and '..' not in member.name
  target=root/member.name;data=archive.extractfile(member).read()
  if target.exists() and target.read_bytes()!=data:shutil.copy2(target,target.with_name(target.name+'.backup-'+str(time.time_ns())))
  target.write_bytes(data);written.append({'path':str(target),'sha256':hashlib.sha256(data).hexdigest()})
print(json.dumps({'dependencies_imported':True,'files':written,'original_packages_modified':False}))
"""
import shlex
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote('source /opt/ros/humble/setup.bash && python3 -c '+shlex.quote(remote))],input=buf.getvalue(),capture_output=True,timeout=30)
if r.returncode:print(r.stderr.decode(errors='replace'));raise SystemExit(r.returncode)
d=json.loads(r.stdout);Path('.connection/logs/2026-11-16-duplex-deploy.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps({'dependencies_imported':d['dependencies_imported'],'files_written':len(d['files']),'original_packages_modified':False}))
