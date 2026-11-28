from pathlib import Path
import re,subprocess,tarfile,io,json,hashlib,shlex
r=Path('firmware_work/stage0_duplex_watchdog')
def function(blob,name):
 match=re.search(r'(?m)^(?:void|float|int)\s+'+re.escape(name)+r'\s*\(',blob);assert match,name
 start=match.start();a=blob.index('{',match.end());depth=1;i=a+1
 while depth:
  depth+=(blob[i]=='{')-(blob[i]=='}');i+=1
 return blob[start:i]
control=(r/'User/CONTROL/control.c').read_bytes().decode('utf-8',errors='replace')
pid=(r/'User/CONTROL/pid.c').read_bytes().decode('utf-8',errors='replace');a=pid.index('/* PI accumulators');b=pid.index('/**************************************************************************',a)
existing=Path('firmware_work/tests/duplex_control_vectors_host.c').read_text(encoding='utf-8');prefix=existing[:existing.index('float Velocity_KP=200,Velocity_KI=140;')+len('float Velocity_KP=200,Velocity_KI=140;')];tail=existing[existing.index('int main(void)'):]
out=prefix+'\n'+function(control,'target_limit_float')+'\n'+function(control,'target_limit_int')+'\n'+function(control,'Get_Target_Encoder')+'\n'+pid[a:b]+'\n'+tail
Path('firmware_work/tests/duplex_control_vectors_host.c').write_text(out,encoding='utf-8')
files={'command_watchdog.h':r/'User/CONTROL/command_watchdog.h','command_watchdog.inc':r/'User/CONTROL/command_watchdog.inc','command_watchdog_host.c':Path('firmware_work/tests/command_watchdog_host.c'),'duplex_control_vectors_host.c':Path('firmware_work/tests/duplex_control_vectors_host.c'),'duplex_control_isr_host.c':Path('firmware_work/tests/duplex_control_isr_host.c'),'duplex_telemetry_host.c':Path('firmware_work/tests/duplex_telemetry_host.c')}
buf=io.BytesIO()
with tarfile.open(fileobj=buf,mode='w') as archive:
 for name,p in files.items():archive.add(p,arcname=name)
remote="""import tempfile,tarfile,io,sys,subprocess,json
from pathlib import Path
with tempfile.TemporaryDirectory(prefix='duplex-mcu-host-') as temp:
 root=Path(temp)
 with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read()),mode='r:') as archive:
  for member in archive.getmembers():
   assert member.isfile() and '/' not in member.name and '..' not in member.name
   (root/member.name).write_bytes(archive.extractfile(member).read())
 results=[]
 for name in ['command_watchdog_host','duplex_control_vectors_host','duplex_control_isr_host','duplex_telemetry_host']:
  cmd=['gcc','-std=c99','-Wall','-Wextra','-Werror',name+'.c','-lm','-o',name]
  build=subprocess.run(cmd,cwd=root,capture_output=True,text=True)
  assert build.returncode==0,build.stderr
  result=subprocess.run([str(root/name)],cwd=root,capture_output=True,text=True)
  assert result.returncode==0,result.stderr
  results.append({'test':name,'exit_code':result.returncode,'output':result.stdout,'compiler_flags':cmd[1:5]})
 print(json.dumps({'pass':True,'real_hardware_opened':False,'results':results}))
"""
x=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -c '+shlex.quote(remote)],input=buf.getvalue(),capture_output=True,timeout=30)
if x.returncode:print(x.stderr.decode(errors='replace'));raise SystemExit(x.returncode)
d=json.loads(x.stdout);d['actual_watchdog_sha256']=hashlib.sha256(files['command_watchdog.inc'].read_bytes()).hexdigest();d['source_control_sha256']=hashlib.sha256((r/'User/CONTROL/control.c').read_bytes()).hexdigest();d['source_pid_sha256']=hashlib.sha256((r/'User/CONTROL/pid.c').read_bytes()).hexdigest()
Path('.connection/logs/2026-11-16-duplex-mcu-host.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps(d))
