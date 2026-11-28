import json,hashlib,subprocess
from pathlib import Path
import yaml
root=Path('/root/navigation_validation')
result={'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'uptime_s':float(Path('/proc/uptime').read_text().split()[0]),'files':{}}
for rel in ['config/robot_facts.yaml','stage0/timed_candidate_facts.yaml']:
 p=root/rel;blob=p.read_bytes();d=yaml.safe_load(blob)
 result['files'][rel]={'sha256':hashlib.sha256(blob).hexdigest(),'stage0_candidate':d['stage0_candidate']}
result['clock_status']=subprocess.run(['python3','/usr/local/lib/robot-clock/robot_clock.py','status'],capture_output=True,text=True).stdout
result['serial_owners']=subprocess.run(['fuser','/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'],capture_output=True,text=True).stdout
result['control_processes']=subprocess.run(['pgrep','-af','originbot|teleop|timed_yaw_observe|reader.py|encoder_turn_count|body_yaw.py'],capture_output=True,text=True).stdout
print(json.dumps(result))
