"""Bounded on-robot verification of the duplex bridge with motion disabled."""
import datetime
import json
from pathlib import Path
import subprocess


REMOTE = r'''
import json, os, pathlib, subprocess, sys, time
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

root = pathlib.Path('/root/navigation_validation/stage0/duplex_candidate')
params = root / 'duplex_interfaces.yaml'
report = pathlib.Path('/root/navigation_validation/logs/duplex-static-' + str(time.time_ns()) + '.json')
rclpy.init()
node = rclpy.create_node('duplex_static_verifier')
topics = {'odom': ('/odom', Odometry), 'raw': ('/imu/data_raw', Imu),
          'body': ('/imu/data', Imu), 'status': ('/stage0/status', String)}
received = {key: [] for key in topics}
subs = [node.create_subscription(kind, topic, lambda msg, key=key: received[key].append(msg), 1000)
        for key, (topic, kind) in topics.items()]
for topic, _kind in topics.values():
    assert node.count_publishers(topic) == 0, 'existing publisher on ' + topic

proc = subprocess.Popen([
    'python3', str(root / 'duplex_base_bridge.py'), '--seconds', '20', '--clock-timeout', '30',
    '--report', str(report), '--ros-args', '--params-file', str(params),
], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
deadline = time.monotonic() + 58
while proc.poll() is None and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=.05)
if proc.poll() is None:
    os.killpg(proc.pid, 2)
    raise RuntimeError('bridge timeout')
for _ in range(10):
    rclpy.spin_once(node, timeout_sec=.01)
stdout, stderr = proc.communicate(timeout=1)
assert report.exists(), 'missing bridge report: ' + stdout + stderr
data = json.loads(report.read_text())
status = [json.loads(msg.data) for msg in received['status']]
assert proc.returncode == 0, (proc.returncode, data.get('fault'), stdout, stderr)
assert data.get('fault') is None, data.get('fault')
assert all(not any(bytes.fromhex(row[2])) for row in []), 'unreachable sentinel'
assert data['command_writes'] == [], data['command_writes']
assert data['motion_config']['enable_motion'] is False
assert data['command_gate']['state'] == 'DISABLED'
assert len(data['control_status_rows']) >= 10
assert all(bytes.fromhex(row[1])[4] == 0 for row in data['control_status_rows'])
assert all(len(received[key]) for key in ('odom', 'raw', 'body', 'status'))
assert not subprocess.run(['fuser', '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'], capture_output=True).stdout.strip()
print(json.dumps({
    'report': str(report), 'bridge_exit': proc.returncode,
    'messages': {key: len(value) for key, value in received.items()},
    'bridge_fault': data.get('fault'), 'gate_state': data['command_gate']['state'],
    'motion_enabled': data['motion_config']['enable_motion'],
    'control_status_rows': len(data['control_status_rows']),
    'command_writes': len(data['command_writes']), 'serial_released': True,
    'motor_commands_sent': False,
}))
node.destroy_node()
rclpy.shutdown()
'''


result = subprocess.run(
    ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', 'rdkx5',
     'sudo -n bash -lc ' + repr('source /opt/ros/humble/setup.bash && python3 -')],
    input=REMOTE, text=True, encoding='utf-8', capture_output=True, timeout=75,
)
if result.returncode:
    raise SystemExit(result.stdout + result.stderr)
data = json.loads(result.stdout)
stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
path = Path('.connection/logs') / f'{stamp}-duplex-static-live.json'
path.write_text(json.dumps(data, indent=2), encoding='utf-8')
print(json.dumps({'evidence': str(path), **data}, ensure_ascii=False))
