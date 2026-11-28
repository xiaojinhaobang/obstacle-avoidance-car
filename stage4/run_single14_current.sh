#!/usr/bin/env bash
# Single-goal runner validated on the current car and current RDK boot.
# --inspect never starts ROS or commands the chassis.
set -euo pipefail

runner=/home/sunrise/stage4-single14-lze81wm0
config=/home/sunrise/stage4-horizon14-bias-k6toj6mw/bridge_config.yaml
expected_boot=7ab19bd3-042e-4cec-a64e-282ee0f60b75

case "${1:-}" in
    --inspect) [ "$#" -eq 1 ] || exit 2 ;;
    --run) [ "$#" -eq 3 ] || { echo 'Usage: --run GOAL_X GOAL_Y' >&2; exit 2; } ;;
    *) echo 'Usage: --inspect | --run GOAL_X GOAL_Y' >&2; exit 2 ;;
esac

if [ "$(cat /proc/sys/kernel/random/boot_id)" != "$expected_boot" ]; then
    echo 'RDK rebooted: recheck IMU bias and prepare a new current-boot profile.' >&2
    exit 1
fi

sha256sum --check --status <<EOF
c5840477bab56ac84275a5ada69aa7732f0ff3e76e268d1edf4d4c54531cccfa  $runner/run_stage3_check.sh
eabce6e09b97e41dfe96ee6d496c4de500be6f0235e244d29c5405969be4c999  $runner/square_mapping.py
3bdc9f53c0620f7b240bfda3181dee42bb7649e46e3c3a5c8e2a9b6e44c5d0f1  $runner/follow_path.py
89f77a980cedf66a6fcfc6300b8fcbdf22198e9d3b86bd11e9317b61a171d5f8  $runner/duplex_base_bridge.py
b7436b58e0bc5ee172a4adb553d58ddb5e97df75f1fe70d9f1ab0569eae14d7e  $runner/pwm_capture.py
b108a53ba4e0c8170a53cfbc98b53ca4c3a3711b1985eea654be326e3391c652  $config
EOF

echo 'Current-car profile: zero-target PWM firmware; predictive stop 0.14 s'
echo 'Firmware identity is based on the recorded flash and has not been re-read by this script.'
echo "Runner: $runner"
echo "Bridge configuration: $config"
if [ "$1" = --inspect ]; then exit 0; fi

export STAGE3_FOLLOW_BRIDGE_CONFIG="$config"
cd -- "$runner"
exec bash ./run_stage3_check.sh follow-single "$2" "$3"
