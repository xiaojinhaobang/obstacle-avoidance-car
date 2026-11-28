#!/usr/bin/env bash
echo '--- usb device'
lsusb | grep -i -E '1a86|ch34|serial'
echo '--- by-id'
ls -l /dev/serial/by-id/ 2>/dev/null
echo '--- usbcore autosuspend'
cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null
echo '--- power/control per usb device'
for d in /sys/bus/usb/devices/*/power/control; do
  printf '%s = ' "$d"
  cat "$d"
done
echo '--- ttyUSB0 power'
cat /sys/bus/usb-serial/devices/ttyUSB0/power/control 2>/dev/null
cat /sys/bus/usb-serial/devices/ttyUSB0/power/autosuspend_delay_ms 2>/dev/null
echo '--- bridge alive'
pgrep -af run_bridge | grep -v pgrep || echo gone
echo '--- dmesg usb/reset last 10'
dmesg 2>/dev/null | grep -i -E 'usb|tty|ch34' | tail -10 || echo '(none readable)'
