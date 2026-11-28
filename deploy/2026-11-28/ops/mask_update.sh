#!/usr/bin/env bash
echo '--- system autostart entries'
ls /etc/xdg/autostart/ 2>/dev/null | grep -i -E 'update|package|snap|unattended' || echo '(none matched)'
echo '--- user autostart'
ls -la "$HOME/.config/autostart/" 2>/dev/null || echo '(none)'
echo '--- masking'
mkdir -p "$HOME/.config/autostart"
for f in update-manager update-notifier package-update-indicator; do
  if [ -f "/etc/xdg/autostart/$f.desktop" ]; then
    printf '[Desktop Entry]\nType=Application\nName=%s\nHidden=true\n' "$f" \
      > "$HOME/.config/autostart/$f.desktop"
    echo "masked $f"
  fi
done
echo '--- done'
ls -1 "$HOME/.config/autostart/" 2>/dev/null
