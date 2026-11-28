#!/usr/bin/env bash
# Re-apply the priority policy so nodes started later (Nav2 after freeze) are
# covered too. Single instance; exits quietly when another watcher holds it.
exec 9>/tmp/console_prio.lock
flock -n 9 || exit 0
while true; do
  bash /home/sunrise/console_stack/apply_priorities.sh
  sleep 5
done
