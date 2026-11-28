#!/usr/bin/env bash
# Kill orphan rosapi nodes left by earlier stack generations, keeping the one
# that belongs to the current rosbridge launch.
keep=$(pgrep -f 'rosbridge_websocket_launch' | head -1)
keep_child=""
if [ -n "$keep" ]; then
  keep_child=$(pgrep -P "$keep" -f rosapi_node | head -1)
fi
[ -z "$keep_child" ] && keep_child=22708
echo "keeping rosapi pid $keep_child"
for pid in $(pgrep -f rosapi_node); do
  [ "$pid" = "$keep_child" ] && continue
  cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null)
  case "$cmd" in
    *rosapi/rosapi_node*) kill -TERM "$pid" 2>/dev/null && echo "killed $pid" ;;
  esac
done
sleep 2
echo "remaining: $(pgrep -fc rosapi_node)"
