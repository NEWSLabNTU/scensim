#!/bin/bash
# Stop a launch and everything it started (issue #180):
#
#   scripts/stop_launch.sh <pid> [grace_s]
#
# <pid> is the launch's own process, the leader of its process group (`setsid cmd &`; $!).
set -u
pid=${1:?usage: stop_launch.sh <pid> [grace_s]}
grace=${2:-15}
pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
[ -n "$pgid" ] || pgid=$pid
alive() { [ -n "$(ps -o pid= -g "$pgid" 2>/dev/null)" ]; }
wait_gone() { local end=$(( $(date +%s) + $1 )); while alive && [ "$(date +%s)" -lt "$end" ]; do sleep 0.1; done; ! alive; }
kill -INT -- -"$pgid" 2>/dev/null; wait_gone "$grace" && exit 0
kill -TERM -- -"$pgid" 2>/dev/null; wait_gone 10 && exit 0
kill -KILL -- -"$pgid" 2>/dev/null; wait_gone 5
