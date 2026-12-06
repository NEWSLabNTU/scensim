#!/bin/bash
# Stop a launch and everything it started (issue #180):
#
#   scripts/stop_launch.sh <pid> [grace_s]
#
# <pid> is the launch's own process and the leader of its process group: start it with
# `setsid cmd > log 2>&1 &` and keep $!. A wrapper in front of the launch must `exec` it.
#
# First the launch alone: SIGINT, or SIGTERM when its /proc SigIgn shows SIGINT ignored (a
# launch started as a script's background job inherits that, and `ros2 launch` then ignores a
# SIGINT while its nodes die on it and are respawned). The launch stops its own children; it
# gets grace_s (default 15) for that. Whatever is left of its group then gets SIGTERM (10 s),
# then SIGKILL (5 s). Exits 0 when the group is gone, 1 when something is still left.
# By hand, without this script: kill -TERM -<pgid>. Never a group SIGINT.
# scensim.launcher.stop is the same in Python; keep the two alike.
set -u
pid=${1:?usage: stop_launch.sh <pid> [grace_s]}
grace=${2:-15}
pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
[ -n "$pgid" ] || pgid=$pid
# anything left in the group, zombies excluded (scensim.groups.group_alive's rule, issue 153):
# /proc/<pid>/stat after the command's ") " is state, ppid, pgrp, ... Read through cat: a
# process that exits between the glob and the read is a missing file, which cat skips and
# awk would abort on. Fail safe: only awk's own "none found" (1) is gone; a found one (0) or
# any error is alive, so a scan that cannot read /proc escalates to SIGTERM and SIGKILL
# instead of exiting 0 with nothing signalled. awk's status is taken from PIPESTATUS, so
# cat's exit 1 (some file gone) never counts, with or without pipefail.
alive() {
    cat /proc/[0-9]*/stat 2>/dev/null | awk -v g="$pgid" '{ sub(/.*\) /, ""); split($0, f, " ") }
        f[1] != "Z" && f[3] == g { found = 1 } END { exit !found }'
    [ "${PIPESTATUS[1]}" -ne 1 ]
}
wait_gone() {
    local end=$(( $(date +%s) + $1 ))
    while alive && [ "$(date +%s)" -lt "$end" ]; do sleep 0.1; done
    ! alive
}
alive || exit 0
state=$(awk '{ sub(/.*\) /, ""); print $1 }' "/proc/$pid/stat" 2>/dev/null)
if [ -n "$state" ] && [ "$state" != Z ]; then   # the launch is there: it goes first
    sig=INT
    ign=$(awk '/^SigIgn:/ {print $2}' "/proc/$pid/status" 2>/dev/null)
    [ -n "$ign" ] && [ $(( 0x$ign & 2 )) -ne 0 ] && sig=TERM
    kill -"$sig" "$pid" 2>/dev/null
    wait_gone "$grace" && exit 0
fi
kill -TERM -- -"$pgid" 2>/dev/null
wait_gone 10 && exit 0
kill -KILL -- -"$pgid" 2>/dev/null
wait_gone 5
