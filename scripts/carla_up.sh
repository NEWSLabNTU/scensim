#!/usr/bin/env bash
# Bring up what a scenario on CARLA needs, reusing whatever already runs (roadmaps 046, 073
# S9): CARLA itself (`just carla-start`, a systemd unit), then the stack (`just run
# sim:=carla`, web SCENSIM_WEB_PORT+4: the CARLA world server, the bridge, the agent relay and
# the ego -- Autoware and its vehicle agent, nested, respawned -- in one launch), each waited
# for. Run by `just scenario-direct|acceptance|e2e-direct ... sim:=carla` (the default). Each simulator's
# bring-up is scripts/<sim>_up.sh with this contract; isaac_up.sh is Isaac's; both share
# scripts/stack_up.bash.
#
#   scripts/carla_up.sh <map dir> [<worlds>]
#
# <worlds> is accepted for the contract's sake and unused: CARLA loads a scenario's town when
# the scenario asks. A stack on +4 that is not `just run sim:=carla` (an Isaac one, or the
# old carla_simulation.launch.xml) is refused, not replaced. Stacks started here stay up for
# the next run; their pids are appended to $SIM_UP_STARTED when that is set, so a caller can
# take them down (`just e2e-direct`).
#
# The ego is the stack's (ego_launch, the default); with SIM_UP_EGO=0 (`_scenario-has-ego`) a
# stack started here has none (ego_launch:=none). A separate ego stack already up on +2
# (`just ego-av`, as two-av-direct and demo-tour-direct start one) is used instead, and the
# stack is started without its own. The stack's ego ends with its episode (a world load, a restarted CARLA:
# acb_bridge exits) and the stack starts it again. A stack found on another map than the
# scenario's, or without an ego the scenario needs, is replaced.
#
# Environment, host settings all (from the justfile): CARLA_PORT, WORLD_PORT, SSV2_PORT,
# AGENT_PORT, SCENSIM_WEB_PORT, SCENSIM_LOG_ROOT, and the waits CARLA_READY_TIMEOUT (s, default 300:
# a first start on a host serves RPC in 50-180 s) and EGO_READY_TIMEOUT (s, default 1200).
set -euo pipefail
map_dir="$1"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$here"
carla_port="${CARLA_PORT:-2000}"
say() { echo "[carla-up] $*" >&2; }
source "$here/scripts/stack_up.bash"
health="$here/src/autoware_carla_bridge/scripts/carla_health.py"
carla_line=""
# The check runs with the server's own Python client (issue 253), as the stack's pilots do
# (simulator.python_client): SCENSIM_CARLA_PYTHON when given, else the wheel of the CARLA at
# CARLA_DIR unpacked by scensim; nothing when this python3's client is that release.
client="${SCENSIM_CARLA_PYTHON:-}"
if [ -z "$client" ]; then
    carla_dir="${CARLA_DIR:-$HOME/Downloads/CARLA_0.9.16}"
    client=$(python3 -m scensim.simulator client --root "$carla_dir" 2>/dev/null) || client=""
fi
# The check's verdict, its own last line kept in carla_line (issue 253: it once went to
# /dev/null, and a missing carla module read as "CARLA down"): 0 healthy; 1 no answer, CARLA
# is not up; 2 anything else, which starting CARLA cannot fix.
carla_check() {
    local out rc=0
    local path="$client${client:+${PYTHONPATH:+:}}${PYTHONPATH:-}"
    out=$(PYTHONPATH="$path" "$health" --port "$carla_port" 2>&1) || rc=$?
    carla_line=${out##*$'\n'}
    [ "$rc" = 0 ] && return 0
    [[ "$carla_line" == *"no answer from"* ]] && return 1
    return 2
}
no_client() { [[ "$carla_line" == *"cannot import the carla module"* ]]; }
refuse() {
    say "CARLA's check on $carla_port: $carla_line"
    if no_client; then
        say "the check needs CARLA's Python client: install the server's wheel (pip install --user \
<CARLA_DIR>/PythonAPI/carla/dist/carla-<version>-cp<python>-*.whl) or set SCENSIM_CARLA_PYTHON \
to an unpacked one; nothing was started"
    else
        say "a CARLA answers on $carla_port but is not fit to run against: restart it (stop it by \
pid, then just carla-start); a second one on a held port crashes, so none was started"
    fi
    exit 1
}

# 1. CARLA: ready when it serves RPC with a map loaded. Only "no answer" starts it.
rc=0; carla_check || rc=$?
if [ "$rc" = 0 ]; then
    say "CARLA on $carla_port is up"
elif [ "$rc" = 2 ]; then
    refuse
else
    if systemctl --user is-active --quiet "carla-run-$carla_port" 2>/dev/null; then
        say "CARLA's unit on $carla_port is starting: waiting"
    else
        say "starting CARLA on $carla_port: just carla-start"
        just carla-start > "$logs/carla.console" 2>&1
    fi
    deadline=$((SECONDS + ${CARLA_READY_TIMEOUT:-300}))
    until carla_check; do
        no_client && refuse
        [ $SECONDS -gt $deadline ] && {
            say "CARLA did not serve RPC within ${CARLA_READY_TIMEOUT:-300} s: $carla_line \
(just carla-logs)"; exit 1; }
        sleep 5
    done
    say "CARLA on $carla_port is up ($SECONDS s)"
fi

# 2. The stack on CARLA, with or without its ego, then each part waited for.
stack_up carla "$map_dir"
say "ready: CARLA, the stack (CARLA world server, bridge, relay$([ "$want_ego" = 1 ] && echo ", ego and its agent"))"
