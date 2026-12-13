#!/bin/bash
# The landing gate (issue 191): one commit, built and tested in a fresh worktree from a clean
# environment, the same for every peer. `just gate` runs it from a checkout:
#
#     scripts/gate.sh <commit> [<dir>]
#
# Steps: first the BLAS check (#88: scripts/blas_check.py, GATE_BLAS for the gate's own tests;
# a host whose BLAS multiplies wrong fails "at blas"), then `just lint` (CI's checks lint,
# #144), `just build`, `just test`, `just check`, each under `env -i` (HOME, USER, TERM, a
# fixed PATH) plus the host's settings: the calling checkout's `.env` copied into the worktree
# (just's dotenv-load reads it; #289: a calling worktree without one, such as a fresh driver
# worktree, carries its primary checkout's, and the line names it as `.env(primary checkout)`,
# no host path: the line goes into public PR bodies), and
# those of ISAAC_ROOT, SCENSIM_BUILD_JOBS, MAKEFLAGS,
# CARGO_BUILD_JOBS, COLCON_DEFAULTS_FILE, OPENBLAS_CORETYPE and SCENSIM_TEST_PYDEPS the caller
# sets; the line names what it carried. SCENSIM_TEST_PYDEPS (#154) is required: a directory
# holding pyzmq for the live own-world tests, which every step runs with
# SCENSIM_TEST_REQUIRE_LIVE=1, so they fail where they cannot run, never skip.
# A gate runs on the CPU (issue 269): every step gets CUDA_VISIBLE_DEVICES=-1, whatever the
# caller's, and the line says "cpu-only". GATE_GPU=<ordinal>[,<ordinal>...] is the only way
# to a GPU (the line then says "GPU <n>"); one that names no GPU is refused.
# GATE_WRAP=<command> runs every step under that command (a memory guard, say). After each, `git status --porcelain
# --untracked-files=no` (no --ignore-submodules) must be empty. With ISAAC_ROOT set, in the
# caller's environment or in the carried .env (#289), `just test` must end saying the
# Isaac-Python lane ran (issue 186); a lane that ran is reported as run either way. The worktree is
# `$SCENSIM_GATE_ROOT/gate-<sha8>` unless <dir> names one; an existing path is refused. The
# output goes to <dir>/gate.log (#205: gate.txt's second line is the tree's size, `size <GB> GB`,
# and a preflight refuses a disk without room before anything is made, GATE_MIN_FREE_GB and
# GATE_MIN_TMP_GB), and the summary line to stdout and <dir>/gate.txt:
#
#     gate ok <sha> tree <tree8> on <host> <time>: lint build test check clean; blas ok (<core>);
#         <Isaac lane>; cpu-only|GPU <n>; driver <sha8>[+edited]; colcon-cargo-ros2 <v>;
#         rustfmt <v>; carried <.env and keys>[; under <GATE_WRAP>]
#     gate FAILED <sha> at <step>: <reason>
#
# The driver (issue #109) is the commit of the checkout whose gate.sh ran, which `just gate`
# takes from the calling checkout, not from the gated commit: "+edited" when this script
# differs from that commit's copy, "driver none" outside git. Drive a gate from a fresh
# worktree at the gated commit, and the driver is the gated sha.
#
# A failed step's reason quotes its last line and, when there is one, its first rustfmt `Diff
# in` or compiler `error` line, which names the file.
#
# GATE_JUST (default `just`) and GATE_STEPS (default "lint build test check") are for the gate's
# own tests (scripts/test_gate.py), which run it against a stub.
set -euo pipefail
commit=${1:?usage: scripts/gate.sh <commit> [<dir>]}
JUST=${GATE_JUST:-just}
STEPS=${GATE_STEPS:-lint build test check}
CARRY="ISAAC_ROOT SCENSIM_BUILD_JOBS MAKEFLAGS CARGO_BUILD_JOBS COLCON_DEFAULTS_FILE OPENBLAS_CORETYPE SCENSIM_TEST_PYDEPS"
# #88: the host's BLAS must multiply right before anything is built or judged on it
BLAS=${GATE_BLAS:-python3 -I scripts/blas_check.py}
# issue 269: no GPU unless GATE_GPU names one. -1 is no device; an empty value is not carried
# through env -i's door below (139), so the gate sets -1 itself.
if [ -n "${GATE_GPU+set}" ]; then
    [[ "$GATE_GPU" =~ ^[0-9]+(,[0-9]+)*$ ]] || {
        echo "gate FAILED $commit at gpu: GATE_GPU='$GATE_GPU' names no GPU" \
             "(an ordinal, or unset for the CPU)" >&2
        exit 2
    }
    gpu=$GATE_GPU
    device="GPU $GATE_GPU"
else
    gpu=-1
    device=cpu-only
fi
# issue #154: the live own-world tests need pyzmq, which the host's Python may lack, and a gate
# never skips them (SCENSIM_TEST_REQUIRE_LIVE below): SCENSIM_TEST_PYDEPS, a host setting, names
# a directory holding it, and a gate without one is refused before it starts
pydeps_fix="set SCENSIM_TEST_PYDEPS=<dir> in .env (a host setting), then run just setup-test-deps"
if [ -z "${SCENSIM_TEST_PYDEPS:-}" ]; then
    echo "gate FAILED $commit at pydeps: SCENSIM_TEST_PYDEPS is unset: the gate's live" \
         "own-world tests need pyzmq (#154); $pydeps_fix" >&2
    exit 2
fi
if [ ! -f "$SCENSIM_TEST_PYDEPS/zmq/__init__.py" ]; then
    echo "gate FAILED $commit at pydeps: SCENSIM_TEST_PYDEPS=$SCENSIM_TEST_PYDEPS holds no" \
         "pyzmq (no zmq package there); $pydeps_fix" >&2
    exit 2
fi
# issue #109: which gate.sh this is, before anything changes directory
self=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)/$(basename "${BASH_SOURCE[0]}")
driver=none
if dtop=$(git -C "$(dirname "$self")" rev-parse --show-toplevel 2>/dev/null); then
    driver=$(git -C "$dtop" rev-parse HEAD); driver=${driver:0:8}
    [ "$(git -C "$dtop" rev-parse --quiet --verify "HEAD:${self#"$dtop"/}" 2>/dev/null)" \
        = "$(git hash-object "$self")" ] || driver="$driver+edited"
fi
top=$(git rev-parse --show-toplevel)
sha=$(git -C "$top" rev-parse --verify --quiet "$commit^{commit}") \
    || { echo "gate FAILED $commit at commit: not a commit here" >&2; exit 2; }
tree=$(git -C "$top" rev-parse "$sha^{tree}")
[ ${#sha} -eq 40 ] || { echo "gate FAILED $commit at commit: no 40-character sha" >&2; exit 2; }
root=${SCENSIM_GATE_ROOT:-/var/tmp/${USER:-$(id -un)}}
dir=${2:-$root/gate-${sha:0:8}}
if [ -e "$dir" ]; then
    echo "gate FAILED $sha at worktree: $dir exists (a gate never reuses a tree)" >&2
    exit 2
fi
# One gate at a time per host (#138): parallel gates interfere (the zenoh lane's fixed ROS
# domain) and run the disk out. A flock on GATE_LOCK (default /tmp/scensim-locks/gate.lock, one
# for every user here), held on descriptor 9 until this script ends, however it ends (the
# kernel releases it); no step inherits it (9<&- below). A second gate is refused at once,
# naming the first.
lock=${GATE_LOCK:-/tmp/scensim-locks/gate.lock}
if [ ! -d "$(dirname "$lock")" ]; then
    mkdir -p "$(dirname "$lock")" && chmod 1777 "$(dirname "$lock")" 2>/dev/null || true
fi
if [ ! -e "$lock" ]; then
    (umask 0; : >> "$lock") 2>/dev/null || true
fi
# (the braces keep the 2>/dev/null to the open: on exec itself it would be this shell's for good)
{ exec 9<> "$lock"; } 2>/dev/null || { exec 9< "$lock"; } 2>/dev/null \
    || { echo "gate FAILED $sha at lock: cannot open $lock" >&2; exit 2; }
if ! flock -n 9; then
    echo "gate FAILED $sha at lock: another gate runs on this host: $(head -1 "$lock" 2>/dev/null)" \
         "(one gate at a time per host, #138; $lock)" >&2
    exit 2
fi
printf '%s by %s pid %s in %s since %s\n' "$sha" "${USER:-$(id -un)}" "$$" "$dir" "$(date -Is)" \
    > "$lock" 2>/dev/null || true
# #205: room before anything is made. A gate's tree takes ~22 GB and its tests write to $TMPDIR
# (the asset tests want 10.7 GB free there); two gates died on full disks on 2026-12-07 after
# half an hour. GATE_MIN_FREE_GB (default 60) on the tree's disk, GATE_MIN_TMP_GB (default 15)
# on $TMPDIR's, both host settings; GATE_DF (default `df -Pk`) is for the gate's own tests.
free_gb() {   # free GB on the disk holding $1, or its nearest existing parent
    local p=$1
    while [ ! -e "$p" ] && [ "$p" != / ]; do p=$(dirname "$p"); done
    ${GATE_DF:-df -Pk} "$p" | awk 'NR == 2 {print int($4 / 1048576)}'
}
need_root=${GATE_MIN_FREE_GB:-60}
need_tmp=${GATE_MIN_TMP_GB:-15}
tmpdir=${TMPDIR:-/tmp}
have_root=$(free_gb "$dir")
have_tmp=$(free_gb "$tmpdir")
for chk in "$(dirname "$dir") $have_root $need_root GATE_MIN_FREE_GB" \
           "$tmpdir $have_tmp $need_tmp GATE_MIN_TMP_GB"; do
    read -r where have need knob <<< "$chk"
    if [ -z "$have" ] || [ "$have" -lt "$need" ]; then
        echo "gate FAILED $sha at preflight: $where's disk has ${have:-?} GB free, a gate needs" \
             "$need ($knob); \`just gate-clean list\` lists this host's gate trees" >&2
        exit 2
    fi
done
mkdir -p "$(dirname "$dir")"
git -C "$top" worktree add -q --detach "$dir" "$sha"
cd "$dir" || exit 2
log="$dir/gate.log"
summary="$dir/gate.txt"
echo "preflight: $(dirname "$dir") $have_root GB free (needs $need_root), $tmpdir $have_tmp GB free (needs $need_tmp)" >> "$log"
size_line() {   # #205: what keeping this tree costs, as gate.txt's second line
    echo "size $(du -sk "$dir" 2>/dev/null | awk '{printf "%.1f", $1 / 1048576}') GB"
}
fail() {
    local line="gate FAILED $sha at $1: $2"
    echo "$line" | tee "$summary" >&2
    size_line | tee -a "$summary" >> "$log"
    exit 1
}
[ "$(git rev-parse --show-toplevel)" = "$(cd "$dir" && pwd -P)" ] || fail worktree "not its own toplevel"
git submodule update -q --init --recursive >> "$log" 2>&1 || fail worktree "submodule update failed"
[ "$(git rev-parse HEAD)" = "$sha" ] || fail worktree "HEAD is not $sha"
[ "$(git rev-parse 'HEAD^{tree}')" = "$tree" ] || fail worktree "tree is not $tree"

clean=(env -i "HOME=$HOME" "USER=${USER:-$(id -un)}" TERM=dumb
       "PATH=$HOME/.cargo/bin:$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin")
# the host's settings (CLAUDE.md: host settings are environment): the calling checkout's .env,
# which just's dotenv-load reads in the worktree, and an allow-list from the caller's own
carried=()
# #289: a worktree (a fresh driver at the gated commit) has no .env of its own: its primary
# checkout's is the host's, and the line says which one came
envfile=
if [ -f "$top/.env" ]; then
    envfile=$top/.env
    carried+=(.env)
else
    common=$(git -C "$top" rev-parse --path-format=absolute --git-common-dir)
    primary=$(dirname "$common")
    if [ "$(basename "$common")" = .git ] && [ "$primary" != "$top" ] && [ -f "$primary/.env" ]
    then
        envfile=$primary/.env
        carried+=(".env(primary checkout)")
    fi
fi
[ -z "$envfile" ] || cp "$envfile" "$dir/.env"
# ISAAC_ROOT as the steps see it: the caller's, else the carried .env's (just's dotenv-load)
isaac=${ISAAC_ROOT:-}
isaac_from=
if [ -z "$isaac" ] && [ -n "$envfile" ]; then
    isaac=$(sed -nE "s/^[[:space:]]*(export[[:space:]]+)?ISAAC_ROOT[[:space:]]*=[[:space:]]*//p" \
                "$envfile" | tail -1 | sed -E "s/^['\"]//; s/['\"][[:space:]]*$//")
    [ -z "$isaac" ] || isaac_from=" (in .env)"
fi
for k in $CARRY; do
    if [ -n "${!k:-}" ]; then
        clean+=("$k=${!k}")
        carried+=("$k")
    fi
done
clean+=("CUDA_VISIBLE_DEVICES=$gpu")
clean+=(SCENSIM_TEST_REQUIRE_LIVE=1)   # #154: a live test that cannot run fails the gate
# GATE_WRAP: a command every step runs under (a memory guard, say), word-split
read -r -a wrap <<< "${GATE_WRAP:-}"
echo "gate: $device; carried ${carried[*]:-nothing}${wrap[*]:+; each step under: ${wrap[*]}}" | tee -a "$log"

status_clean() {
    local s
    s=$(git status --porcelain --untracked-files=no)
    echo "status after $1: [$s]" >> "$log"
    [ -z "$s" ] || fail "$1" "tracked changes after the step: $(echo "$s" | tr '\n' ';')"
}

echo "gate $sha tree $tree in $dir, $(date -Is)" >> "$log"
echo "== blas $(date -Is)" >> "$log"
read -r -a blascmd <<< "$BLAS"
bout="$dir/gate-blas.out"
if ! "${clean[@]}" "${blascmd[@]}" > "$bout" 2>&1 9<&-; then
    cat "$bout" >> "$log"
    core=$(grep -m1 '^OpenBLAS core: ' "$bout" || true)
    res=$(grep -m1 '^result: ' "$bout" || tail -1 "$bout")
    fail blas "the host's BLAS gives wrong products (#88): ${core:-no core line}; ${res:-no output}"
fi
cat "$bout" >> "$log"
core=$(grep -m1 '^OpenBLAS core: ' "$bout" | awk '{print $3}' || true)
blas="blas ok (${core:-not OpenBLAS})"
rm -f "$bout"
lane="Isaac lane: not on this host (ISAAC_ROOT unset)"
for step in $STEPS; do
    echo "== $step $(date -Is)" >> "$log"
    out="$dir/gate-$step.out"
    # streamed into gate.log as it runs, so a long build can be watched (tail -f)
    if ! "${wrap[@]}" "${clean[@]}" "$JUST" "$step" 2>&1 9<&- | tee -a "$log" > "$out"; then
        # the first rustfmt `Diff in` or compiler `error` line names the file, the last
        # line is usually just's own `error: Recipe ... failed` (issue 191's follow-up)
        last=$(tail -1 "$out")
        first=$(grep -m1 -E '^(Diff in |error(\[E[0-9]+\])?: )' "$out" | sed "s|$dir/||g" || true)
        why="last line: $last"
        [ -n "$first" ] && [ "$first" != "$last" ] && why="$why; first: $first"
        fail "$step" "\`just $step\` exited non-zero ($why)"
    fi
    status_clean "$step"
    if [ "$step" = test ]; then
        last=$(grep -E '^just test: done;' "$out" | tail -1 || true)
        ran=$(echo "$last" | grep -oE 'Isaac-Python lane: ran \([0-9]+ tests' || true)
        if [ -n "$ran" ]; then
            lane="Isaac lane ran (${ran##*(})"
        elif [ -n "$isaac" ]; then
            fail test "ISAAC_ROOT is set$isaac_from but the Isaac-Python lane did not run (${last:-no summary line})"
        fi
    fi
    rm -f "$out"
done

ccr=$("${clean[@]}" python3 -c 'from importlib.metadata import version; print(version("colcon-cargo-ros2"))' 2>/dev/null || echo "?")
fmt=$("${clean[@]}" rustfmt +nightly --version 2>/dev/null | sed 's/^rustfmt //' || echo "?")
line="gate ok $sha tree ${tree:0:8} on $(hostname) $(date -Is): $STEPS clean; $blas; $lane; $device; driver $driver; colcon-cargo-ros2 ${ccr:-?}; rustfmt ${fmt:-?}; carried ${carried[*]:-nothing}${wrap[*]:+; under ${wrap[*]}}"
echo "$line" | tee "$summary"
echo "$line" >> "$log"
size_line | tee -a "$summary" >> "$log"   # stdout's last line stays the gate line
