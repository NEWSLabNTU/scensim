#!/usr/bin/env bash
# 094 P2's runs, ours: the MuSHR drift task on K2's environment through WheeledLab's own
# train_rl.py under 241's harness (wheeledlab_bench at the fork's pin), as stock's run_p1.sh runs
# stock's: the same stages, sizes, iterations, timers and warm-up.
#
#   run_p2.sh <stage: smoke|seeds|seed|sweep> <out dir> [row: b|a] [starts: stock|uniform]
#   (seed: the one seed SEED names, into the seeds stage's directory)
#
# Host settings (environment): FORK, the WheeledLab checkout at the harness pin (isaaclab-3.0
# b491b13 or later: --task-package, --max-load, --clean-rows); CLEAN_ROWS, MAX_ROWS (the
# continuous gate, run_p1.sh's); OV, the Isaac Lab
# python; MUSHR_DRIFT, the MuSHR drift project's directory (#131); GPU (default 0); SHARED=1
# runs on a shared GPU (--allow-shared: its wall-clock is marked
# contended and stays out of the comparison; samples-to-pass does not depend on load).
set -euo pipefail
stage=${1:?stage: smoke|seeds|sweep}; out=${2:?out dir}; row=${3:-b}; starts=${4:-stock}
FORK=${FORK:?FORK: the WheeledLab checkout}; OV=${OV:?OV: the Isaac Lab overlay python}
# the MuSHR drift project (#131: NEWSLabNTU/2026-scensim-offroad's scenarios/projects/mushr_drift)
MUSHR_DRIFT=${MUSHR_DRIFT:?MUSHR_DRIFT: the MuSHR drift project\'s directory}
GPU=${GPU:-0}
here=$(cd "$(dirname "$0")" && pwd)          # scensim_batch/scripts
repo=$(cd "$here/../../.." && pwd)
out=$(realpath -m "$out")
vesc=""
case $row in b) comp=() ;; a) comp=(env.drift_component=roboracer_vesc.component:RoboRacerVesc)
    # row (a)'s VESC is the user's component, not scensim's (#132): ROBORACER_VESC, a host
    # setting, is its directory (NEWSLabNTU/2026-roboracer-twin's
    # scenarios/projects/roboracer/component/roboracer_vesc)
    vesc=${ROBORACER_VESC:?ROBORACER_VESC: the roboracer_vesc component\'s directory, for row a} ;;
    *) echo "row: a|b" >&2; exit 2 ;; esac
export OMNI_KIT_ACCEPT_EULA=YES PYTHONNOUSERSITE=1 CUDA_VISIBLE_DEVICES=$GPU WHEELEDLAB_ENABLE_CAMERAS=0
export VK_ICD_FILENAMES=${VK_ICD_FILENAMES:-/usr/share/vulkan/icd.d/nvidia_icd.json}
export SCENSIM_ASSET_ROOT=$FORK/source
export PYTHONPATH=$FORK/source/wheeledlab:$FORK/source/wheeledlab_tasks:$FORK/source/wheeledlab_rl:$FORK/source/wheeledlab_assets:$FORK/bench:$repo/src/autoware_isaac_bridge/src/aib:$repo/src/sim_vehicle_ecu:$repo/src/sim_vehicle_spec:$repo/src/scensim_sampler:$repo/src/scensim_batch${vesc:+:$vesc}
# an idle GPU and an idle host, as run_p1.sh (WheeledLab 788e8a7): the 1-minute load at most
# MAX_LOAD x the cores, waited for up to WAIT_IDLE s (wheeledlab_bench refuses with exit 6 after)
gate=(--require-idle --max-load "${MAX_LOAD:-0.5}" --wait-idle "${WAIT_IDLE:-1800}")
[ "${SHARED:-0}" = 1 ] && gate=(--allow-shared)
# CLEAN_ROWS=N: the continuous gate (WheeledLab b491b13, run_p1.sh's lines). A point measures until
# it has N rows with the CPU outside its own process tree within MAX_LOAD x cores, at most
# MAX_ROWS (default 4 N) measured rows (exit 7 then); training runs for enough iterations and the
# harness ends it
if [ -n "${CLEAN_ROWS:-}" ] && [ "${SHARED:-0}" != 1 ]; then
    gate+=(--clean-rows "$CLEAN_ROWS" --max-rows "${MAX_ROWS:-$((4 * CLEAN_ROWS))}")
fi
# Kit's renderer on the run's GPU: CUDA_VISIBLE_DEVICES pins CUDA (the run's cuda:0 is GPU),
# but Kit enumerates GPUs itself. Its renderer is selected by CUDA index, as Isaac Lab 3.0's
# kit_launcher does for a single-GPU run (activeCudaGpus, the trailing comma keeps it a string):
# index 0 under the mask, which is GPU (241; 118's GPU1, 133)
kit=("--kit_args=--/renderer/multiGpu/activeCudaGpus=0,")
# CPU threads per process (THREADS): the seed stages share a host, so their default is 4 (OMP,
# MKL, OpenBLAS, USD, torch, and Kit's task threads), recorded in meta.json with the arguments;
# smoke and sweep keep the default (none) unless THREADS says, so a throughput point is uncapped
case $stage in seed|seeds) THREADS=${THREADS:-4} ;; esac
thr=()
if [ -n "${THREADS:-}" ]; then
    thr=("--threads=$THREADS")
    kit=("--kit_args=--/renderer/multiGpu/activeCudaGpus=0, --/plugins/carb.tasking.plugin/threadCount=$THREADS")
fi
hooks=(--sample-hook scensim_batch.start_pool:StartPool.refill --sample-hook scensim_batch.start_pool:StartPool.take)
# the harness records its commit and the task package's (wheeledlab_bench >= 5de128c), and
# refuses either dirty unless --allow-dirty (ALLOW_DIRTY=1, recorded)
prov=(--task-package scensim_batch); [ "${ALLOW_DIRTY:-0}" = 1 ] && prov+=(--allow-dirty)
mkdir -p "$out/$stage" "$out/seeds"
cd "$FORK"

# <name> <timers> <seed> <n_envs> <iters> <warmup>
run() {
    local name=$1 timers=$2 seed=$3 n=$4 iters=$5 warmup=$6
    [ -n "${CLEAN_ROWS:-}" ] && [ "${SHARED:-0}" != 1 ] && \
        iters=$((warmup + ${MAX_ROWS:-$((4 * CLEAN_ROWS))} + 1))
    local d="$out/${out_stage:-$stage}/$name"
    if [ -f "$d/summary.json" ] && grep -q '"closed": true' "$d/summary.json"; then
        echo "$name: done already"; return 0
    fi
    echo "$name: row=$row starts=$starts timers=$timers seed=$seed envs=$n iterations=$iters ($(date -Is))"
    env -u DISPLAY "$OV" -m wheeledlab_bench.launch --out "$d" --form "scensim-$row-$starts" \
        --timers "$timers" --warmup "$warmup" --seed "$seed" --gpu "$GPU" "${gate[@]}" "${hooks[@]}" "${prov[@]}" \
        -- "$here/train_drift.py" "${thr[@]}" source/wheeledlab_rl/scripts/train_rl.py "${kit[@]}" -r SCENSIM_DRIFT_CONFIG \
        train.log.no_wandb=True train.log.video=False agent.seed="$seed" \
        train.num_iterations="$iters" env_setup.num_envs="$n" env.starts="$starts" \
        env.starts_log="$d.starts.jsonl" env.project_dir="$MUSHR_DRIFT" "${comp[@]}" \
        train.log.run_name="p2-$row-$starts-${out_stage:-$stage}-$name" > "$d.log" 2>&1
}

case $stage in
smoke) run smoke sync 1 64 3 1 ;;
seeds) for s in 1 2 3 4 5; do run "seed$s" sync "$s" 1024 5000 20; done ;;
# one seed, so several run side by side (samples-to-pass does not depend on load): seed <n>
seed) s=${SEED:?SEED: the seed}; out_stage=seeds; run "seed$s" sync "$s" 1024 5000 20 ;;
sweep)
    for n in 256 1024 4096; do run "n$n" sync 1 "$n" 60 20; done
    run n1024-timers-off off 1 1024 60 20
    ;;
*) echo "unknown stage $stage" >&2; exit 2 ;;
esac
