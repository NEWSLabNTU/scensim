#!/bin/bash
# The tests that need CUDA (issue 269), on one named GPU. A gate runs on the CPU, where these
# skip; they run here, in GPU queue order, never inside a gate:
#
#     just gpu-test <gpu>        # scripts/gpu_test.sh <ordinal>
#
# The GPU rule: a GPU that holds another user's process (owner from ps) is refused, exit 3.
# A GPU that is not named, or not on this host, is refused, exit 2. The suites:
#   isaac     scensim_batch's test_device.py (DeviceResident, NoHostSync), in Isaac's Python
#   follower  src/scensim/test/test_follower.py::test_torch_on_a_gpu_agrees_with_numpy
# Each must run, not skip: a skip on the GPU fails this. GPU_TEST_SMI and GPU_TEST_RUN are
# for its own tests (scripts/test_gpu_test.py): a stub nvidia-smi, a stub suite runner.
set -euo pipefail
gpu=${1:-}
SMI=${GPU_TEST_SMI:-nvidia-smi}
[[ "$gpu" =~ ^[0-9]+$ ]] || { echo "gpu-test: name one GPU by its ordinal (got '$gpu')" >&2; exit 2; }
uuid=$("$SMI" --query-gpu=index,uuid --format=csv,noheader | awk -F', *' -v g="$gpu" '$1==g {print $2}')
[ -n "$uuid" ] || { echo "gpu-test: no GPU $gpu on $(hostname)" >&2; exit 2; }
me=${USER:-$(id -un)}
while IFS=, read -r pid on; do
    pid=${pid// /}; on=${on// /}
    [ -n "$pid" ] && [ "$on" = "$uuid" ] || continue
    owner=$(ps -o user= -p "$pid" 2>/dev/null | tr -d ' ' || true)
    if [ -n "$owner" ] && [ "$owner" != "$me" ]; then
        echo "gpu-test: GPU $gpu holds pid $pid of $owner: wait for a free GPU (the GPU rule)" >&2
        exit 3
    fi
done < <("$SMI" --query-compute-apps=pid,gpu_uuid --format=csv,noheader)

export CUDA_VISIBLE_DEVICES=$gpu
suite() {
    if [ -n "${GPU_TEST_RUN:-}" ]; then
        "$GPU_TEST_RUN" "$1"
        return
    fi
    local out
    out=$(mktemp)
    case $1 in
        isaac)
            : "${ISAAC_ROOT:?gpu-test: ISAAC_ROOT unset (the isaac suite runs in the Isaac Python)}"
            env -i HOME="$HOME" USER="$me" PATH=/usr/bin:/bin ISAAC_ROOT="$ISAAC_ROOT" \
                CUDA_VISIBLE_DEVICES="$gpu" bash -c '
                set -e
                source src/scensim_isaac_world/scripts/isaac_env.sh
                # the packages of this repository first, as scripts/isaac_lane.sh does (issue 295)
                export PYTHONPATH="$PWD/src/scensim:$PWD/src/scensim_sampler${PYTHONPATH:+:$PYTHONPATH}"
                PYTHONNOUSERSITE=1 python3 -m unittest -v discover -s src/scensim_batch/test \
                    -p test_device.py' 2>&1 | tee "$out" ;;
        follower)
            bash -c 'set +u; source install/setup.bash; set -u
                python3 -m pytest -rs -q \
                    src/scensim/test/test_follower.py::test_torch_on_a_gpu_agrees_with_numpy' \
                2>&1 | tee "$out" ;;
    esac
    if grep -qiE 'skipped' "$out"; then
        echo "gpu-test: the $1 suite skipped on GPU $gpu: it has to run here" >&2
        rm -f "$out"
        return 1
    fi
    rm -f "$out"
}
suite isaac
suite follower
echo "gpu-test: ok on GPU $gpu ($(hostname), $(date -Is))"
