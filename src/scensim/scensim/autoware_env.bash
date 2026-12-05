#!/bin/bash
# The environment an autoware pilot runs in: what `just ego-av` builds, in the same order
# (roadmap 077, G1), then the pilot's own command.
#
#   autoware_env.bash <workspace> <autoware setup> <overlay dir|""> <overlay on: true|false>
#                     <cuda ndt dir|""> <tensorrt lib dir|""> [--overlay <setup.bash>]...
#                     [--dds NAME=VALUE]... -- <command> [args...]
#
# 1. Autoware (its setup.bash); 2. the Autoware overlay (roadmap 042: the blind_spot, NDT step
# and pose_instability fixes); 3. CUDA NDT, when built (its CUDA libraries first); 4. acb's and
# this workspace's installs; 5. the pilot's own workspaces (`overlays:`, G60), in order;
# 6. TensorRT 10.8.0 first on LD_LIBRARY_PATH, after every setup that rewrites it. A missing
# piece warns, as the developer recipes do, and the pilot starts, except the overlay: without it
# (or without its stamp) the pilot is refused unless <overlay on> is false (issue 235).
# no set -e: a setup script that returns non-zero must not stop the pilot
ws="$1" setup="$2" overlay="$3" overlay_on="$4" ndt="$5" trt="$6"
shift 6
# The pilot's middleware (roadmap 096 A): `--dds NAME=VALUE` for each of these, applied after
# every setup.bash, an empty VALUE unsetting it. Without them, the stack's DDS settings win.
dds_names=" RMW_IMPLEMENTATION ROS_DOMAIN_ID CYCLONEDDS_URI ZENOH_CONFIG_OVERRIDE ZENOH_RUNTIME "
dds=()
extra=()
while [ "$1" = "--overlay" ] || [ "$1" = "--dds" ]; do
    if [ "$1" = "--overlay" ]; then
        extra+=("$2")
        shift 2
    elif [ "$1" = "--dds" ]; then
        case "$dds_names" in
            *" ${2%%=*} "*) dds+=("$2") ;;
            *) echo "${0##*/}: --dds ${2%%=*}: not a middleware variable (one of$dds_names)" >&2
               exit 2 ;;
        esac
        shift 2
    fi
done
[ "$1" = "--" ] && shift

# The stack's DDS settings win: Autoware's setup.bash sets its own CYCLONEDDS_URI (and RMW),
# and a pilot on another profile than the stack's is never discovered (seen 2026-11-15: ego_ready
# found nothing on /api/operation_mode/state for 600 s).
keep_dds=()
for v in CYCLONEDDS_URI RMW_IMPLEMENTATION ROS_DOMAIN_ID; do
    [ -n "${!v+x}" ] && keep_dds+=("$v=${!v}")
done

# shellcheck disable=SC1090
source "$setup"
source "$ws/scripts/autoware_overlay.bash"
# a refused overlay (not built, no stamp) ends the pilot before Autoware starts (issue 235)
scensim_autoware_overlay_source "${overlay:-$ws/third_party/autoware_overlay}" "$overlay_on" \
    || exit 3
ndt="${ndt:-$ws/third_party/cuda_ndt_matcher}"
if [ -f "$ndt/install/setup.bash" ]; then
    source "$ndt/install/setup.bash"
    [ -s "$ndt/install/.scensim_cuda_path" ] && \
        export LD_LIBRARY_PATH="$(cat "$ndt/install/.scensim_cuda_path")/lib64:${LD_LIBRARY_PATH:-}"
    # roadmap 080: a build from before the rename has the stamp under the old name, not read
    [ ! -e "$ndt/install/.scensim_cuda_path" ] && [ -s "$ndt/install/.swb_cuda_path" ] && \
        echo "scensim: cuda_ndt_matcher's stamp has the old name and is not read;" \
             "move it: mv $ndt/install/.swb_cuda_path $ndt/install/.scensim_cuda_path" >&2
fi
[ -f "$ws/src/autoware_carla_bridge/install/setup.bash" ] && \
    source "$ws/src/autoware_carla_bridge/install/setup.bash"
source "$ws/install/setup.bash"
for f in "${extra[@]}"; do
    # shellcheck disable=SC1090
    source "$f"
done
source "$ws/scripts/autoware_tensorrt.bash"
# #114: refused, naming why, on an engine the loaded TensorRT cannot read, under the data_path
# the pilot's command hands Autoware (else ~/autoware_data)
scensim_tensorrt_source "${trt:-$ws/third_party/tensorrt/lib}" \
    "$(scensim_tensorrt_data_path "$@")" || exit 1
if [ ${#dds[@]} -gt 0 ]; then
    for kv in "${dds[@]}"; do
        if [ -n "${kv#*=}" ]; then export "$kv"; else unset "${kv%%=*}"; fi
    done
else
    for kv in "${keep_dds[@]}"; do export "$kv"; done
fi
exec "$@"
