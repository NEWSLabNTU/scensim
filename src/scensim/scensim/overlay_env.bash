#!/bin/bash
# The environment a launch pilot with `overlays:` runs in (roadmap 077, G60): the stack's,
# then each of the pilot's workspaces sourced in order, then the pilot's own command.
#
#   overlay_env.bash [--overlay <setup.bash>]... [--dds NAME=VALUE]... -- <command> [args...]
#
# no set -e: a setup script that returns non-zero must not stop the pilot

# The stack's DDS settings win over what a workspace's setup.bash sets (as autoware_env.bash).
keep_dds=()
for v in CYCLONEDDS_URI RMW_IMPLEMENTATION ROS_DOMAIN_ID; do
    [ -n "${!v+x}" ] && keep_dds+=("$v=${!v}")
done
# The pilot's middleware (roadmap 096 A): `--dds NAME=VALUE` for each of these, applied after
# every setup.bash, an empty VALUE unsetting it. Without them, the stack's DDS settings win.
dds_names=" RMW_IMPLEMENTATION ROS_DOMAIN_ID CYCLONEDDS_URI ZENOH_CONFIG_OVERRIDE ZENOH_RUNTIME "
dds=()
while [ "$1" = "--overlay" ] || [ "$1" = "--dds" ]; do
    if [ "$1" = "--overlay" ]; then
        # shellcheck disable=SC1090
        source "$2"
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
if [ ${#dds[@]} -gt 0 ]; then
    for kv in "${dds[@]}"; do
        if [ -n "${kv#*=}" ]; then export "$kv"; else unset "${kv%%=*}"; fi
    done
else
    for kv in "${keep_dds[@]}"; do export "$kv"; done
fi
exec "$@"
