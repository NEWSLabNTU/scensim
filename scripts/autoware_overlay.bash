# Autoware packages carried with fixes Autoware 1.5.0 does not have yet (roadmap 042).
#
# Sourced by the justfile, never run. Each source is one pinned commit of a NEWSLabNTU fork
# (autoware_universe, autoware_core), fetched sparse (only its package directories below) into
# third_party/autoware_overlay/src/<name> and built there against Autoware 1.5.0 alone. The
# ego stack sources the result right after Autoware, so these packages shadow Autoware's own
# and nothing else changes.
#
# To carry another fix: commit it on a csb/* branch of the fork based on the release's tag,
# push, set that source's pin to the commit and add the package directory (a new fork: a new
# source), `just build-autoware-overlay`. To retire one: drop its directory (or its source)
# when an Autoware release ships the fix.

# Each source: <name> <fork> <commit> <package dir>...
SCENSIM_AUTOWARE_OVERLAY_SOURCES=(
    # Branch csb/intersection-path-bound-0.48.0: tag 0.48.0 (Autoware 1.5.0's package
    # versions) plus the blind_spot right-turn fix (autoware_universe#13509, branch
    # csb/blind-spot-right-turn-0.48.0), pose_instability_detector's empty twist range, read
    # when a twist is stamped exactly at the previous odometry's time, as a simulator's clock
    # makes them; it once died with a negative rclcpp::Time (docs/issues/027, branch
    # csb/pose-instability-empty-clip-0.48.0), and the intersection module's attention paths
    # bounded: it enumerated every simple path through its attention lanelets and ran out of
    # memory on a densely connected map (issue 23); past 10,000 paths it now takes one shortest
    # route per lanelet.
    "autoware_universe https://github.com/NEWSLabNTU/autoware_universe.git
        88f3131763bd58b969a71df840371e1f58d70727
        planning/behavior_velocity_planner/autoware_behavior_velocity_blind_spot_module
        planning/behavior_velocity_planner/autoware_behavior_velocity_intersection_module
        localization/autoware_pose_instability_detector"
    # Branch csb/ndt-step-reversal-1.5.0: tag 1.5.0 plus NDT's step bound halved when the step
    # reverses, so a two-point cycle no longer runs to max_iterations and its WARN (an emergency
    # stop in Autoware 1.5's graph, docs/issues/002), and the align's yaw drawn around a guess
    # whose yaw variance is below initial_pose_estimation.yaw_prior_variance_threshold instead
    # of over the circle (docs/issues/195, the start yaw); the threshold defaults to 0.0 (the
    # prior off), so autoware_launch's stock param file, which lacks it, still starts
    # (docs/issues/202).
    "autoware_core https://github.com/NEWSLabNTU/autoware_core.git
        d722f24cd0180f3756ba968d5fd98851771a03f0
        localization/autoware_ndt_scan_matcher
        localization/autoware_localization_util"
)

# The Autoware release the sources above are built against and fix; the overlay is never sourced
# over another (its packages would shadow that release's own).
SCENSIM_AUTOWARE_OVERLAY_RELEASE=1.5.0
# The release of the Autoware sourced now: the version-named directory of the first
# AMENT_PREFIX_PATH entry under .../autoware/<X.Y.Z> (/opt/autoware/2.1.0 -> 2.1.0); empty when
# none is (an Autoware installed into the ROS prefix).
scensim_sourced_autoware_release() {
    local p IFS=:
    for p in ${AMENT_PREFIX_PATH:-}; do
        if [[ "$p" =~ /autoware/([0-9]+\.[0-9]+\.[0-9]+)(/|$) ]]; then
            echo "${BASH_REMATCH[1]}"
            return 0
        fi
    done
}
# The pins, one line: what install/.scensim_overlay_rev records
scensim_autoware_overlay_revs() {
    local src
    for src in "${SCENSIM_AUTOWARE_OVERLAY_SOURCES[@]}"; do
        read -r -a f <<< "$(echo $src)"
        printf '%s@%s ' "${f[0]}" "${f[2]}"
    done
}

# Fetch the pinned commits and build the packages. $1: overlay dir, $2: Autoware setup.bash
scensim_autoware_overlay_build() {
    local dir="$1" autoware_setup="$2"
    local spec f name repo rev src
    mkdir -p "$dir/src"
    for spec in "${SCENSIM_AUTOWARE_OVERLAY_SOURCES[@]}"; do
        read -r -a f <<< "$(echo $spec)"
        name=${f[0]} repo=${f[1]} rev=${f[2]}
        src="$dir/src/$name"
        if [ ! -d "$src/.git" ]; then
            git clone --filter=blob:none --sparse --no-checkout "$repo" "$src"
        fi
        git -C "$src" sparse-checkout set "${f[@]:3}"
        if ! git -C "$src" cat-file -e "$rev^{commit}" 2>/dev/null; then
            git -C "$src" fetch --filter=blob:none origin "$rev"
        fi
        git -C "$src" -c advice.detachedHead=false checkout --detach "$rev"
    done
    (
        set -e
        cd "$dir"
        source /opt/ros/humble/setup.bash
        source "$autoware_setup"
        # A fresh build each time: a stale package left over from an earlier package list
        # would keep shadowing Autoware's.
        rm -rf build install log
        colcon build --base-paths src --allow-overriding $(colcon list --base-paths src -n) \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    )
    scensim_autoware_overlay_revs > "$dir/install/.scensim_overlay_rev"
    echo "[autoware-overlay] built:"
    for spec in "${SCENSIM_AUTOWARE_OVERLAY_SOURCES[@]}"; do
        read -r -a f <<< "$(echo $spec)"
        printf '    %s %s: %s\n' "${f[0]}" "${f[2]:0:7}" "${f[*]:3}"
    done
}

# Source the overlay into the calling shell, after Autoware's setup. On by default when
# built. $1: overlay dir; $2: true (default) or false, a recipe's autoware_overlay:= argument
# (false runs the stock packages).
# The one line that records which Autoware a pilot runs (issue 236): scensim reads the last one
# in the pilot's console into the run's provenance (scensim.autoware.overlay_state).
scensim_autoware_overlay_say() {
    echo "scensim: autoware overlay: $*" >&2
}
# Source the Autoware overlay for an autoware ego or pilot. $1: overlay dir; $2: true (default)
# or false, a recipe's autoware_overlay:= argument; $3: "warn" only for a caller that needs the
# overlay's environment but starts no Autoware (the scenario precheck). Issue 235: an overlay
# that is not built, or has no stamp, is refused (return 1) unless autoware_overlay:=false asks
# for stock Autoware; stock Autoware's pose_instability_detector crashed 4 runs (issue 027).
scensim_autoware_overlay_refuse() {
    local dir="$1" why="$2"
    echo "[ERROR] scensim: the Autoware overlay in $dir $why; refusing to start Autoware" \
         "without its fixes (blind_spot, NDT's step reversal, pose_instability_detector," \
         "the intersection module's path bound: docs/issues/002, 027, 235, issue 23)." >&2
    echo "[ERROR]   Build it: just build-autoware-overlay (or ros2 run scensim autoware" \
         "overlay). To run stock Autoware on purpose: autoware_overlay:=false." >&2
}
scensim_autoware_overlay_source() {
    local dir="$1" mode="${3:-}"
    case "$mode" in
        ""|warn) ;;
        *) echo "[just] scensim_autoware_overlay_source: mode $mode is not warn" >&2; exit 2 ;;
    esac
    case "${2:-true}" in
        0|false|off)
            echo "[just] autoware_overlay:=false: stock Autoware packages, no overlay" >&2
            scensim_autoware_overlay_say "stock (autoware_overlay:=false)"
            return 0 ;;
        1|true|on) ;;
        *) echo "[just] autoware_overlay:=$2 is not true or false" >&2; exit 2 ;;
    esac
    local running
    running=$(scensim_sourced_autoware_release)
    if [ -n "$running" ] && [ "$running" != "$SCENSIM_AUTOWARE_OVERLAY_RELEASE" ]; then
        echo "[just] Autoware $running: the overlay carries fixes for Autoware" \
             "$SCENSIM_AUTOWARE_OVERLAY_RELEASE and is not sourced (stock $running packages)" >&2
        scensim_autoware_overlay_say "stock (Autoware $running; the overlay fixes" \
            "$SCENSIM_AUTOWARE_OVERLAY_RELEASE)"
        return 0
    fi
    if [ ! -f "$dir/install/local_setup.bash" ]; then
        if [ "$mode" != warn ]; then
            scensim_autoware_overlay_refuse "$dir" "is not built"
            return 1
        fi
        echo "[just] WARNING: Autoware overlay not built; running stock Autoware, which has" >&2
        echo "[just]   the blind_spot right-turn bug (autoware_universe#13509) and NDT's" >&2
        echo "[just]   two-point cycle (an emergency stop now and then, docs/issues/002)," >&2
        echo "[just]   and whose pose_instability_detector can die on a second localization" >&2
        echo "[just]   initialize, which an agent's reset makes when it retries (docs/issues/027)," >&2
        echo "[just]   and whose intersection module can run out of memory on a densely" >&2
        echo "[just]   connected map (issue 23)." >&2
        echo "[just]   Build it: ros2 run scensim autoware overlay (or just build-autoware-overlay)" >&2
        scensim_autoware_overlay_say "stock (not built)"
        return 0
    fi
    local built pinned
    built=$(cat "$dir/install/.scensim_overlay_rev" 2>/dev/null || true)
    pinned=$(scensim_autoware_overlay_revs)
    if [ -z "$built" ] && [ -f "$dir/install/.swb_overlay_rev" ]; then
        # roadmap 080: an overlay built before the rename has the stamp under the old name,
        # which is not read; moving it is enough (the overlay itself is the same)
        echo "[just] WARNING: the Autoware overlay's stamp has the old name and is not read;" \
             "move it: mv $dir/install/.swb_overlay_rev" \
             "$dir/install/.scensim_overlay_rev" >&2
        if [ "$mode" != warn ]; then
            scensim_autoware_overlay_refuse "$dir" "has no stamp (.scensim_overlay_rev)"
            return 1
        fi
    elif [ -z "$built" ] && [ "$mode" != warn ]; then
        # built, but not by build-autoware-overlay, or interrupted: its commits are unknown
        scensim_autoware_overlay_refuse "$dir" "has no stamp (.scensim_overlay_rev), so its" \
            "commits are unknown"
        return 1
    elif [ "$built" != "$pinned" ]; then
        echo "[just] WARNING: Autoware overlay built from ${built:-unknown commits}," >&2
        echo "[just]   pinned $pinned: ros2 run scensim autoware overlay (or just build-autoware-overlay)" >&2
    fi
    # local_setup: the overlay alone, on top of the Autoware already sourced
    source "$dir/install/local_setup.bash"
    built="${built%"${built##*[![:space:]]}"}"
    scensim_autoware_overlay_say "overlay ${built:-unstamped}"
}
