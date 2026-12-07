# Source through a pilot's overlays list after its Autoware environment is loaded.
# Autoware 1.5.0's manual lane-change handler can unload DefaultPlanner while the
# node's CallbackGroup still holds resources whose destructors live in that plugin.
# Preloading the plugin keeps its code mapped until the process exits.
source "$(dirname "${BASH_SOURCE[0]}")/autoware_overlay.bash"

scensim_autoware_keep_planner_plugin() {
    local release prefix plugin="" entry
    local -a prefixes
    release=$(scensim_sourced_autoware_release)
    if [ "$release" != "1.5.0" ]; then
        echo "scensim: planner shutdown workaround requires Autoware 1.5.0 (loaded: ${release:-unknown})" >&2
        return 1
    fi
    IFS=: read -r -a prefixes <<< "${AMENT_PREFIX_PATH:-}"
    for prefix in "${prefixes[@]}"; do
        entry="$prefix/lib/libautoware_mission_planner_universe_lanelet2_plugins.so"
        if [ -r "$entry" ]; then
            plugin="$entry"
            break
        fi
    done
    if [ -z "$plugin" ]; then
        echo "scensim: planner shutdown workaround cannot find the Lanelet2 planner plugin in AMENT_PREFIX_PATH" >&2
        return 1
    fi
    case ":${LD_PRELOAD// /:}:" in
        *":$plugin:"*) ;;
        *) export LD_PRELOAD="$plugin${LD_PRELOAD:+:$LD_PRELOAD}" ;;
    esac
    echo "scensim: planner shutdown workaround: keeping $plugin loaded until process exit" >&2
}

scensim_autoware_keep_planner_plugin
