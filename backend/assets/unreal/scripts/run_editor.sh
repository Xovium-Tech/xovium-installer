#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
usage() {
    cat <<'EOF'
Usage: ./run_editor.sh [--map /Game/Maps/MyMap] [--high-dpi] [-- UE_EDITOR_ARGUMENTS...]
Open PX4Unreal.uproject in the interactive Unreal Editor.

Opens the selected point cloud or the project's EditorStartupMap unless --map overrides it.
No PX4 process is needed to edit the project. Log: .runtime/editor.log.
The supplied runway and airplane spawn at runtime, so the default editor map
looks mostly empty. Save your own maps under the project's Content directory.
PX4 flight currently uses ./run_sim.sh; Play in Editor is disabled.
Plugin content is visible by default in the Content Browser.
Use --high-dpi to enable monitor DPI scaling; the default avoids oversized
Linux popup menus by keeping editor windows and menus at the same scale.
UE_ROOT and RUNTIME_DIR can be set in config/local.env or the environment.
EOF
}
map="${XOVIUM_UE_SURVEY:-}"
high_dpi=0
extra=()
while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --high-dpi) high_dpi=1; shift ;;
        --map)
            require_value "$@"
            case "$2" in
                /Game/*|/Engine/*) map=$2 ;;
                *) die 'Use an Unreal map asset path, e.g. /Game/Maps/MyMap.' ;;
            esac
            shift 2
            ;;
        --) shift; extra=("$@"); break ;;
        *) die "Unknown option: $1. Use --help." ;;
    esac
done
load_config
check_ue
[[ -f $UE_PROJECT ]] || die "Unreal project missing: $UE_PROJECT"
[[ -f $PROJECT_ROOT/Unreal/Binaries/Linux/libUnrealEditor-PX4Unreal.so ]] || die 'Build the project first: ./scripts/build_unreal.sh'
mkdir -p -- "$RUNTIME_DIR"
args=("$UE_PROJECT")
[[ -z $map ]] || args+=("$map")
if [[ -n ${XOVIUM_UE_SURVEY:-} ]]; then
    check_open_scene
    args+=(-EnablePlugins=LidarPointCloud)
fi
args+=(-vulkan -log "-abslog=$RUNTIME_DIR/editor.log")
(( high_dpi )) || args+=(-nohighdpi)
note "Opening Unreal Editor: $UE_PROJECT"
exec "$UE_ROOT/Engine/Binaries/Linux/UnrealEditor" "${args[@]}" "${extra[@]}"
