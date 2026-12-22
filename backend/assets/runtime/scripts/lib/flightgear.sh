#!/usr/bin/env bash
set -euo pipefail

if (( $# < 2 )); then
    printf 'Usage: flightgear.sh AIRCRAFT_PX4_LAUNCHER PX4_SOURCE [PX4_ARGUMENTS...]\n' >&2
    exit 2
fi
aircraft_px4=$1
px4_source=$2
shift 2

# Camera selection belongs to FlightGear's view manager, not PX4's launcher.
# The shared model descriptor resolves this stable name after initialization.
streams=1
px4_arguments=()
while (( $# )); do
    case "$1" in
        --no-camera-streams) streams=0; shift ;;
        --camera)
            (( $# >= 2 )) || { printf 'Missing value for --camera (chase, front, bottom).\n' >&2; exit 2; }
            case "$2" in
                chase|front|bottom|onboard) ;;
                *) printf 'Unknown FlightGear camera: %s (choose chase, front, bottom).\n' "$2" >&2; exit 2 ;;
            esac
            export FG_ARGS_ADD="${FG_ARGS_ADD:-} --prop:/sim/xovium/camera=$2"
            shift 2
            ;;
        *) px4_arguments+=("$1"); shift ;;
    esac
done
set -- "${px4_arguments[@]}"

prefix=${XOVIUM_BUILD_ROOT:-$(dirname -- "$(dirname -- "$px4_source")")}
fg_local="$prefix/tools/flightgear/usr"
native="$prefix/simulation/flightgear/cameras"
# The optional cloud adapter can preselect the packaged executable. Its
# weather arguments also apply to the camera build. Respect custom binaries.
if [[ -n ${FG_BINARY:-} && ( ${XOVIUM_CLOUDS:-0} != 1 || $FG_BINARY != "$fg_local/games/fgfs" ) ]]; then
    streams=0
fi
if [[ ${XOVIUM_VEHICLE:-rc_cessna} == rc_cessna && $streams == 1 && -d $native ]]; then
    [[ -x $native/bin/fgfs && -r $native/cameras.xml ]] || {
        echo 'Incomplete FlightGear camera installation. Run install.sh --refresh-flightgear-cameras.' >&2
        exit 1
    }
    export FG_BINARY="$native/bin/fgfs"
    if [[ -z ${FG_ROOT:-} && -r "$fg_local/share/games/flightgear/defaults.xml" ]]; then
        export FG_ROOT="$fg_local/share/games/flightgear"
    fi
    export FG_ROOT="${FG_ROOT:-/usr/share/games/flightgear}"
    # FG_run.py splits this string with shlex. Keep paths with spaces intact.
    printf -v config '%q' "--config=$native/cameras.xml"
    export FG_ARGS_ADD="${FG_ARGS_ADD:-} $config"
    if [[ -v FG_ARGS_EX && $FG_ARGS_EX != *--disable-rembrandt* ]]; then
        FG_ARGS_ADD+=" --disable-rembrandt"
    fi
    echo 'FlightGear cameras: front UDP 5606, bottom UDP 5604 (localhost RTP/H.264).'
elif [[ -z ${FG_BINARY:-} && -x "$fg_local/games/fgfs" && -r "$fg_local/share/games/flightgear/defaults.xml" ]] &&
     ! command -v fgfs >/dev/null; then
    export FG_BINARY="$fg_local/games/fgfs"
    export FG_ROOT="${FG_ROOT:-$fg_local/share/games/flightgear}"
    export LD_LIBRARY_PATH="$fg_local/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [[ ${FG_ROOT:-} == "$fg_local/share/games/flightgear" && -n ${FG_SCENERY:-} ]]; then
    export FG_SCENERY="${FG_SCENERY//\/usr\/share\/games\/flightgear\/Scenery/$FG_ROOT/Scenery}"
fi

# The session-model launcher has already applied the chosen model's settings.
# A saved installation may use either family, so its build cannot be reused
# blindly when the next session chooses the other family.
export XOVIUM_VEHICLE=${XOVIUM_VEHICLE:-rc_cessna}
case "$XOVIUM_VEHICLE" in
    r1_rover)
        export PX4_BUILD="$px4_source/build/px4_sitl_default"
        : "${XOVIUM_ROVER_BRIDGE:?Missing native rover bridge path}"
        exec python3 "$XOVIUM_ROVER_BRIDGE/run_rover.py" --flightgear -- "$@"
        ;;
    rc_cessna)
        export PX4_BUILD="$px4_source/build/px4_sitl_nolockstep"
        : "${XOVIUM_FG_BRIDGE:?Missing FlightGear bridge path}"
        exec bash "$XOVIUM_FG_BRIDGE/sitl_run.sh" "$aircraft_px4" "${XOVIUM_FG_MODEL:-rascal-electric}" \
            "$px4_source" "$PX4_BUILD" "$@"
        ;;
    *)
        printf 'Unsupported FlightGear vehicle adapter: %s\n' "$XOVIUM_VEHICLE" >&2
        exit 2
        ;;
esac
