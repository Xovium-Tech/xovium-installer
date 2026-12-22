#!/usr/bin/env bash
# Sourced only for Xovium Sim by the managed session launcher.
xovium_sim_session() {
    local mode='' arg choice list_models=$1 dry=$2 router=$3
    shift 3
    local core="$XOVIUM_PREFIX/simulation/xovium-sim/core"
    main=xovium-sim
    xovium_require "$main"
    if (( list_models )); then
        printf 'rc_cessna (cessna)  RC Cessna / PX4 SITL / Dynamic Terrain\n'
        exit 0
    fi
    case "$model" in ''|cessna|rc_cessna) model=rc_cessna ;; *) xovium_fail "Xovium Sim supports --model cessna." ;; esac
    [[ $router != 1 && $ros != 1 ]] || xovium_fail 'Xovium Sim uses direct PX4 telemetry. Use --qgc for local QGroundControl.'
    ros=0
    export PX4_MAVLINK_ROUTER=0
    [[ $qgc != auto ]] || qgc=no
    (( ! headless )) || mode=--headless
    local -a flight=()
    for arg in "$@"; do
        case "$arg" in
            --unreal|--headless|--offscreen|--nullrhi)
                [[ -z $mode || $mode == "$arg" ]] || xovium_fail 'Choose one Xovium Sim display mode.'
                mode=$arg ;;
            --takeoff|--terrain-offline|--seconds|--speed|--hz|--wind|--csv|--fps|--screenshot|--shot-at)
                flight+=("$arg") ;;
            --*) xovium_fail "Unsupported Xovium Sim option: $arg" ;;
            *) flight+=("$arg") ;;
        esac
    done
    if [[ -z $mode && -t 0 && $dry == 0 ]]; then
        read -r -p 'Xovium Sim display [1 headless / 2 Unreal Engine, default 1]: ' choice || exit 0
        case "$choice" in
            ''|1|headless) mode=--headless ;;
            2|unreal) mode=--unreal ;;
            *) xovium_fail 'Choose headless or Unreal Engine.' ;;
        esac
    fi
    [[ -n $mode ]] || mode=--headless
    if [[ $mode == --headless ]]; then
        headless=1
    elif [[ ! -x "$XOVIUM_PREFIX/simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor" ||
            ! -s "$core/viewer/Binaries/Linux/libUnrealEditor-XoviumView.so" ||
            ! -s "$core/viewer/Content/Cessna.json" ]]; then
        xovium_fail 'Install the viewer first with ./install.sh --xovium-sim-unreal [UE_ZIP].'
    fi
    extra=("$mode" --instance "$PX4_INSTANCE" "${flight[@]}")
    if [[ $qgc == yes ]]; then extra+=(--qgc); fi
    printf 'Xovium Sim / PX4 SITL / Dynamic Terrain / %s\n' "${mode#--}"
}
