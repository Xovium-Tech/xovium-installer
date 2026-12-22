#!/usr/bin/env bash
# Keep the ROS environment private to the bridge process.
set -eo pipefail
root=$1
prefix=$2
export PATH="/usr/bin:/bin:$PATH" PYTHONNOUSERSITE=1
if [[ $root == "$prefix/tools/ros/sysroot/opt/ros/jazzy" ]]; then
    export PATH="$prefix/tools/ros/sysroot/usr/bin:$PATH"
    export PYTHONPATH="$prefix/tools/ros/sysroot/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
    export LD_LIBRARY_PATH="$prefix/tools/ros/sysroot/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
# ROS setup hooks read optional, unset variables.
source "$root/setup.bash"
set -u
export GEOGRAPHICLIB_GEOID_PATH="$prefix/tools/ros/geoids"
export ROS_HOME="$prefix/runtime/ros"
export ROS_LOG_DIR="$XOVIUM_SESSION_LOG_DIR/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
source_args=()
case "$XOVIUM_SESSION_SIMULATOR" in
    ardupilot*)
        profile=apm
        target=${XOVIUM_AP_SYSID:-1}
        # ArduPilot only accepts RC overrides from SYSID_MYGCS. MAVROS
        # otherwise uses the vehicle's own ID as its sender system ID.
        gcs=${XOVIUM_AP_GCS_SYSID:-255}
        [[ $gcs =~ ^[1-9][0-9]{0,2}$ ]] && (( gcs <= 255 )) || {
            printf 'MAVROS ground station system must be 1..255.\n' >&2
            exit 1
        }
        source_args=(-p "system_id:=$gcs")
        ;;
    *) profile=px4; target=$((PX4_INSTANCE + 1)) ;;
esac
[[ $target =~ ^[1-9][0-9]{0,2}$ ]] && (( target <= 255 )) || {
    printf 'MAVROS target system must be 1..255.\n' >&2
    exit 1
}
config="$root/share/mavros/launch"
printf 'ROS 2 Jazzy / MAVROS %s, target %s, local UDP %s\n' "$profile" "$target" "$XOVIUM_ROS_PORT"
# Match the upstream launch files while supervising the node itself. An empty
# remote address lets libmavconn learn the router's return port on first contact.
exec "$root/lib/mavros/mavros_node" --ros-args \
    -p "fcu_url:=udp://127.0.0.1:$XOVIUM_ROS_PORT@" -p "tgt_system:=$target" -p tgt_component:=1 \
    "${source_args[@]}" --params-file "$config/${profile}_pluginlists.yaml" --params-file "$config/${profile}_config.yaml"
