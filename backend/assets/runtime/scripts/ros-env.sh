#!/usr/bin/env bash
# Source in a Bash terminal to use the same Jazzy tree as the session.
_xovium_ros_env() {
    # ROS setup hooks read optional variables. Restore the caller's shell
    # options on return, including when a setup hook fails.
    local -
    set +u
    local prefix sysroot root=/opt/ros/jazzy status=0
    prefix=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P) || return 1
    sysroot=$prefix/tools/ros/sysroot
    if [[ -d "$sysroot/opt/ros/jazzy" ]]; then
        root=$sysroot/opt/ros/jazzy
    fi
    if [[ ! -r "$root/setup.bash" || ! -x "$root/lib/mavros/mavros_node" ]]; then
        printf 'Install ROS 2 Jazzy with MAVROS in the Xovium installer first.\n' >&2
        return 1
    fi
    if [[ $root != /opt/ros/jazzy ]]; then
        export LD_LIBRARY_PATH="$sysroot/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        export PYTHONPATH="$sysroot/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
        # Jazzy's completion hooks must use the helper matching the staged
        # Python package. Avoid leaving unrelated sysroot tools on PATH.
        export PATH="$sysroot/usr/bin:$PATH"
    fi
    export GEOGRAPHICLIB_GEOID_PATH="$prefix/tools/ros/geoids"
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
    source "$root/setup.bash" || status=$?
    if [[ $root != /opt/ros/jazzy ]]; then
        export PATH="${PATH/"$sysroot/usr/bin:"/}"
    fi
    return "$status"
}
_xovium_ros_env
