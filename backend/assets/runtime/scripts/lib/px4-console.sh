#!/usr/bin/env bash
set -euo pipefail
if [[ -n ${XOVIUM_PX4_LOG:-} ]]; then
    exec >>"$XOVIUM_PX4_LOG" 2>&1
fi
binary=$1
shift
args=()
[[ -t 0 && -t 1 ]] || args+=(-d)
if [[ ${PX4_MAVLINK_ROUTER:-0} == 1 || ${XOVIUM_GAZEBO_CATAPULT:-0} == 1 || ${XOVIUM_GAZEBO_BATTERY:-0} == 1 ]]; then
    build=$(dirname -- "$(dirname -- "$binary")")
    startup="$build/etc/init.d-posix"
    runtime="$build/rootfs/xovium-router"
    mkdir -p -- "$runtime"
    export XOVIUM_MAVLINK_STARTUP="$runtime/px4-rc.mavlink"
    python3 - "$startup" "$runtime" <<'PY'
from pathlib import Path
import os
import re
import sys
source, target = map(Path, sys.argv[1:])
rcs = (source / 'rcS').read_text()
mavlink = (source / 'px4-rc.mavlink').read_text()
source_line = '. px4-rc.mavlink'
offboard = 'mavlink start -x -u $udp_offboard_port_local -r 4000000 -f -m onboard -o $udp_offboard_port_remote'
if rcs.splitlines().count(source_line) != 1:
    sys.exit('Unsupported PX4 MAVLink startup layout.')
if os.environ.get('PX4_MAVLINK_ROUTER') == '1':
    gcs = 'mavlink start -x -u $udp_gcs_port_local -r 4000000 -f'
    if mavlink.splitlines().count(gcs) != 1 or mavlink.splitlines().count(offboard) != 1:
        sys.exit('Unsupported PX4 startup layout for router mode.')
    mavlink = mavlink.replace(gcs, gcs + ' -o ${XOVIUM_ROUTER_PX4_PORT:-14550}')
    mavlink = mavlink.replace(offboard, '# Offboard commands use the existing MAVLink router.')
if os.environ.get('XOVIUM_GAZEBO_CATAPULT') == '1':
    ports = [os.environ.get(key, '') for key in ('XOVIUM_CATAPULT_SOURCE_PORT', 'XOVIUM_CATAPULT_PORT')]
    if any(not port.isdecimal() or not 1024 <= int(port) <= 65535 for port in ports) or ports[0] == ports[1]:
        sys.exit('Invalid Gazebo catapult heartbeat ports.')
    local, remote = map(int, ports)
    mavlink += (f'\n# Gazebo catapult: receive actual PX4 arming state, including zero-throttle launches.\n'
                f'mavlink start -u {local} -o {remote} -t 127.0.0.1 -r 4000 -m custom\n'
                f'mavlink stream -u {local} -s HEARTBEAT -r 10\n')
if os.environ.get('XOVIUM_GAZEBO_BATTERY') == '1':
    ports = [os.environ.get(key, '') for key in ('XOVIUM_BATTERY_PORT', 'XOVIUM_BATTERY_REMOTE_PORT')]
    if any(not p.isdecimal() or not 1024 <= int(p) <= 65535 for p in ports) or len(set(ports)) != 2:
        sys.exit('Invalid Gazebo battery MAVLink ports.')
    local, remote = map(int, ports)
    # Skip only this launch's simulator. Setting SIM_BAT_ENABLE in the
    # parameter store would also change later rover and non-Gazebo sessions.
    rcs, count = re.subn(r'(?m)^([ \t]*)battery_simulator start[ \t]*$',
                         r'\1: # Battery supplied by Gazebo', rcs)
    if count != 1:
        sys.exit('Unsupported PX4 battery startup layout. Cannot safely replace the simulated pack.')
    mavlink += (f'\n# Gazebo pack telemetry on a dedicated local link.\n'
                f'mavlink start -u {local} -o {remote} -t 127.0.0.1 -r 50000 -m custom || exit 1\n')
(target / 'rcS').write_text(rcs.replace(source_line, '. "$XOVIUM_MAVLINK_STARTUP"'))
(target / 'px4-rc.mavlink').write_text(mavlink)
PY
    args+=(-s "$runtime/rcS")
fi
if [[ ${XOVIUM_GAZEBO_BATTERY:-0} == 1 ]]; then
    exec "$PX4_VENV/bin/python" -sB "$(dirname -- "$0")/battery-session.py" "$binary" "${args[@]}" "$@"
fi
exec "$binary" "${args[@]}" "$@"
