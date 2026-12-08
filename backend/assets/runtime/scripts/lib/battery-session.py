"""Run one Gazebo battery subscription for the lifetime of the managed PX4 process."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading

from pymavlink import mavutil


def main():
    env = os.environ
    # The installer pins pymavlink in PX4's venv. Gazebo bindings come from apt.
    sys.path.append('/usr/lib/python3/dist-packages')
    bridge = Path(env['XOVIUM_BATTERY_BRIDGE'])
    sys.path.insert(0, str(bridge.parent))
    from px4_battery import send_status
    if env['GZ_DISTRO'] == 'harmonic':
        from gz.msgs10.battery_state_pb2 import BatteryState
        from gz.transport13 import Node
    else:
        from gz.msgs.battery_state_pb2 import BatteryState
        from gz.transport import Node

    library = Path(env['GZ_MSGS_INSTALL_PREFIX']) / 'libDroneBatterySystem.so'
    if not library.is_file():
        sys.exit(f'Missing battery plugin at {library}. Repair Gazebo battery simulation in the installer.')
    instance = int(env.get('PX4_INSTANCE', 0))
    model = env.get('PX4_GZ_MODEL_NAME') or f"{env['PX4_SIM_MODEL'].removeprefix('gz_')}_{instance}"
    topic = f'/model/{model}/battery/main/state'
    port = int(env['XOVIUM_BATTERY_PORT'])
    remote = int(env['XOVIUM_BATTERY_REMOTE_PORT'])
    link = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}', source_system=instance + 1,
                                      source_component=mavutil.mavlink.MAV_COMP_ID_BATTERY)
    try:
        # PX4 can continue startup even when its UDP bind fails. Check before
        # replacing the stock simulator and keep the peer on the assigned port.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('', port))
        link.port.bind(('127.0.0.1', remote))
    except OSError as exc:
        link.close()
        sys.exit(f'Gazebo battery needs free UDP ports {port} and {remote} ({exc})')
    stop = threading.Event()
    error = None
    last_reason = None

    def forward(state):
        nonlocal error, last_reason
        try:
            send_status(link.mav, state)
            reason = next(item.value[0] for item in state.header.data if item.key == 'cutoff')
            if reason != last_reason:
                print(f'[battery] {model} {state.voltage:.2f} V, {state.percentage:.1%} charge, cutoff {reason}', flush=True)
                last_reason = reason
        except (ValueError, KeyError, OverflowError, OSError, StopIteration, IndexError) as exc:
            error = exc
            stop.set()

    node = Node()
    if not node.subscribe(BatteryState, topic, forward):
        sys.exit(f'Cannot subscribe to {topic}')
    print(f'[battery] {topic} -> PX4 SITL UDP {port}, system {instance + 1}', flush=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    try:
        with subprocess.Popen(sys.argv[1:]) as px4:
            while px4.poll() is None and not stop.wait(0.1):
                pass
            if px4.poll() is None:
                px4.terminate()
                try:
                    px4.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    px4.kill()
    finally:
        node.unsubscribe(topic)
        link.close()
    if error is not None:
        sys.exit(f'Cannot forward Gazebo battery to PX4 ({error})')
    return px4.returncode


if __name__ == '__main__':
    sys.exit(main())
