"""Prepare a loopback-only automatic router without disturbing an existing one."""
import configparser
import errno
from pathlib import Path
import socket
import sys


def available(port):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.bind(('127.0.0.1', port))
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                return False
            raise
    return True


def prepare(template, session):
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    with template.open() as stream:
        config.read_file(stream)
    if config.getint('General', 'TcpServerPort') != 0:
        raise ValueError('The automatic router must have TCP disabled.')
    endpoints = [config[name] for name in config.sections() if name.startswith('UdpEndpoint ')]
    used = {entry.getint('Port') for entry in endpoints}
    for entry in endpoints:
        if entry['Address'] != '127.0.0.1':
            raise ValueError('The automatic router requires loopback addresses.')
        port = entry.getint('Port')
        if entry['Mode'].lower() != 'server' or available(port):
            continue
        alternative = next((p for p in range(14800, 14900) if p not in used and available(p)), None)
        if alternative is None:
            raise ValueError(f'No free local port for {entry.name}. Close the other router or change the ports.')
        print(f'{entry.name} port {port} is busy. Using {alternative} for this session. '
              f'See {session / "ros.conf"}', file=sys.stderr)
        entry['Port'] = str(alternative)
        used.add(alternative)
    with (session / 'ros.conf').open('x') as stream:
        config.write(stream)
    return config.getint('UdpEndpoint px4_source', 'Port')


if __name__ == '__main__':
    try:
        print(prepare(Path(sys.argv[1]), Path(sys.argv[2])))
    except (OSError, configparser.Error, KeyError, ValueError) as error:
        sys.exit(f'Cannot prepare the local MAVLink router. {error}')
