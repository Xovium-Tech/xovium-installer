#!/usr/bin/env python3
"""Pin both Xovium Sim sources to the current main commits on GitHub."""
import argparse
from pathlib import Path
import re
import subprocess
import sys

KIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KIT / 'backend'))
from installers.xovium_sim import CORE, SOURCE_PATHS, repository
from xovium.core import atomic_json
from xovium.paths import read_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Compare pins with GitHub without writing changes')
    args = parser.parse_args()
    manifest = KIT / 'backend/assets' / CORE / 'sources.json'
    pins = {}
    for name in SOURCE_PATHS:
        url = repository(name)
        result = subprocess.run(['git', 'ls-remote', '--exit-code', url, 'refs/heads/main'],
                                text=True, stdout=subprocess.PIPE)
        match = re.fullmatch(r'([0-9a-f]{40})\trefs/heads/main', result.stdout.strip())
        if result.returncode or not match:
            raise SystemExit(f'Unable to resolve main at {url}')
        pins[name] = dict(repository=url, commit=match[1])
        print(name, match[1])
    if args.check:
        if read_json(manifest) != pins:
            raise SystemExit('Source pins differ from GitHub main. Run tools/sync_xovium_sim.py to update them.')
    else:
        atomic_json(manifest, pins)


if __name__ == '__main__':
    main()
