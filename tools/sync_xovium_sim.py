#!/usr/bin/env python3
"""Package tracked sources from the two independent repositories for the installer."""
import argparse
import hashlib
import json
import lzma
from pathlib import Path
import subprocess

KIT = Path(__file__).resolve().parents[1]
ASSETS = KIT / 'backend/assets/xovium-sim'
SOURCES = {
    'xovium-sim': ['CMakeLists.txt', 'THIRD_PARTY.md', 'include', 'models', 'px4', 'src', 'tools', 'viewer'],
    'dynamic-terrain-headless': ['CMakeLists.txt', 'LICENSE', 'include', 'src', 'vendor'],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=KIT.parent, help='Directory containing both repositories')
    parser.add_argument('--check', action='store_true', help='Reproduce bundles at their pinned revisions')
    args = parser.parse_args()
    manifest = ASSETS / 'sources.json'
    pins = json.loads(manifest.read_text()) if args.check else {}
    output = {}
    for name, paths in SOURCES.items():
        git = ['git', '-C', args.root / name]
        commit = (pins[name]['commit'] if args.check else
                  subprocess.check_output([*git, 'rev-parse', 'HEAD'], text=True).strip())
        stream = subprocess.check_output([*git, 'archive', '--format=tar', commit, '--', *paths])
        archive = lzma.compress(stream)
        target = ASSETS / (name + '.tar.xz')
        output[name] = dict(commit=commit, sha256=hashlib.sha256(archive).hexdigest())
        if args.check:
            if output[name] != pins[name] or target.read_bytes() != archive:
                raise SystemExit(f'Source bundle differs for {name} at {commit}')
        else:
            ASSETS.mkdir(parents=True, exist_ok=True)
            target.write_bytes(archive)
        print(name, commit)
    if not args.check:
        manifest.write_text(json.dumps(output, indent=2) + '\n')


if __name__ == '__main__':
    main()
