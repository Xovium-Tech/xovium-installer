"""Capture pinned Ogre thermal pixels, including quantization and runtime edits."""
from pathlib import Path
import hashlib
import json
import os
import struct
import subprocess
import zlib

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-thermal-reference'
# Deterministic authored red-channel heat signature, no external image source.
width = height = 8
pixels = bytes(channel for y in range(height) for x in range(width)
               for channel in (round(255 * x / (width - 1)), 0, 0))
def chunk(kind, data):
    return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))
raw = b''.join(b'\0' + pixels[y * width * 3:(y + 1) * width * 3] for y in range(height))
png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
       + chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b''))
texture = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/thermal-signature.png'
texture.write_bytes(png)
cases = []
for format_name in ('L16', 'L8'):
    for mode in ('uniform', 'no_range', 'ambient_colors', 'resolution', 'clamp',
                 'negative', 'saturation', 'transparent_heat', 'transparent_ambient',
                 'occlusion', 'near', 'far', 'intrinsics', 'projection', 'pose',
                 'noise', 'noise_mean', 'signature', 'motion', 'temperature_change',
                 'ambient_change', 'range_change', 'resolution_change', 'clamp_change',
                 'signature_change', 'default8'):
        name = format_name + '-' + mode
        output = root / ('.build/gazebo-reference/thermal-' + name + '.json')
        run = subprocess.run([str(runner), format_name, mode, str(texture), str(output)],
                             capture_output=True, text=True, timeout=120,
                             env={**os.environ, 'GZ_PARTITION': 'xovium-thermal-' + name})
        output.with_suffix('.log').write_text(run.stdout + run.stderr)
        run.check_returncode()
        cases.append(json.loads(output.read_text()))
        print('Captured actual thermal image:', name, flush=True)
producer = root / 'tests/gazebo/thermal_reference.cpp'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'signature': 'TestData/thermal-signature.png',
    'signature_sha256': hashlib.sha256(png).hexdigest(),
    'scope': 'Actual gz-sensors 10.1.1 ThermalCameraSensor and Ogre2 10.0.2 images/calibration; L16/L8, authored temperatures, heat texture, ambient color variation, clipping, noise and runtime edits.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-thermal-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', path, flush=True)
