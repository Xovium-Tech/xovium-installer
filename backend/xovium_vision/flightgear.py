"""Export and read vehicle poses with FlightGear's file-based Generic Protocol."""

from collections.abc import Iterator
import math
from pathlib import Path
import re

from .core import MAX_LINE_BYTES, VisionError


def capture_args(path: str | Path, hz: int = 30) -> list[str]:
    """Return extra fgfs arguments. Use shlex.join on them for Xovium's FG_ARGS_ADD."""
    if type(hz) is not int or hz <= 0:
        raise VisionError('FlightGear capture rate must be a positive integer in Hz')
    destination = Path(path).expanduser().absolute()
    if any(char in str(destination) for char in ',\r\n\0'):
        raise VisionError('FlightGear output path cannot contain commas, line breaks or NUL')
    if not destination.parent.is_dir():
        raise VisionError(f'FlightGear output directory does not exist: {destination.parent}')
    if destination.exists() or destination.is_symlink():
        raise VisionError(f'Choose a new FlightGear output file: {destination}')
    # FlightGear looks for Protocol/<name>.xml under each --data root.
    root = Path(__file__).resolve().parent
    return [f'--data={root}', f'--generic=file,out,{hz},{destination},flightgear-vision']


def _pose(line: str) -> dict:
    fields = line.strip().split(',')
    if len(fields) != 7:
        raise ValueError('expected seven comma-separated FlightGear values')
    # Parse the fixed-point clock directly to preserve nanoseconds on long runs.
    clock = re.fullmatch(r'([0-9]{1,10})(?:\.([0-9]{1,9}))?', fields[0])
    if not clock:
        raise ValueError('expected nonnegative elapsed seconds with up to nine decimal places')
    capture_ns = int(clock[1]) * 1_000_000_000 + int((clock[2] or '').ljust(9, '0'))
    if capture_ns >= 2**63:
        raise ValueError('FlightGear time exceeds int64 nanoseconds')
    lat, lon, feet, roll, pitch, heading = map(float, fields[1:])
    if not math.isfinite(feet):
        raise ValueError('expected a finite MSL altitude in feet')
    for name, value, low, high in (
        ('latitude', lat, -90, 90), ('longitude', lon, -180, 180),
        ('roll', roll, -180, 180), ('pitch', pitch, -90, 90), ('heading', heading, 0, 360)
    ):
        if not low <= value <= high:
            raise ValueError(f'expected {name} in [{low}, {high}] degrees')
    return dict(capture_ns=capture_ns, latitude_deg=lat, longitude_deg=lon,
                altitude_msl_m=feet * 0.3048, roll_deg=roll, pitch_deg=pitch,
                heading_deg=0.0 if heading == 360 else heading)


def poses(path: str | Path) -> Iterator[dict]:
    """Read one headerless flightgear-vision CSV session, retaining repeated sim times.

    Time is /sim/time/elapsed-sec, including any elapsed time before recording.
    Position and Euler angles describe the vehicle. Camera extrinsics and image
    exposure times must come from the renderer.
    """
    previous_ns = None
    with Path(path).open('rb') as stream:
        lines = iter(lambda: stream.readline(MAX_LINE_BYTES + 1), b'')
        for number, line in enumerate(lines, 1):
            try:
                if len(line) > MAX_LINE_BYTES:
                    raise ValueError('FlightGear record too long')
                pose = _pose(line.decode('ascii'))
                if previous_ns is not None and pose['capture_ns'] < previous_ns:
                    raise ValueError('FlightGear elapsed time moved backwards')
            except ValueError as exc:
                raise VisionError(f'{path}:{number}: {exc}') from exc
            previous_ns = pose['capture_ns']
            yield pose
    if previous_ns is None:
        raise VisionError(f'{path}: empty FlightGear capture')
