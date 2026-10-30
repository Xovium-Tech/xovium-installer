"""Read actual shared-library locations from the development reference process's loader trace."""
import hashlib
from pathlib import Path
import re


def loaded_libraries(trace, soname_prefix, version):
    pattern = r'calling init: ([^\s]*' + re.escape(soname_prefix) + r'[^\s]*)'
    paths = {Path(name).resolve() for name in re.findall(pattern, trace)}
    if not paths or any(not p.name.endswith('.so.' + version) for p in paths):
        raise RuntimeError(f'Unexpected loaded {soname_prefix} libraries: {paths}')
    return {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
