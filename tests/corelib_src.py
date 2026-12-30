"""Where CoreLib's sources are for this board build: the pinned checkout in
.deps/seds-corelib-<commit> (cmake/seds_corelib_fetch.cmake), or
FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB / SEDS_CORELIB_DIR while developing.

Tests that compiled code cut out of Core/ now read the moved code here; only
the path changes. Without a configured build the pinned commit is cloned into
.deps/ the same way CMake does it (the cache is checked against the pin)."""
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REPOSITORY = 'https://github.com/University-at-Buffalo-SEDS/seds-corelib.git'


def corelib_pin() -> str:
    text = (ROOT / 'cmake' / 'seds_corelib_fetch.cmake').read_text()
    return re.search(r'SEDS_CORELIB_GIT_COMMIT "([0-9a-f]{40})"', text).group(1)


def _head(path: Path) -> str:
    result = subprocess.run(['git', '-C', str(path), 'rev-parse', 'HEAD'],
                            capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else ''


def corelib_dir() -> Path:
    for var in ('SEDS_CORELIB_DIR', 'FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB'):
        if os.environ.get(var):
            return Path(os.environ[var])
    pin = corelib_pin()
    path = ROOT / '.deps' / f'seds-corelib-{pin}'
    if (path / '.git').exists():
        if _head(path) != pin:
            raise RuntimeError(f'{path} is not at the pinned CoreLib commit {pin}; '
                               'reconfigure the firmware (CMake fetches it again)')
        return path
    if path.exists():
        raise RuntimeError(f'{path} is not a CoreLib checkout; reconfigure the firmware')
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(['git', 'clone', '--quiet', REPOSITORY, str(path)], check=True)
    subprocess.run(['git', '-C', str(path), 'checkout', '--quiet', '--detach', pin], check=True)
    return path


def corelib_src(name: str) -> Path:
    """corelib_src('safety.c')"""
    return corelib_dir() / 'src' / name


def corelib_include() -> Path:
    """For -I in a test's cc call."""
    return corelib_dir() / 'include'
