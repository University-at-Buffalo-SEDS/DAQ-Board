"""The tool's own virtual environment (stdlib only), the same mechanism as the
board repos' build.py (H7-Prototype tools/venv_bootstrap.py).

daq_bench.py calls ensure_and_reexec() before anything else:

  * creates tools/daq_bench/.venv on first use -- with `uv venv` when uv is on
    PATH, otherwise `python -m venv`;
  * installs tools/daq_bench/requirements.txt into it (`uv pip install` or
    pip) and records a hash of the requirements + interpreter, so later runs
    skip the install until the requirements change;
  * re-runs daq_bench.py with the venv's interpreter.

Opt out with `--no-venv` or DAQ_BENCH_NO_VENV=1 (uses the current
interpreter). Delete tools/daq_bench/.venv to rebuild it.
"""
from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
VENV_DIR = TOOL_DIR / ".venv"
REQUIREMENTS = TOOL_DIR / "requirements.txt"
STAMP_NAME = ".daq-bench-requirements.sha256"
REEXEC_MARK = "DAQ_BENCH_IN_VENV"
OPT_OUT = "DAQ_BENCH_NO_VENV"


def venv_python(venv: Path = VENV_DIR) -> Path:
    if os.name == "nt":
        return venv / "Scripts" / "python.exe"
    return venv / "bin" / "python"


def requirements_digest(requirements: Path = REQUIREMENTS) -> str:
    h = hashlib.sha256()
    h.update(requirements.read_bytes() if requirements.exists() else b"")
    h.update(f"{sys.version_info.major}.{sys.version_info.minor}".encode())
    return h.hexdigest()


def inside_venv(venv: Path = VENV_DIR) -> bool:
    try:
        return Path(sys.prefix).resolve() == venv.resolve()
    except OSError:
        return False


def _log(msg: str) -> None:
    print(f"[venv] {msg}", file=sys.stderr, flush=True)


def _create(venv: Path, uv: str | None) -> None:
    if uv:
        _log(f"creating {venv} with uv")
        subprocess.run([uv, "venv", "--quiet", "--python", sys.executable, str(venv)], check=True)
    else:
        _log(f"creating {venv} with {sys.executable} -m venv")
        subprocess.run([sys.executable, "-m", "venv", str(venv)], check=True)


def _install(venv: Path, uv: str | None, requirements: Path) -> None:
    if not requirements.exists():
        return
    py = venv_python(venv)
    if uv:
        _log(f"installing {requirements.name} with uv")
        subprocess.run([uv, "pip", "install", "--quiet", "--python", str(py), "-r", str(requirements)],
                       check=True)
    else:
        _log(f"installing {requirements.name} with pip (first run downloads Qt, ~100 MB)")
        subprocess.run([str(py), "-m", "pip", "install", "--quiet", "--disable-pip-version-check", "-r",
                        str(requirements)], check=True)


def ensure_venv(venv: Path = VENV_DIR, requirements: Path = REQUIREMENTS, uv: str | None = None) -> Path:
    """Create/update the environment if needed; return its interpreter."""
    uv = uv if uv is not None else shutil.which("uv")
    py = venv_python(venv)
    if not py.exists():
        if venv.is_symlink():
            raise OSError(f"refusing to replace the symbolic link {venv}")
        if venv.exists():  # Half-created or from another platform: start over.
            shutil.rmtree(venv)
        _create(venv, uv)
    stamp = venv / STAMP_NAME
    digest = requirements_digest(requirements)
    if not stamp.exists() or stamp.read_text().strip() != digest:
        _install(venv, uv, requirements)
        stamp.write_text(digest + "\n")
    return py


def wants_venv(argv: list[str], environ=os.environ) -> bool:
    return not (environ.get(OPT_OUT) or environ.get(REEXEC_MARK) or "--no-venv" in argv)


def ensure_and_reexec(script: Path, argv: list[str]) -> list[str]:
    """Run inside the tool's venv. Returns argv without --no-venv."""
    use = wants_venv(argv)
    argv = [a for a in argv if a != "--no-venv"]
    if not use or inside_venv():
        return argv
    try:
        py = ensure_venv()
    except (OSError, subprocess.CalledProcessError) as error:
        _log(f"could not prepare {VENV_DIR} ({error}); continuing with {sys.executable}")
        return argv
    env = dict(os.environ, **{REEXEC_MARK: "1"})
    cmd = [str(py), str(script), *argv]
    if os.name == "nt":
        # Windows has no exec: run the child, forward Ctrl-C to it (it shares
        # the console) and exit with its status.
        proc = subprocess.Popen(cmd, env=env)
        while True:
            try:
                raise SystemExit(proc.wait())
            except KeyboardInterrupt:
                continue  # The child got it too and turns its outputs off.
    os.execve(str(py), cmd, env)
    return argv  # Unreachable.
