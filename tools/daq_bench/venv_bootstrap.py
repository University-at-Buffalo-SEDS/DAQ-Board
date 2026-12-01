"""The repository's virtual environment for daq_bench.py (stdlib only).

The same mechanism as LaunchCore's tools/launchcore_venv.py, which the
board's LaunchCore tools use with the same <repo>/.venv, so both share it.
daq_bench.py calls ensure_and_reexec() before anything else:

  * creates <repo>/.venv on first use -- `uv venv` when uv is on PATH, else
    (or when uv fails) `python -m venv`;
  * installs tools/daq_bench/requirements.txt into it (`uv pip install`;
    when that fails, often an unwritable uv cache, `uv pip install
    --no-cache`, then ensurepip + the venv's pip) and records a hash of the
    requirements + interpreter, so later runs skip the install until the
    requirements change;
  * re-runs daq_bench.py with the venv's interpreter.

DAQ_BENCH_VENV=dir picks another venv. --no-venv or DAQ_BENCH_NO_VENV=1 uses
the current interpreter. Packages are never installed into the interpreter
that started the tool. When the venv cannot be prepared the tool says why
and carries on with the current interpreter (the CLI and --simulate need
only the standard library).
"""
from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

TOOL_DIR = Path(__file__).resolve().parent
ROOT = TOOL_DIR.parents[1]
REQUIREMENTS = TOOL_DIR / "requirements.txt"
STAMP_NAME = ".daq-bench-requirements.sha256"
REEXEC_MARK = "DAQ_BENCH_IN_VENV"
OPT_OUT = "DAQ_BENCH_NO_VENV"


class BootstrapError(RuntimeError):
    """The environment could not be prepared; the message says what to do."""


def venv_dir(env: Optional[dict] = None) -> Path:
    env = os.environ if env is None else env
    return Path(env["DAQ_BENCH_VENV"]).expanduser() if env.get("DAQ_BENCH_VENV") else ROOT / ".venv"


def venv_python(venv: Path) -> Path:
    return venv / ("Scripts/python.exe" if os.name == "nt" else "bin/python")


def requirements_digest(requirements: Path = REQUIREMENTS) -> str:
    h = hashlib.sha256(requirements.read_bytes() if requirements.exists() else b"")
    h.update(f"{sys.version_info.major}.{sys.version_info.minor}".encode())
    return h.hexdigest()


def _same_path(a: Path, b: Path) -> bool:
    try:
        return a.resolve() == b.resolve()
    except OSError:
        return False


@dataclass(frozen=True)
class Plan:
    """actions: subset of create, install, reexec (in that order); empty
    means run in the current interpreter as it is."""
    actions: tuple
    uv: Optional[str]
    venv: Path


def wants_venv(argv: Sequence[str], env: Optional[dict] = None) -> bool:
    env = os.environ if env is None else env
    return not (env.get(OPT_OUT) or "--no-venv" in argv)


def plan(argv: Sequence[str], *, env: Optional[dict] = None, which: Callable = shutil.which,
         requirements: Path = REQUIREMENTS, prefix: Optional[str] = None) -> Plan:
    """Decide what to do. Pure apart from reading the venv's stamp file."""
    env = os.environ if env is None else env
    venv = venv_dir(env)
    uv = which("uv")
    if not wants_venv(argv, env):
        return Plan((), uv, venv)
    inside = _same_path(Path(sys.prefix if prefix is None else prefix), venv)
    if env.get(REEXEC_MARK) and not inside:
        return Plan((), uv, venv)  # Re-executed but somewhere else: never loop.
    actions = []
    if not inside and not venv_python(venv).exists():
        actions.append("create")
    stamp = venv / STAMP_NAME
    if ("create" in actions or not stamp.exists()
            or stamp.read_text().strip() != requirements_digest(requirements)):
        actions.append("install")
    if not inside:
        actions.append("reexec")
    return Plan(tuple(actions), uv, venv)


def _log(message: str) -> None:
    print(f"[daq_bench venv] {message}", file=sys.stderr, flush=True)


def create_commands(venv: Path, uv: Optional[str]) -> list[list[str]]:
    if uv:
        return [[uv, "venv", "--quiet", "--python", sys.executable, str(venv)]]
    return [[sys.executable, "-m", "venv", str(venv)]]


def install_attempts(venv: Path, uv: Optional[str], requirements: Path = REQUIREMENTS) -> list[list[list[str]]]:
    """Install commands, tried in order until one sequence succeeds: uv, uv
    without its cache (a cache once created by `sudo uv`, a full or read-only
    home), then the venv's own pip (a uv-made venv has none until ensurepip)."""
    py = str(venv_python(venv))
    pip = [[py, "-m", "ensurepip", "--upgrade"],
           [py, "-m", "pip", "install", "--quiet", "--disable-pip-version-check", "-r", str(requirements)]]
    if not uv:
        return [pip]
    return [
        [[uv, "pip", "install", "--quiet", "--python", py, "-r", str(requirements)]],
        [[uv, "pip", "install", "--quiet", "--no-cache", "--python", py, "-r", str(requirements)]],
        pip,
    ]


def _is_venv_dir(venv: Path) -> bool:
    return venv.is_dir() and not venv.is_symlink() and (venv / "pyvenv.cfg").is_file()


def execute(p: Plan, script: Path, argv: Sequence[str], *, run: Callable = subprocess.run,
            execv: Callable = os.execve, requirements: Path = REQUIREMENTS) -> None:
    """Carry out a plan. Returns when there is nothing to re-execute (or
    execv is a fake); raises BootstrapError with instructions on failure."""
    if not p.actions:
        return
    venv = p.venv
    try:
        if "create" in p.actions:
            if venv.exists() or venv.is_symlink():
                # Half-created or from another platform: start over, but only
                # ever remove a directory that is a virtual environment.
                if not _is_venv_dir(venv):
                    raise BootstrapError(f"{venv} exists but is not a Python virtual environment; "
                                         "move it away or set DAQ_BENCH_VENV")
                shutil.rmtree(venv)
            _log(f"creating {venv} with {'uv' if p.uv else sys.executable + ' -m venv'}")
            try:
                for cmd in create_commands(venv, p.uv):
                    run(cmd, check=True)
            except (OSError, subprocess.CalledProcessError) as error:
                if not p.uv:
                    raise
                _log(f"uv venv failed ({error}); creating it with {sys.executable} -m venv")
                if _is_venv_dir(venv) or (venv.is_dir() and not any(venv.iterdir())):
                    shutil.rmtree(venv)
                for cmd in create_commands(venv, None):
                    run(cmd, check=True)
        if "install" in p.actions:
            _log(f"installing {requirements.name} into {venv} (first time: Qt, ~100 MB download)")
            attempts = install_attempts(venv, p.uv, requirements)
            for i, commands in enumerate(attempts):
                try:
                    for cmd in commands:
                        run(cmd, check=True)
                    break
                except (OSError, subprocess.CalledProcessError) as error:
                    if i == len(attempts) - 1:
                        raise
                    _log(f"install failed ({error}); retrying "
                         f"{'with uv without its cache' if i == 0 else 'with the venv pip'}. If uv's "
                         "cache is not writable, fix its owner (`sudo chown -R \"$USER\" ~/.cache/uv`) "
                         "or run `uv cache clean`.")
            (venv / STAMP_NAME).write_text(requirements_digest(requirements) + "\n")
    except (OSError, subprocess.CalledProcessError) as error:
        raise BootstrapError(
            f"could not prepare {venv}: {error}. Common causes: uv's cache is not writable, no "
            f"network access. To install by hand:\n  {venv_python(venv)} -m pip install -r "
            f"{requirements}") from error
    if "reexec" not in p.actions:
        return
    py = venv_python(venv)
    env = dict(os.environ, **{REEXEC_MARK: "1"})
    cmd = [str(py), str(script), *argv]
    if os.name == "nt":
        # Windows has no exec: run the child (it shares the console, so it
        # gets Ctrl-C too and turns its outputs off) and exit with its status.
        proc = subprocess.Popen(cmd, env=env)
        while True:
            try:
                raise SystemExit(proc.wait())
            except KeyboardInterrupt:
                continue
    execv(str(py), cmd, env)


def ensure_and_reexec(script: Path, argv: list[str]) -> list[str]:
    """Run inside the repository venv. Returns argv without --no-venv."""
    p = plan(argv)
    rest = [a for a in argv if a != "--no-venv"]
    try:
        execute(p, Path(script).resolve(), rest)
    except BootstrapError as error:
        _log(f"{error}\ncontinuing with {sys.executable}")
    return rest
