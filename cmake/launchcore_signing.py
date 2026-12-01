"""LaunchCore 3.0 image signing for build.py (the same file in every board repository).

Three ways to build, chosen by build.py's options and the environment:

  team      flight builds (default). The bootloader trusts the team key
            keys/seds-signing.pub; the packaged application image is signed
            with the team key file (default: keys/seds-signing.lckey of the
            pinned LaunchCore checkout, or --key-file). The passphrase comes
            from --passphrase-fd/--passphrase-file, the OS password store
            (launchcore_keys.py remember) or the terminal prompt.
  test      simulator builds (SEDS_FIRMWARE_SIM_TEST=1, as `build.py test --all`
            and the network bay set it). CMake creates a throwaway key in the
            build tree (LAUNCHCORE_SIGNING_TEST_KEY=ON), the bootloader trusts
            only that key, and the image is signed with it. Nothing here can
            sign for a vehicle, and these images never leave the simulator.
  none      --no-sign bench builds: a no-sign bootloader (LAUNCHCORE_SIGNING=OFF)
            that runs signed (flight) and unsigned images; the image is
            packaged with --no-sign.

Only LaunchCore's tools touch keys: this module never reads a key file or a
passphrase itself.
"""
from __future__ import annotations

import argparse
import os
import secrets
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional, Sequence

TEAM_PUBLIC_KEY = Path("keys") / "seds-signing.pub"
TEAM_KEY_FILE = Path("keys") / "seds-signing.lckey"  # inside the LaunchCore checkout
TEST_KEY_DIR = "launchcore-test-key"
TEST_KEY_NAME = "simulator-test.lckey"
TEST_PASSPHRASE_NAME = "passphrase"


@dataclass(frozen=True)
class SigningPlan:
    mode: str  # "team" | "test" | "none"
    key_file: Optional[Path] = None
    passphrase_fd: Optional[int] = None
    passphrase_file: Optional[Path] = None
    no_keyring: bool = False
    extra_env: dict = field(default_factory=dict)

    @property
    def signs(self) -> bool:
        return self.mode != "none"

    def cmake_args(self, repo_root: Path) -> list[str]:
        """Every signing cache value, explicitly, so a cached test key or
        no-sign setting never leaks into the next build of the same tree."""
        return [
            f"-DLAUNCHCORE_SIGNING={'OFF' if self.mode == 'none' else 'ON'}",
            f"-DLAUNCHCORE_SIGNING_TEST_KEY={'ON' if self.mode == 'test' else 'OFF'}",
            f"-DLAUNCHCORE_SIGNING_PUBLIC_KEYS={repo_root / TEAM_PUBLIC_KEY}",
        ]

    def describe(self) -> str:
        if self.mode == "none":
            return "no-sign bench build: the bootloader checks no signatures"
        if self.mode == "test":
            return "simulator build: throwaway test key in the build tree (never for a vehicle)"
        return f"flight build: signed with {self.key_file or 'the team key file'}"


def add_arguments(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("LaunchCore signing")
    group.add_argument("--no-sign", action="store_true",
                       help="Bench build: no-sign bootloader and unsigned image (runs signed "
                            "flight images too). Never fly it.")
    group.add_argument("--key-file", default=None,
                       help="Encrypted signing key file (default: keys/seds-signing.lckey of the "
                            "pinned LaunchCore checkout).")
    group.add_argument("--passphrase-fd", type=int, default=None,
                       help="Read the key passphrase from this file descriptor.")
    group.add_argument("--passphrase-file", default=None,
                       help="Read the key passphrase from this file (mode 600).")
    group.add_argument("--no-keyring", action="store_true",
                       help="Do not use a passphrase remembered in the OS password store.")


def plan_from_args(args: argparse.Namespace, env: Optional[dict] = None) -> SigningPlan:
    env = os.environ if env is None else env
    no_sign = bool(getattr(args, "no_sign", False))
    key_file = getattr(args, "key_file", None)
    passphrase_fd = getattr(args, "passphrase_fd", None)
    passphrase_file = getattr(args, "passphrase_file", None)
    if no_sign and (key_file or passphrase_fd is not None or passphrase_file):
        raise ValueError("--no-sign cannot be combined with --key-file or a passphrase option")
    if no_sign:
        return SigningPlan("none")
    explicit_key = key_file or passphrase_fd is not None or passphrase_file
    if env.get("SEDS_FIRMWARE_SIM_TEST") == "1" and not explicit_key:
        return SigningPlan("test", no_keyring=True)
    return SigningPlan(
        "team",
        key_file=Path(key_file).expanduser().resolve() if key_file else None,
        passphrase_fd=passphrase_fd,
        passphrase_file=Path(passphrase_file).expanduser().resolve() if passphrase_file else None,
        no_keyring=bool(getattr(args, "no_keyring", False)),
    )


REPO_ROOT = Path(__file__).resolve().parents[1]


def tool_env() -> dict:
    """Environment for LaunchCore's host tools: their venv lives in this
    repository's .venv (git-ignored) rather than in the fetched LaunchCore
    copy under the build tree, so every build tree and a clean build reuse
    one venv. LAUNCHCORE_VENV, when set, still wins."""
    env = dict(os.environ)
    env.setdefault("LAUNCHCORE_VENV", str(REPO_ROOT / ".venv"))
    return env


def _sign_tool(launchcore_source: Path) -> Path:
    tool = launchcore_source / "tools" / "launchcore_sign.py"
    if not tool.is_file():
        raise RuntimeError(f"LaunchCore signing tool was not fetched: {tool}")
    return tool


def verify_image(launchcore_source: Path, image: Path, public_keys: Sequence[Path]) -> bool:
    """True when the image carries a valid signature by one of the keys."""
    cmd = [sys.executable, str(_sign_tool(launchcore_source)), "verify"]
    for key in public_keys:
        cmd += ["--pub", str(key)]
    cmd.append(str(image))
    result = subprocess.run(cmd, capture_output=True, text=True, env=tool_env())
    return result.returncode == 0


def test_key_paths(build_dir: Path) -> tuple[Path, Path, Path]:
    directory = build_dir / TEST_KEY_DIR
    key = directory / TEST_KEY_NAME
    return key, key.with_suffix(".pub"), directory / TEST_PASSPHRASE_NAME


def sign_image(
    say: Callable[[str, str], None],
    plan: SigningPlan,
    repo_root: Path,
    build_dir: Path,
    launchcore_source: Path,
    image: Path,
) -> bool:
    """Sign `image` in place for the plan's bootloader. Returns True when the
    file changed (the caller then rebuilds the factory image)."""
    if not plan.signs:
        return False
    if plan.mode == "test":
        key_file, public_key, passphrase_file = test_key_paths(build_dir)
        if not key_file.is_file() or not passphrase_file.is_file():
            raise RuntimeError(f"Simulator test key missing from {key_file.parent}; reconfigure the build")
    else:
        key_file = plan.key_file or (launchcore_source / TEAM_KEY_FILE)
        public_key = repo_root / TEAM_PUBLIC_KEY
        passphrase_file = plan.passphrase_file
        if not key_file.is_file():
            raise RuntimeError(f"Signing key file not found: {key_file}")
    if verify_image(launchcore_source, image, [public_key]):
        say("ok", f"Image already signed for this bootloader: {image.name}")
        return False
    cmd = [sys.executable, str(_sign_tool(launchcore_source)), "image",
           "--key-file", str(key_file), "--resign"]
    pass_fds: tuple[int, ...] = ()
    if plan.passphrase_fd is not None:
        cmd += ["--passphrase-fd", str(plan.passphrase_fd)]
        pass_fds = (plan.passphrase_fd,)
    elif os.environ.get("LAUNCHCORE_KEY_PASSPHRASE_FD", "").isdigit():
        # LaunchCore's tools read this variable themselves; keep the fd open.
        pass_fds = (int(os.environ["LAUNCHCORE_KEY_PASSPHRASE_FD"]),)
    if passphrase_file is not None:
        cmd += ["--passphrase-file", str(passphrase_file)]
    if plan.no_keyring:
        cmd.append("--no-keyring")
    cmd.append(str(image))
    say("run", " ".join(cmd))
    subprocess.run(cmd, check=True, pass_fds=pass_fds, env=tool_env())
    if not verify_image(launchcore_source, image, [public_key]):
        raise RuntimeError(f"{image} does not verify against {public_key} after signing: "
                           "the key file does not belong to the bootloader's public key")
    return True


def factory_holds_image(factory: Path, image: Path, slot_offset: int) -> bool:
    """True when the flat factory image carries exactly `image` at the slot."""
    if not factory.is_file() or not image.is_file():
        return False
    package = image.read_bytes()
    with factory.open("rb") as handle:
        handle.seek(slot_offset)
        return handle.read(len(package)) == package


def sign_and_package(
    say: Callable[[str, str], None],
    plan: SigningPlan,
    repo_root: Path,
    build_dir: Path,
    launchcore_source: Path,
    image: Path,
    rebuild_factory: Optional[Callable[[], None]] = None,
    factory: Optional[Path] = None,
    slot_offset: int = 0,
    attempts: int = 3,
) -> bool:
    """Sign `image` and, with `rebuild_factory`, rebuild the factory image until
    it holds the signed package. A rebuild can relink the application (the
    SEDSnet build step), which packages a fresh unsigned image; that image is
    signed again. Returns True when the image was signed."""
    signed = False
    for _ in range(attempts):
        signed |= sign_image(say, plan, repo_root, build_dir, launchcore_source, image)
        if rebuild_factory is None or factory is None:
            return signed
        if not factory_holds_image(factory, image, slot_offset):
            rebuild_factory()
        still_signed = not plan.signs or verify_image(
            launchcore_source, image, [_public_key(plan, repo_root, build_dir)])
        if still_signed and factory_holds_image(factory, image, slot_offset):
            return signed
    raise RuntimeError(f"{factory} does not hold the signed {image.name} after {attempts} rebuilds")


def _public_key(plan: SigningPlan, repo_root: Path, build_dir: Path) -> Path:
    return test_key_paths(build_dir)[1] if plan.mode == "test" else repo_root / TEAM_PUBLIC_KEY


def make_test_key(launchcore_source: Path, build_dir: Path) -> Path:
    """Create the simulator's throwaway key (CMake calls this at configure time).
    The random passphrase only protects the file in the build tree."""
    key_file, public_key, passphrase_file = test_key_paths(build_dir)
    if key_file.is_file() and public_key.is_file() and passphrase_file.is_file():
        return public_key
    key_file.parent.mkdir(parents=True, exist_ok=True)
    for stale in (key_file, public_key, passphrase_file):
        stale.unlink(missing_ok=True)
    words = " ".join(secrets.token_hex(4) for _ in range(8))
    fd = os.open(passphrase_file, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as handle:
        handle.write(words + "\n")
    subprocess.run(
        [sys.executable, str(launchcore_source / "tools" / "launchcore_keys.py"), "new",
         "--key-file", str(key_file), "--passphrase-file", str(passphrase_file), "--no-keyring",
         "--kdf-memory-mib", "64", "--kdf-iterations", "2",
         "--label", "simulator-only throwaway key (build tree)"],
        check=True, stdout=subprocess.DEVNULL, env=tool_env(),
    )
    return public_key


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    test_key = sub.add_parser("make-test-key", help="create the simulator throwaway key")
    test_key.add_argument("--launchcore", type=Path, required=True)
    test_key.add_argument("--build-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.cmd == "make-test-key":
        print(make_test_key(args.launchcore, args.build_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
