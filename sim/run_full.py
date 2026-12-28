from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone

SIMULATOR_REPOSITORY = (
    "https://github.com/University-at-Buffalo-SEDS/FirmwareSimulator.git"
)
SIMULATOR_INTERFACE_VERSION = "0.4.19"
# local-dev-v<version> images are rebuilt from changing FirmwareSimulator
# sources under one tag. Refuse an image whose simulator predates the revision
# this board's layout needs: 12f3b71 (framed probe samples, which host load
# cannot drop; it follows 79f98f5, the U5 factory boot budget). A stale image
# reported a DAQ factory boot hang that did not exist. Raise this when the board
# starts relying on newer simulator behaviour. Labelled images (FirmwareSimulator
# 8dcf678 and later) carry the commit time; others are judged by creation time.
SIMULATOR_REQUIRED_REVISION = "12f3b71"
SIMULATOR_REQUIRED_COMMIT_TIME = datetime(2026, 11, 10, 4, 49, 55, tzinfo=timezone.utc)
SIMULATOR_COMMIT_TIME_LABEL = "edu.buffalo.seds.firmware-sim.commit-time"
FIRMWARE_BRANCH = "dev"
FIRMWARE_ORGANIZATION = "University-at-Buffalo-SEDS"
SIMULATOR_DOCKER_PLATFORM = os.environ.get(
    "SEDS_FIRMWARE_SIM_PLATFORM", "linux/amd64"
)


def daq_loadcell_observer_config() -> dict:
    """Observe each current loadcell stream at its publication rate.

    The aggregate 100 packet/s firmware scheduler publishes each loadcell at
    40 Hz. Older firmware can explicitly select its observer cadence; this
    setting never changes acquisition, SD logging or firmware publication.
    """
    try:
        rate = int(os.environ.get("SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ", "40"))
    except ValueError as error:
        raise RuntimeError("SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ must be an integer in 1..1000") from error
    if not 1 <= rate <= 1000:
        raise RuntimeError("SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ must be an integer in 1..1000")
    return {
        "environment": {"GS_SIM_DAQ_LOADCELL_HZ": str(rate)},
        "assertion": {
            "name": f"GroundStation received the DAQ raw {rate} Hz loadcell stream",
            "node": "groundstation",
            "contains": f"full-bay DAQ raw loadcell {rate} Hz stream reached GroundStation",
        },
    }


def simulated_fill_link() -> dict[str, str]:
    """Select the actual bounded Pico transport for linked qualification."""
    mode = os.environ.get("SEDS_FIRMWARE_SIM_FILL_TRANSPORT", "discovery").strip().lower()
    modes = {
        "discovery": ("GS_FILL_PICO_DISCOVERY_PORT", "pico_fi_discovery_to_uart"),
        "tcp": ("GS_FILL_PICO_TCP_ADDRESS", "pico_fi_tcp_to_uart"),
        "i2c": ("GS_SIMULATED_I2C_SOCKET", "pico_fi_i2c_to_uart"),
    }
    if mode not in modes:
        raise RuntimeError("SEDS_FIRMWARE_SIM_FILL_TRANSPORT must be discovery, tcp or i2c")
    env, transport = modes[mode]
    return {"link": "fill_pico", "env": env, "transport": transport}


def write_network_comms_config(root: Path) -> None:
    # A private fixture: never modify the user's live transport settings.
    transport = simulated_fill_link()["transport"]
    if transport == "pico_fi_discovery_to_uart":
        fill = {"interface": "pico_fi_tcp", "mode": "server",
                "address": "0.0.0.0:0", "discovery": True}
    elif transport == "pico_fi_tcp_to_uart":
        fill = {"interface": "pico_fi_tcp", "mode": "client",
                "address": "127.0.0.1:9000", "discovery": False}
    else:
        fill = {"interface": "i2c", "bus": 1, "addr": 85,
                "chunk_delay_ms": 0, "initial_wait_ms": 0, "protocol_version": 2}
    config = {
        "version": 1,
        "av_bay": {"interface": "serial", "port": "/dev/ttyAMA0",
                   "baud_rate": 115200, "protocol": "raw_uart"},
        "fill_box": fill,
    }
    path = root / "comms-v2.json"
    path.write_text(json.dumps(config, indent=2), encoding="utf-8")
    path.chmod(0o644)


def docker_run_prefix(docker: str) -> list[str]:
    command = [docker, "run", "--platform", SIMULATOR_DOCKER_PLATFORM, "--rm"]
    network = os.environ.get("SEDS_FIRMWARE_SIM_DOCKER_NETWORK")
    if network:
        command.extend(["--network", network])
    return command


def run_live(command: list[str], label: str) -> None:
    """Run a quiet simulator command with visible liveness updates."""
    print(f"[SIM] {label} started", flush=True)
    started = time.monotonic()
    next_update = started + 5.0
    process = subprocess.Popen(command)
    while process.poll() is None:
        now = time.monotonic()
        if now >= next_update:
            print(f"[SIM] {label} running ({int(now - started)}s elapsed)", flush=True)
            next_update = now + 5.0
        time.sleep(0.25)
    if process.returncode != 0:
        raise subprocess.CalledProcessError(process.returncode, command)
    print(f"[SIM] {label} completed ({int(time.monotonic() - started)}s)", flush=True)


def require_docker() -> str:
    daq_loadcell_observer_config()  # Reject invalid observer settings before any Docker call.
    docker = shutil.which("docker")
    if docker is None:
        raise RuntimeError(
            "Docker is required for build.py test --all. Install Docker Engine "
            "or Docker Desktop, then retry."
        )
    probe = subprocess.run(
        [docker, "info", "--format", "{{.ServerVersion}}"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if probe.returncode != 0:
        detail = (probe.stderr or probe.stdout).strip()
        raise RuntimeError(
            "Docker is installed, but its daemon is not available. On Linux, start "
            "it with 'sudo systemctl start docker'; if access is denied, add your "
            "user to the docker group and log in again. On Docker Desktop, start "
            "the application."
            + (f"\nDocker reported: {detail}" if detail else "")
        )
    return docker


def load_layout_for_build(repo_root: Path, build_subdir: str | None) -> dict:
    layout = json.loads((repo_root / "sim" / "board.json").read_text(encoding="utf-8"))
    if build_subdir is not None:
        for name, value in layout.get("artifacts", {}).items():
            parts = Path(value).parts
            if len(parts) >= 3 and parts[0] == "build":
                layout["artifacts"][name] = str(
                    Path("build", build_subdir, *parts[2:])
                )
    # Resolve an explicitly requested legacy hook from the exact ELF. Never
    # introduce synthetic time into a layout using its real hardware timer.
    elf_value = layout.get("artifacts", {}).get("elf")
    nm = shutil.which("arm-none-eabi-nm")
    if elf_value:
        elf = repo_root / elf_value
        cache_path = elf.parent / "CMakeCache.txt"
        if not nm and cache_path.is_file():
            for line in cache_path.read_text(encoding="utf-8").splitlines():
                if line.startswith("CMAKE_NM:FILEPATH="):
                    candidate = line.split("=", 1)[1]
                    if Path(candidate).is_file():
                        nm = candidate
                    break
        if elf.is_file():
            probes = layout.get("execution", {}).get("memory_probes", [])
            if probes and not nm:
                raise RuntimeError("arm-none-eabi-nm is required to validate simulator probe symbols")
            if nm and (probes or "hal_tick_address" in layout.get("execution", {})):
                output = subprocess.check_output([nm, "-n", str(elf)], text=True)
                symbols = {fields[-1]: fields[0] for line in output.splitlines()
                           if len(fields := line.split()) >= 3}
                # GCC LTO can privatize a file-local volatile counter while
                # retaining it at the same real guest address. Resolve only a
                # unique exact compiler suffix; ambiguous probes fail closed.
                for probe in probes:
                    symbol = probe["symbol"]
                    if symbol in symbols:
                        continue
                    prefix = symbol + ".lto_priv."
                    aliases = [candidate for candidate in symbols
                               if candidate.startswith(prefix) and candidate[len(prefix):].isdigit()]
                    if len(aliases) == 1:
                        probe["symbol"] = aliases[0]
                missing = [probe["symbol"] for probe in probes if probe["symbol"] not in symbols]
                if missing:
                    raise RuntimeError(
                        f"Simulator probes missing from {elf}: {', '.join(missing)}. "
                        "Rebuild with SEDS_FIRMWARE_SIM_TEST=ON and retain the configured diagnostics."
                    )
                if "hal_tick_address" in layout.get("execution", {}) and "uwTick" in symbols:
                    layout["execution"]["hal_tick_address"] = int(symbols["uwTick"], 16)
    return layout


def _image_exists(docker: str, image: str) -> bool:
    result = subprocess.run(
        [docker, "image", "inspect", image],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return result.returncode == 0


def _source_revision(source: Path) -> tuple[str, str] | None:
    """The checkout's commit (-dirty with uncommitted changes) and its UTC
    commit time, for the image's revision labels. Read with Popen, so docker
    command mocks of subprocess.run never see these git queries."""
    def git(*args: str) -> tuple[int, str]:
        process = subprocess.Popen(["git", "-C", str(source), *args], text=True,
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        output, _ = process.communicate()
        return process.returncode, output.strip()
    try:
        status, revision = git("rev-parse", "HEAD")
        stamp_status, stamp = git("show", "-s", "--format=%ct", "HEAD")
        if status != 0 or stamp_status != 0 or not revision:
            return None
        when = datetime.fromtimestamp(int(stamp), tz=timezone.utc)
        dirty = git("diff", "--quiet", "HEAD", "--")[0] != 0
    except (OSError, ValueError):
        return None
    return (revision + ("-dirty" if dirty else ""), when.strftime("%Y-%m-%dT%H:%M:%SZ"))


def _build_simulator_image(ui, docker: str, source: Path, image: str) -> None:
    build = [
        docker, "build",
        "--platform", SIMULATOR_DOCKER_PLATFORM,
        "--progress=plain",
    ]
    revision = _source_revision(source)
    if revision is not None:
        build += ["--build-arg", f"SOURCE_REVISION={revision[0]}",
                  "--build-arg", f"SOURCE_COMMIT_TIME={revision[1]}"]
    build += ["-t", image, str(source)]
    ui.say("run", " ".join(build))
    subprocess.run(build, check=True)


def _docker_time(text: str) -> datetime | None:
    """Docker/label timestamps: nanoseconds and Z or a numeric offset."""
    match = re.fullmatch(
        r"(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(?:\.(\d+))?(Z|[+-]\d\d:\d\d)", text.strip()
    )
    if not match:
        return None
    fraction = (match.group(2) or "0")[:6].ljust(6, "0")
    zone = "+00:00" if match.group(3) == "Z" else match.group(3)
    return datetime.fromisoformat(f"{match.group(1)}.{fraction}{zone}")


def _image_inspect(docker: str, image: str, template: str) -> str | None:
    result = subprocess.run(
        [docker, "image", "inspect", "--format", template, image],
        capture_output=True, text=True,
    )
    return result.stdout if result.returncode == 0 else None


def simulator_image_age(docker: str, image: str) -> tuple[datetime | None, str]:
    """When the image's simulator source dates from, and how that is known.

    FirmwareSimulator 8dcf678 and later label the commit and its commit time.
    An unlabelled image can be no newer than its creation time."""
    labels_text = _image_inspect(docker, image, "{{json .Config.Labels}}")
    try:
        labels = json.loads(labels_text) if labels_text else {}
    except json.JSONDecodeError:
        labels = {}
    labels = labels or {}
    committed = _docker_time(labels.get(SIMULATOR_COMMIT_TIME_LABEL, "") or "")
    if committed is not None:
        revision = labels.get("org.opencontainers.image.revision") or "unknown"
        return committed, f"revision {revision} committed {committed.isoformat()}"
    created = _docker_time(_image_inspect(docker, image, "{{.Created}}") or "")
    if created is not None:
        return created, f"no revision label, built {created.isoformat()}"
    return None, "no revision label or creation time"


def _require_current_image(docker: str, image: str) -> None:
    """Refuse an image older than the simulator this board's layout needs."""
    when, how = simulator_image_age(docker, image)
    if when is not None and when >= SIMULATOR_REQUIRED_COMMIT_TIME:
        return
    if os.environ.get("SEDS_FIRMWARE_SIM_ALLOW_OLD") == "1":
        print(f"warning: using {image} ({how}), older than FirmwareSimulator "
              f"{SIMULATOR_REQUIRED_REVISION}; SEDS_FIRMWARE_SIM_ALLOW_OLD=1", file=sys.stderr)
        return
    raise RuntimeError(
        f"{image} ({how}) is older than FirmwareSimulator "
        f"{SIMULATOR_REQUIRED_REVISION} ({SIMULATOR_REQUIRED_COMMIT_TIME.isoformat()}), "
        "which this board requires; its results are not valid for this layout. "
        "Rebuild it from a current FirmwareSimulator dev checkout with "
        "SEDS_FIRMWARE_SIM_SOURCE=/path/to/FirmwareSimulator, select a current "
        "image with SEDS_FIRMWARE_SIM_IMAGE, or set SEDS_FIRMWARE_SIM_ALLOW_OLD=1 "
        "to run it anyway."
    )


def resolve_simulator_image(ui, docker: str, repo_root: Path, _architecture: str) -> str:
    requested = os.environ.get(
        "SEDS_FIRMWARE_SIM_IMAGE",
        "ghcr.io/university-at-buffalo-seds/firmwaresimulator:dev",
    )
    local = f"seds-firmware-simulator:local-dev-v{SIMULATOR_INTERFACE_VERSION}"
    configured_source = os.environ.get("SEDS_FIRMWARE_SIM_SOURCE")
    if configured_source:
        source = Path(configured_source).expanduser().resolve()
        if not source.joinpath("Dockerfile").is_file():
            raise RuntimeError(
                f"SEDS_FIRMWARE_SIM_SOURCE does not contain a Dockerfile: {source}"
            )
        _build_simulator_image(ui, docker, source, local)
        _require_current_image(docker, local)
        return local

    # An explicitly selected local development image is used without a pull,
    # but it must still contain the simulator revision this layout requires.
    # Dev qualification follows the dev GroundStation observer; explicit images remain usable.
    if "SEDS_FIRMWARE_SIM_IMAGE" in os.environ and _image_exists(docker, requested):
        _require_current_image(docker, requested)
        return requested

    ui.say("run", f"{docker} pull --platform {SIMULATOR_DOCKER_PLATFORM} {requested}")
    # Always refresh mutable tags such as latest. Inherit terminal streams so
    # layer downloads and extraction remain visible instead of looking hung.
    pull = subprocess.run(
        [docker, "pull", "--platform", SIMULATOR_DOCKER_PLATFORM, requested]
    )
    if pull.returncode == 0 or _image_exists(docker, requested):
        _require_current_image(docker, requested)
        return requested
    # local-dev-v<version> is reused across simulator revisions.
    if _image_exists(docker, local):
        _require_current_image(docker, local)
        return local

    git = shutil.which("git")
    if git is None:
        raise RuntimeError(
            "The published simulator image is unavailable and git is required "
            "to build it from source."
        )
    ui.say(
        "info",
        "Published simulator image unavailable; cloning FirmwareSimulator and "
        "building a local image.",
    )
    # A fresh clone of dev is current by construction.
    with tempfile.TemporaryDirectory(prefix="seds-firmware-simulator-") as directory:
        source = Path(directory) / "FirmwareSimulator"
        try:
            subprocess.run(
                [
                    git, "clone", "--depth", "1", "--branch", "dev",
                    SIMULATOR_REPOSITORY, str(source),
                ],
                check=True,
            )
            _build_simulator_image(ui, docker, source, local)
        except subprocess.CalledProcessError as exc:
            raise RuntimeError(
                "The simulator image could not be pulled and its source fallback "
                "could not be built."
            ) from exc
    return local


def write_container_layout(directory: Path, layout: dict) -> Path:
    directory.chmod(0o755)
    layout_path = directory / "board.json"
    layout_path.write_text(json.dumps(layout, indent=2), encoding="utf-8")
    layout_path.chmod(0o644)
    return layout_path


def run_full_simulation(
    ui, repo_root: Path, architecture: str, build_subdir: str | None = None
) -> None:
    """Run this board's file-defined simulation inside Docker."""
    docker = require_docker()

    image = resolve_simulator_image(ui, docker, repo_root, architecture)

    layout = load_layout_for_build(repo_root, build_subdir)

    with tempfile.TemporaryDirectory(prefix="seds-firmware-layout-") as directory:
        write_container_layout(Path(directory), layout)
        command = [
            *docker_run_prefix(docker),
            "-v", f"{repo_root}:/firmware:ro",
            "-v", f"{directory}:/simulation:ro",
            image, "run",
            "--layout", "/simulation/board.json",
            "--firmware-root", "/firmware",
        ]
        ui.say("run", " ".join(command))
        run_live(command, "firmware simulation")


def run_memory_profile(
    ui, repo_root: Path, architecture: str, build_subdir: str | None = None
) -> None:
    """Run a long, repeatedly sampled allocator profile against the real ELF."""
    docker = require_docker()
    image = resolve_simulator_image(ui, docker, repo_root, architecture)
    layout = load_layout_for_build(repo_root, build_subdir)
    probes = layout.get("execution", {}).get("memory_probes", [])
    layout["execution"]["memory_probes"] = [
        probe for probe in probes
        if probe.get("name") not in {"network_ready", "discovery_seen", "timesync_valid"}
    ]
    layout["execution"]["memory_probe_warmup_samples"] = min(
        19,
        max(3, int(layout["execution"].get("memory_probe_warmup_samples", 0))),
    )
    # Instruction tracing retains every executed PC and can consume gigabytes
    # while an isolated controller repeatedly retries CAN. Register and memory
    # probes still provide the required fault diagnostics for this soak.
    layout["execution"]["trace"] = False

    with tempfile.TemporaryDirectory(prefix="seds-firmware-profile-") as directory:
        write_container_layout(Path(directory), layout)
        command = [
            *docker_run_prefix(docker),
            "-v", f"{repo_root}:/firmware:ro",
            "-v", f"{directory}:/simulation:ro",
            image, "profile",
            "--layout", "/simulation/board.json",
            "--firmware-root", "/firmware",
            # Keep real instruction execution long enough for board startup.
            # Behavioral packet counts do not substitute for firmware runtime;
            # the separate linked ten-minute soak checks sustained operation.
            "--virtual-time-ms", str(max(1000, layout["execution"]["virtual_time_ms"])),
            "--sample-count", "20",
            "--traffic-iterations", "1000000",
        ]
        ui.say("run", " ".join(command))
        run_live(command, "allocator stress and firmware memory profile")


# An MCP3564R that never answers (MISO high from the first byte): the
# acquisition must report it (init status 3), keep retrying with backoff and
# keep the STM32 analog path running.
MCP_ABSENT_DROPPED_BOUNDS = (
    "loadcell_network_rows", "kg50_network_rows", "loadcell_nonzero_samples",
    "loadcell_raw_samples", "sd_raw_records_written",
    "daq_acq_ready_mask", "daq_init_attempts", "daq_init_status", "mcp3564r_init_status",
    "mcp3564r_last_status",
)


def configure_mcp_absent(layout: dict) -> dict:
    adc = [p for p in layout["peripherals"] if p.get("model") == "mcp3564r"]
    if len(adc) != 1:
        raise RuntimeError("The DAQ layout must model exactly one MCP3564R")
    adc[0]["disconnect_after"] = 0
    execution = layout["execution"]
    execution["virtual_time_ms"] = max(3000, int(execution.get("virtual_time_ms", 0)))
    execution["sample_count"] = max(10, int(execution.get("sample_count", 0)))
    # Bring-up starts after the factory boot; qualify the steady state.
    execution["memory_probe_warmup_samples"] = max(
        6, int(execution.get("memory_probe_warmup_samples", 0)))
    execution["trace"] = False
    probes = []
    for probe in execution["memory_probes"]:
        if probe.get("name") in MCP_ABSENT_DROPPED_BOUNDS:
            for key in ("minimum", "maximum", "minimum_interval_gain"):
                probe.pop(key, None)
        probes.append(probe)
    bounds = {
        # The analog path runs alone; the MCP3564R is reported and retried.
        "daq_acq_ready_mask": dict(minimum=1, maximum=1),
        "daq_init_attempts": dict(minimum=3),
        "daq_init_status": dict(minimum=4, maximum=4),
        "mcp3564r_init_status": dict(minimum=3, maximum=3),
        "mcp3564r_last_status": dict(minimum=0xFF, maximum=0xFF),
        "daq_samples": dict(minimum=3, minimum_interval_gain=1),
        "analog_reports": dict(minimum=1),
        "analog_power_enable_readback": dict(minimum=1, maximum=1),
    }
    named = {probe["name"]: probe for probe in probes}
    missing = sorted(set(bounds) - set(named))
    if missing:
        raise RuntimeError(f"MCP3564R absence stage is missing probes: {missing}")
    for name, bound in bounds.items():
        named[name].update(bound)
    execution["memory_probes"] = probes
    return layout


def run_mcp_absent_simulation(
    ui, repo_root: Path, architecture: str, build_subdir: str | None = None
) -> None:
    """MCP3564R absent: retried and reported, STM32 analog acquisition continues."""
    docker = require_docker()
    image = resolve_simulator_image(ui, docker, repo_root, architecture)
    layout = configure_mcp_absent(load_layout_for_build(repo_root, build_subdir))
    with tempfile.TemporaryDirectory(prefix="seds-firmware-mcp-absent-") as directory:
        write_container_layout(Path(directory), layout)
        command = [
            *docker_run_prefix(docker),
            "-v", f"{repo_root}:/firmware:ro",
            "-v", f"{directory}:/simulation:ro",
            image, "run",
            "--layout", "/simulation/board.json",
            "--firmware-root", "/firmware",
        ]
        ui.say("run", " ".join(command))
        run_live(command, "MCP3564R absence simulation")


def scope_daq_disconnected_publication_probes(
    layout: dict, repo_root: Path, build_subdir: str | None
) -> None:
    """Permit only bounded IO refusals during an explicitly missing CAN ACK.

    A disconnected transport cannot accept publications indefinitely. Preserve
    the healthy-link zero bounds in board.json; only this fault scenario may
    consume the scheduler's finite, non-retried publication opportunities.
    """
    if layout.get("name") != "DAQ-Board":
        return
    rate = None
    cache = repo_root / "build" / (build_subdir or "Release_Script") / "CMakeCache.txt"
    if cache.is_file():
        match = re.search(r"^DAQ_NETWORK_RATE_HZ:STRING=(\d+)$", cache.read_text(), re.MULTILINE)
        if match:
            rate = int(match.group(1))
    if rate is None:
        header = (repo_root / "Core/Inc/daq_network_config.h").read_text()
        match = re.search(r"^#define DAQ_NETWORK_RATE_HZ (\d+)U$", header, re.MULTILINE)
        if not match:
            raise RuntimeError("Cannot resolve the DAQ aggregate publication rate")
        rate = int(match.group(1))
    if not 1 <= rate <= 1000:
        raise RuntimeError("Invalid DAQ aggregate publication rate")
    duration = max(1000, layout["execution"]["virtual_time_ms"])
    # At most one initial scheduler credit plus the elapsed rate budget.
    opportunities = (duration * rate + 999) // 1000 + 1
    probes = {probe["name"]: probe for probe in layout["execution"]["memory_probes"]}
    required = ("publication_attempts", "publication_io_refusals", "publication_other_refusals",
                "sdk_shared_peak", "sdk_queue_budget", "sdk_snapshots", "sdk_snapshot_failures",
                "sdk_admission_drops")
    if any(name not in probes for name in required):
        raise RuntimeError("Missing DAQ disconnected-publication safety probes")
    for name in ("analog_report_failures", "network_publication_failures",
                 "kg50_network_failures", "loadcell_network_failures",
                 "publication_attempts", "publication_io_refusals"):
        if name in probes:
            probes[name]["maximum"] = opportunities
    # Unexpected SDK errors, allocator admission and invalid inputs are never
    # covered by the injected physical outage.
    for name in ("publication_other_refusals", "sdk_snapshot_failures", "sdk_admission_drops"):
        if probes[name].get("maximum") != 0:
            raise RuntimeError(f"DAQ fault probe {name} must retain its zero bound")


def run_unacknowledged_can_simulation(
    ui, repo_root: Path, architecture: str, build_subdir: str | None = None
) -> None:
    """Prove firmware remains alive when it is the only node on its CAN bus."""
    docker = require_docker()
    image = resolve_simulator_image(ui, docker, repo_root, architecture)
    layout = load_layout_for_build(repo_root, build_subdir)
    probes = layout.get("execution", {}).get("memory_probes", [])
    layout["execution"]["memory_probes"] = [
        probe for probe in probes
        if probe.get("name") not in {"network_ready", "discovery_seen", "timesync_valid"}
    ]
    # The first three samples cover reset and CAN error-counter propagation.
    # HAL completion semantics differ by STM32 family: some drivers report a
    # successful mailbox enqueue even when no peer ACKs it. Require continued
    # TX progress and fatal-fault counters instead of a family-specific error.
    layout["execution"]["memory_probe_warmup_samples"] = min(
        4,
        max(3, int(layout["execution"].get("memory_probe_warmup_samples", 0))),
    )
    # An isolated node retries quickly. Keep register and memory probes, but do
    # not retain an unbounded instruction trace in the simulator process.
    layout["execution"]["trace"] = False
    for probe in layout["execution"]["memory_probes"]:
        if probe.get("name") == "can_tx_expired":
            # Explicitly disconnected CAN may shed accepted work by deadline.
            # Keep queue bounds and fatal-fault checks; linked tests still
            # require zero expiration with a healthy physical path.
            probe.pop("maximum", None)
        if probe.get("name") == "fdcan_tx_fail":
            probe.pop("maximum", None)
            # STM32U5 reports a successful mailbox enqueue before an absent
            # acknowledger is reflected by hardware error state. Requiring a
            # driver failure here is therefore not portable across the three
            # supported STM32 families; continued TX progress plus the fatal
            # allocator/panic probes is the actual survival contract.
            probe.pop("minimum", None)
        if probe.get("name") == "fdcan_tx_ok":
            probe["minimum"] = 1

    scope_daq_disconnected_publication_probes(layout, repo_root, build_subdir)

    with tempfile.TemporaryDirectory(prefix="seds-firmware-isolated-can-") as directory:
        write_container_layout(Path(directory), layout)
        command = [
            *docker_run_prefix(docker),
            "-v", f"{repo_root}:/firmware:ro",
            "-v", f"{directory}:/simulation:ro",
            image, "profile",
            "--layout", "/simulation/board.json",
            "--firmware-root", "/firmware",
            "--can-unacknowledged",
            "--virtual-time-ms", str(max(1000, layout["execution"]["virtual_time_ms"])),
            # Progress assertions need two observations after startup warmup.
            "--sample-count", str(max(5, layout["execution"].get(
                "memory_probe_warmup_samples", 0) + 2)),
            "--traffic-iterations", "100000",
        ]
        ui.say("run", " ".join(command))
        run_live(command, "disconnected CAN survival simulation")


def run_network_qualification(ui, repo_root: Path, architecture: str,
                              build_subdir: str | None = None) -> None:
    """Require the ordinary healthy network before the separate DAQ outage."""
    run_network_simulation(ui, repo_root, architecture, build_subdir)
    command = [sys.executable, str(repo_root / "sim/run_daq_recovery.py"),
               "--repo-root", str(repo_root)]
    if build_subdir:
        command += ["--build-subdir", build_subdir]
    run_live(command, "DAQ CAN outage and recovery qualification")


def _network_peer(repo_root: Path) -> tuple[str, Path]:
    current = json.loads(
        (repo_root / "sim" / "board.json").read_text(encoding="utf-8")
    )["name"]
    # Exercise the link this board uses in the vehicle. Actuation telemetry
    # reaches GroundStation through Gateway, not through RFBoard directly.
    if current == "ActuationBoard":
        peer_name = "gateway-board26"
    else:
        peer_name = "PowerBoard26" if current == "RFBoard26" else "RFBoard26"
    configured = os.environ.get("SEDS_FIRMWARE_SIM_PEER_ROOT")
    if configured:
        peer_root = Path(configured).expanduser().resolve()
        if not (peer_root / "sim" / "board.json").is_file():
            raise RuntimeError(
                f"SEDS_FIRMWARE_SIM_PEER_ROOT is not a firmware repository: {peer_root}"
            )
        return peer_name, peer_root

    peer_root = repo_root / "build" / "sim-network-peer" / peer_name
    git = shutil.which("git")
    if git is None:
        raise RuntimeError("git is required to obtain the network-test peer firmware.")
    repository = (
        f"https://github.com/{FIRMWARE_ORGANIZATION}/{peer_name}.git"
    )
    if (peer_root / ".git").is_dir():
        subprocess.run(
            [git, "fetch", "origin", FIRMWARE_BRANCH], cwd=peer_root, check=True
        )
        subprocess.run(
            [git, "checkout", FIRMWARE_BRANCH], cwd=peer_root, check=True
        )
        subprocess.run(
            [git, "pull", "--ff-only", "origin", FIRMWARE_BRANCH],
            cwd=peer_root, check=True,
        )
    else:
        peer_root.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(
            [git, "clone", "--depth", "1", "--branch", FIRMWARE_BRANCH,
             repository, str(peer_root)],
            check=True,
        )
    return peer_name, peer_root


def network_sample_count(layouts: dict[str, dict], requested: int) -> int:
    """Keep two observations after every participating board's warm-up."""
    warmup = max((layout["execution"].get("memory_probe_warmup_samples", 0)
                  for layout in layouts.values()), default=0)
    return max(requested, warmup + 2)


def simulated_pico_uart_baud() -> int:
    try:
        baud = int(os.environ.get("SEDS_FIRMWARE_SIM_PICO_BAUD", "1000000"))
    except ValueError as error:
        raise RuntimeError("Simulator Pico UART baud must be an integer") from error
    if not 1200 <= baud <= 1000000:
        raise RuntimeError("Simulator Pico UART baud must be between 1200 and 1000000")
    return baud


# FlightComputer26 builds simulator (SEDS_FIRMWARE_SIM_TEST=1) images only
# into build/*-SimTest folders and refuses them anywhere else, so its network
# peer builds and boots from this folder; its build/Release never holds a
# simulator (throwaway-key) image.
FC_NETWORK_SIM_BUILD_SUBDIR = "Release-SimTest"


def network_firmware_build_command(root: Path, repository: str, release: bool) -> list[str]:
    command = [sys.executable, str(root / "build.py"), "build", "--release" if release else "--debug", "--image", "factory"]
    if repository == "FlightComputer26":
        command += ["--build-subdir", FC_NETWORK_SIM_BUILD_SUBDIR]
    if repository in {"gateway-board", "gateway-board26"}:
        # Qualification uses the deployed Pico1M pair, not the RFD radio baud.
        command += ["--pico-baud", str(simulated_pico_uart_baud())]
    return command


def scope_can_ack_fault_expiry(topology: dict, layouts: dict) -> None:
    """Keep zero expiry on connected intervals; account for injected ACK loss.

    Events run after N completed samples. Off after3/on after4 affects sample3;
    sample4 is the first recovery/drain observation. Every later interval must
    have zero new expiry, and each subsequent boot must start at zero.
    """
    events = topology.get("can_ack_events", [])
    if not events:
        return
    count = topology["sample_count"]
    faults = {}
    active = {}
    for event in sorted(events, key=lambda event: event["after_sample"]):
        key = (event["node"], event["peripheral"])
        sample = event["after_sample"]
        if not 0 < sample < count:
            raise ValueError("CAN ACK fault sample is outside the observed run")
        if not event["acknowledged"]:
            if key in active:
                raise ValueError("CAN ACK fault disabled twice without recovery")
            active[key] = sample
        else:
            start = active.pop(key, None)
            if start is None or start >= sample:
                raise ValueError("CAN ACK recovery has no preceding outage")
            faults.setdefault(key[0], set()).update(range(start, sample + 1))
    if active:
        raise ValueError("Linked CAN ACK fault must include recovery")
    # Validate every target before changing any layout or assertion.
    for node in faults:
        probes = layouts[node]["execution"]["memory_probes"]
        probe = next((p for p in probes if p["name"] == "can_tx_expired"), None)
        if probe is None:
            raise ValueError(f"CAN expiry probe missing on ACK-fault target {node}")
        if probe.get("maximum") != 0:
            raise ValueError("Linked CAN expiry probe must have its normal zero bound")
    assertions = topology.setdefault("assertions", [])
    for node, allowed in faults.items():
        probes = layouts[node]["execution"]["memory_probes"]
        next(p for p in probes if p["name"] == "can_tx_expired").pop("maximum")
        boots = {0, *(r["after_sample"] for r in topology.get("reboots", []) if r["node"] == node)}
        for sample in range(count):
            if sample in allowed:
                continue
            check = dict(name=f"{node} no CAN expiry outside injected ACK loss at sample {sample}",
                         node=node, probe="can_tx_expired")
            if sample in boots:
                check.update(sample=sample, maximum=0)
            else:
                check.update(from_sample=sample-1, to_sample=sample, maximum_gain=0)
            assertions.append(check)


def run_network_simulation(
    ui,
    repo_root: Path,
    architecture: str,
    build_subdir: str | None = None,
    *,
    ultra_soak: bool = False,
) -> None:
    """Boot all firmware plus the GroundStation26 host and prove end-to-end SEDSNet."""
    daq_observer = daq_loadcell_observer_config()
    docker = require_docker()
    image = resolve_simulator_image(ui, docker, repo_root, architecture)
    simulation_env = os.environ.copy()
    simulation_env["SEDS_FIRMWARE_SIM_TEST"] = "1"
    boards = [
        ("rf", "RFBoard26", "RFBoard26", 1, "fdcan2"),
        ("power", "PowerBoard26", "PowerBoard26", 2, "fdcan2"),
        ("flight", "FlightComputer26", "FlightComputer26", 4, "fdcan1"),
        ("gateway", "gateway-board26", "gateway_board", 8, "fdcan2"),
        ("actuator", "ActuatorBoard26", "ActuationBoard", 16, "fdcan2"),
        ("valve", "ValveBoard26", "Valve_Board26", 32, "fdcan2"),
        ("daq", "DAQ-Board", "DAQ-Board", 64, "fdcan1"),
    ]
    current_name = json.loads((repo_root / "sim" / "board.json").read_text(encoding="utf-8"))["name"]
    roots: dict[str, Path] = {}
    configured_suite_root = os.environ.get("SEDS_FIRMWARE_SIM_SUITE_ROOT")
    suite_root = (
        Path(configured_suite_root).expanduser().resolve()
        if configured_suite_root
        else repo_root / "build" / "sim-full-bay"
    )
    git = shutil.which("git")
    if git is None:
        raise RuntimeError("git is required to obtain the full-bay firmware repositories.")
    for node, repository, layout_name, _bit, _can in boards:
        if layout_name == current_name:
            root = repo_root
        else:
            root = suite_root / repository
            remote = f"https://github.com/{FIRMWARE_ORGANIZATION}/{repository}.git"
            if configured_suite_root:
                if not (root / ".git").is_dir():
                    raise RuntimeError(
                        "SEDS_FIRMWARE_SIM_SUITE_ROOT is missing firmware repository: "
                        f"{root}"
                    )
            elif (root / ".git").is_dir():
                subprocess.run([git, "fetch", "origin", FIRMWARE_BRANCH], cwd=root, check=True)
                subprocess.run([git, "checkout", FIRMWARE_BRANCH], cwd=root, check=True)
                subprocess.run([git, "pull", "--ff-only", "origin", FIRMWARE_BRANCH], cwd=root, check=True)
            else:
                root.parent.mkdir(parents=True, exist_ok=True)
                subprocess.run([git, "clone", "--depth", "1", "--branch", FIRMWARE_BRANCH, remote, str(root)], check=True)
        roots[node] = root
        # Every node, this board included, boots from its default Release_Script
        # artifacts (load_layout_for_build(root, None) below; the FC from
        # FC_NETWORK_SIM_BUILD_SUBDIR), so build Release
        # whatever the caller's build subdirectory is called. Debug G4 images add
        # the USB debug transport and are not what the network qualifies.
        command = network_firmware_build_command(root, repository, True)
        if os.environ.get("SEDS_FIRMWARE_SIM_SKIP_BUILD") != "1":
            ui.say("run", " ".join(command))
            subprocess.run(command, cwd=root, env=simulation_env, check=True)

    layouts: dict[str, dict] = {}
    for node, repository, _layout_name, _bit, _can in boards:
        layout = load_layout_for_build(
            roots[node], FC_NETWORK_SIM_BUILD_SUBDIR if repository == "FlightComputer26" else None
        )
        # The first observations cover reset and ThreadX startup. Network
        # assertions below still require the post-warmup values and traffic.
        layout["execution"]["memory_probe_warmup_samples"] = max(
            2, int(layout["execution"].get("memory_probe_warmup_samples", 0))
        )
        if node in {"rf", "power", "flight"}:
            # These counters intentionally restart at zero after the retained-
            # flash reboot. Their explicit bay assertions below use the run's
            # maximum to prove service happened before and after persistence.
            for probe in layout["execution"]["memory_probes"]:
                if probe["name"] in {
                    "can_rx_service_completions",
                    "telemetry_loop_completions",
                }:
                    probe.pop("minimum", None)
        layouts[node] = layout
    skip_reboots = os.environ.get("SEDS_FIRMWARE_SIM_SKIP_REBOOTS") == "1"
    perform_reboots = ultra_soak and not skip_reboots
    virtual_time_ms = (
        int(os.environ.get("SEDS_FIRMWARE_SIM_SOAK_MS", "600000"))
        if ultra_soak
        else int(os.environ.get("SEDS_FIRMWARE_SIM_NETWORK_TIME_MS", "16000"))
    )
    if ultra_soak and virtual_time_ms < 10000:
        raise RuntimeError("SEDS_FIRMWARE_SIM_SOAK_MS must be at least 10000")
    sample_count = (
        12
        if ultra_soak
        else int(os.environ.get("SEDS_FIRMWARE_SIM_NETWORK_SAMPLES", "6"))
    )
    sample_count = network_sample_count(layouts, sample_count)
    # Leave enough constrained-link time for discovery and the complete
    # managed-variable sequence before exercising retained-flash restart.
    # The ten-minute qualification still observes a full 200 seconds after
    # reboot, so post-restart stalls cannot hide behind pre-reboot traffic.
    reboot_after_sample = (sample_count * 2) // 3
    service_restart_after_sample = sample_count // 3
    soak_command_samples = [
        sample for sample in range(1, sample_count)
        # RF CAN acknowledgement is deliberately disabled after sample 3 and
        # restored after sample 4. Commands resume immediately on recovery.
        if sample != 3
    ]
    topology = {
        "name": "complete-seds-avionics-and-fill-network",
        # Synchronize within the CAN FIFO receive window at this bus rate.
        # A 1 ms quantum can deliver more than the three-slot hardware FIFO
        # holds before the receiving CPU advances. Preserve finite FIFO loss.
        "quantum_seconds": 0.0001,
        # The linked test proves connectivity; each board's separate profile
        # stage performs the long-duration allocator qualification.
        # The Pico-Fi/radio path deliberately models constrained serial links.
        # Leave enough virtual time for the open command and its status ACK to
        # traverse both directions across the constrained serial links.
        # Full autonomous-name discovery crosses CAN, RF, GroundStation,
        # Pico-Fi and CAN before validation controls are emitted. Keep a
        # distinct post-control window so those values are executed and
        # probed before the retained-flash reboot exercise begins.
        "virtual_time_ms": virtual_time_ms,
        "sample_count": sample_count,
        "enforce_end_drop": ultra_soak,
        # Reboot only after discovery and the complete 1-0-1 control sequence
        # have crossed the routed network. Renode retains physical flash
        # across this reset, matching a real power cycle while peers stay up.
        "reboots": [
            # A service-only restart must recover while every board stays up.
            # Restarting peers together can conceal missing topology baselines.
            {"node": "groundstation", "after_sample": service_restart_after_sample},
            {"node": "rf", "after_sample": reboot_after_sample},
            {"node": "power", "after_sample": reboot_after_sample},
            {"node": "flight", "after_sample": reboot_after_sample},
            {"node": "groundstation", "after_sample": reboot_after_sample},
        ] if perform_reboots else [],
        "can_ack_events": (
            [
                {"node": "rf", "peripheral": "fdcan2", "after_sample": 3,
                 "acknowledged": False},
                {"node": "rf", "peripheral": "fdcan2", "after_sample": 4,
                 "acknowledged": True},
            ]
            if ultra_soak
            else []
        ),
        "nodes": [
            {"name": node, "layout": f"/simulation/{node}.json", "firmware_root": f"/nodes/{node}"}
            for node, *_ in boards
        ],
        "host_nodes": [
            {
                "name": "groundstation",
                "binary": "/usr/local/bin/groundstation_backend",
                "cwd": "/opt/groundstation/backend",
                "env": {
                    **daq_observer["environment"],
                    "GS_DEBUG_PRINTS": "0",
                    "GS_RADIO_DIAGNOSTICS": "1",
                    "RUST_LOG": "info",
                    "GS_SIMULATED_SERIAL_PTY": "1",
                    "GS_BIND_ADDRESS": "127.0.0.1:0",
                    "GS_COMMS_LINK_CONFIG": "/simulation/comms-v2.json",
                    "GS_LAYOUT_PATH": "/opt/groundstation/backend/layout/layout_hitl.json",
                    "GS_AV_BAY_UNDERGLOW_DEFAULT": "1",
                    "GS_FLIGHT_STATE_DEFAULT": "1",
                    "GS_SIM_UNDERGLOW_SEQUENCE": "1,0,1",
                    "GS_SIM_FLIGHT_BUZZER_SEQUENCE": "1,0,1",
                    "GS_SIM_VALIDATE_VALVE_ROUNDTRIP": "1",
                    "GS_SIM_VALIDATE_FLIGHT_COMMAND": "1",
                    "GS_SIM_VALIDATE_TELEMETRY_RETURN": "1",
                    "GS_SIM_VALIDATE_VALVE_POWER": "1",
                    # During the optional ten-minute soak, issue one routed
                    # Valve command after every completed sample. The next
                    # sample must observe both board execution and the ACK at
                    # GroundStation, including the final 9:10-10:00 window.
                    "GS_SIM_VALIDATE_SOAK_COMMANDS": "1" if ultra_soak else "0",
                    "GS_SIM_SOAK_COMMAND_SAMPLES": ",".join(
                        str(sample) for sample in soak_command_samples
                    ),
                    # The simulator divides GroundStation router time by eight
                    # to match seven synchronized Renode machines. Keep the
                    # resulting wire heartbeat safely below Valve's 5 s
                    # virtual watchdog deadline.
                    "GS_HEARTBEAT_INTERVAL_MS": "1000",
                    "GS_SIM_ROUTER_TIME_DIVISOR": "8",
                    # Match the simulated RF GNSS source in SedsSpiSensors.
                    "GS_SIM_NETWORK_EPOCH_MS": "1767225600000",
                    "GS_SIM_COMPACT_INITIAL_DISCOVERY": "0",
                    "GS_SIM_EXPECT_DISCOVERY_NODES": "RF,PB,FC,GB,AB,VB,DAQ",
                    # Hold each state long enough for delivery and persistence.
                    # Unsynchronized firmware retries at 500 ms without blocking
                    # its router loop; seven emulated MCUs advance slowly.
                    "GS_SIM_CONTROL_STEP_MS": "250",
                    "GS_SIM_VALVE_ROUTE_SETTLE_MS": "3000",
                    # Bounds are measured using GroundStation's simulator-
                    # normalized router clock, not slow host wall time.
                    "GS_SIM_DISCOVERY_MAX_LATENCY_MS": "10000",
                    "GS_SIM_MANAGED_VARIABLE_MAX_LATENCY_MS": "500",
                    "GS_SIM_VALVE_ACK_MAX_LATENCY_MS": "2500",
                    "GS_SIM_FLIGHT_STATE_SEQUENCE": "1,0,1"
                },
                "serial_links": [
                    {"link": "rocket_radio", "env": "GS_AV_BAY_SERIAL_PORT"},
                    simulated_fill_link()
                ]
            }
        ],
        "links": [
            {"name": "avionics_can", "kind": "can", "transport_path": ["RFBoard", "PowerBoard", "FlightComputer"],
             "endpoints": [{"node": node, "peripheral": can, "tx_probe": "fdcan_tx_ok", "rx_probe": "fdcan_rx"} for node, _repo, _name, _bit, can in boards[:3]]},
            {"name": "rocket_radio", "kind": "radio",
             "transport_path": ["RF RFD900x radio", "GroundStation26 host binary"],
             "endpoints": [
                 {"node": "rf", "peripheral": "usart1", "tx_probe": "radio_tx_frames", "rx_probe": "radio_rx_frames"},
                 {"node": "groundstation", "peripheral": "av_bay"}]},
            {"name": "fill_pico", "kind": "pico_fi", "baud_rate": simulated_pico_uart_baud(),
             "transport_path": ["GroundStation26 host binary", "Pico-Fi pair", "Gateway USART2"],
             "endpoints": [
                 {"node": "groundstation", "peripheral": "fill_box"},
                 {"node": "gateway", "peripheral": "usart2", "tx_probe": "uart_tx_frames", "rx_probe": "uart_rx_frames"}]},
            {"name": "fill_can", "kind": "can", "transport_path": ["Gateway", "Actuator", "Valve", "DAQ"],
             "endpoints": [{"node": node, "peripheral": can, "tx_probe": "fdcan_tx_ok", "rx_probe": "fdcan_rx"} for node, _repo, _name, _bit, can in boards[3:]]},
        ],
        # A routed network is not a flat broadcast domain. Require every peer
        # on each local CAN segment plus traffic in both directions across the
        # RF/GroundStation/Pico-Fi/Gateway route.
        "assertions": [
            {"name": "Gateway received GroundStation valve command", "node": "gateway", "probe": "uart_valve_command_count", "minimum": 1},
            {"name": "Gateway routed valve command onto CAN", "node": "gateway", "probe": "can_valve_command_tx_count", "minimum": 1},
            {"name": "GroundStation valve command reached board", "node": "valve", "probe": "valve_commands_received", "minimum": 1},
            {"name": "Valve executed GroundStation command", "node": "valve", "probe": "valve_commands_executed", "minimum": 1},
            {"name": "Valve applied pilot-open command", "node": "valve", "probe": "pilot_valve_state", "minimum": 1},
            {"name": "Valve produced status ACK", "node": "valve", "probe": "umbilical_status_ok", "minimum": 1},
            {"name": "Gateway received status ACK over CAN", "node": "gateway", "probe": "can_umbilical_status_count", "minimum": 1},
            {"name": "Gateway received pilot-open status", "node": "gateway", "probe": "gateway_pilot_open_status", "minimum": 1},
            {"name": "Gateway routed status ACK toward GroundStation", "node": "gateway", "probe": "uart_umbilical_status_tx_count", "minimum": 1},
            {"name": "Gateway transmitted status ACK on Pico-Fi UART", "node": "gateway", "probe": "uart_umbilical_status_count", "minimum": 1},
            {"name": "rf applied the 1-0-1 GroundStation underglow sequence", "node": "rf", "probe": "underglow_updates", "minimum": 3},
            {"name": "power applied the 1-0-1 GroundStation underglow sequence", "node": "power", "probe": "underglow_updates", "minimum": 3},
            {"name": "flight applied the 1-0-1 GroundStation underglow sequence", "node": "flight", "probe": "underglow_updates", "minimum": 3},
            {"name": "rf persisted the final underglow state", "node": "rf", "probe": "underglow_persist_writes", "minimum": 1},
            {"name": "power persisted the final underglow state", "node": "power", "probe": "underglow_persist_writes", "minimum": 1},
            # The Flight Computer writes a cosmetic setting to flash only once it
            # has held for 30 s (FlightComputer26 av_bay_underglow.c and
            # flight_buzzer.c, *_PERSIST_SETTLE_MS), longer than this stage's
            # default window after the last round; only the soak observes it.
            *([{"name": "flight persisted the final underglow state", "node": "flight", "probe": "underglow_persist_writes", "minimum": 1}]
              if ultra_soak else []),
            {"name": "rf restored underglow from retained flash after reset", "node": "rf", "probe": "underglow_persist_restores", "minimum": 1},
            {"name": "power restored underglow from retained flash after reset", "node": "power", "probe": "underglow_persist_restores", "minimum": 1},
            {"name": "flight restored underglow from retained flash after reset", "node": "flight", "probe": "underglow_persist_restores", "minimum": 1},
            {"name": "rf persistence remained healthy", "node": "rf", "probe": "underglow_persist_errors", "maximum": 0},
            {"name": "power persistence remained healthy", "node": "power", "probe": "underglow_persist_errors", "maximum": 0},
            {"name": "flight persistence remained healthy", "node": "flight", "probe": "underglow_persist_errors", "maximum": 0},
            {"name": "flight applied GroundStation buzzer variable", "node": "flight", "probe": "flight_buzzer_updates", "minimum": 3},
            *([{"name": "flight persisted the final buzzer state", "node": "flight", "probe": "flight_buzzer_persist_writes", "minimum": 1}]
              if ultra_soak else []),
            {"name": "flight restored buzzer state from retained flash after reset", "node": "flight", "probe": "flight_buzzer_persist_restores", "minimum": 1},
            {"name": "flight buzzer persistence remained healthy", "node": "flight", "probe": "flight_buzzer_persist_errors", "maximum": 0},
            {"name": "flight restored buzzer before network resync", "node": "flight", "probe": "flight_buzzer_boot_restore_valid", "minimum": 1, "maximum": 1},
            {"name": "flight restored enabled buzzer before network resync", "node": "flight", "probe": "flight_buzzer_boot_restored_value", "minimum": 1, "maximum": 1},
            {"name": "flight buzzer finished enabled", "node": "flight", "probe": "flight_buzzer_enabled", "minimum": 1},
            {"name": "flight performed the configured startup buzz", "node": "flight", "probe": "flight_buzzer_startup_buzzes", "minimum": 1},
            {"name": "flight stopped the startup buzz after its deadline", "node": "flight", "probe": "flight_buzzer_startup_completions", "minimum": 1},
            {"name": "Flight Computer received a routed command", "node": "flight", "probe": "network_flight_commands_received", "minimum": 1},
            {"name": "Flight Computer accepted the routed command", "node": "flight", "probe": "network_flight_commands_accepted", "minimum": 1},
            {"name": "Flight Computer recovery task dequeued commands", "node": "flight", "probe": "recovery_commands_dequeued", "minimum": 1},
            {"name": "Flight Computer recovery task executed the routed command", "node": "flight", "probe": "network_flight_commands_processed", "minimum": 1},
            {"name": "Flight Computer received the expected command id (GS FcSdRetry, byte 33)", "node": "flight", "probe": "last_network_flight_command_id", "minimum": 33, "maximum": 33},
            *(
                [
                    {
                        "name": f"{node} CAN transmit resumed after retained-flash reboot",
                        "node": node,
                        "probe": "fdcan_tx_ok",
                        "minimum_gain": 1,
                        "from_sample": reboot_after_sample,
                        "to_sample": sample_count - 1,
                    }
                    for node in ("rf", "power", "flight")
                ]
                if perform_reboots
                else []
            ),
            {"name": "rf underglow is enabled", "node": "rf", "probe": "underglow_enabled", "minimum": 1},
            {"name": "power underglow is enabled", "node": "power", "probe": "underglow_enabled", "minimum": 1},
            {"name": "flight underglow is enabled", "node": "flight", "probe": "underglow_enabled", "minimum": 1},
            {"name": "power restored underglow before network resync", "node": "power", "probe": "underglow_boot_restore_valid", "minimum": 1},
            {"name": "power restored the enabled value before network resync", "node": "power", "probe": "underglow_boot_restored_value", "minimum": 1, "maximum": 1},
            {"name": "flight restored underglow before network resync", "node": "flight", "probe": "underglow_boot_restore_valid", "minimum": 1},
            {"name": "flight restored the enabled value before network resync", "node": "flight", "probe": "underglow_boot_restored_value", "minimum": 1, "maximum": 1},
            {"name": "RF maintained valid source time", "node": "rf", "probe": "timesync_valid", "minimum": 1},
            {"name": "Power synchronized network time", "node": "power", "probe": "timesync_valid", "minimum": 1},
            {"name": "Flight synchronized network time", "node": "flight", "probe": "timesync_valid", "minimum": 1},
            *[
                {"name": f"{node} received GroundStation flight state", "node": node,
                 "probe": "flight_state_updates", "minimum": 1}
                for node, *_ in boards
            ],
            *[
                {"name": f"{node} converged on GroundStation flight state", "node": node,
                 "probe": "flight_state_cache", "minimum": 1, "maximum": 1}
                for node, *_ in boards
            ],
            *[
                {"name": f"{node} restored flight state from retained flash after reset", "node": node,
                 "probe": "flight_state_restores", "minimum": 1}
                for node in ("rf", "power", "flight")
            ],
            *(
                [
                    {
                        "name": f"{node} CAN transmit still advances late in ten-minute soak",
                        "node": node,
                        "probe": "fdcan_tx_ok",
                        "minimum_gain": 1,
                        "from_sample": sample_count - 3,
                        "to_sample": sample_count - 1,
                    }
                    for node, *_ in boards
                ]
                + [
                    {
                        "name": f"{node} CAN receive still advances late in ten-minute soak",
                        "node": node,
                        "probe": "fdcan_rx",
                        "minimum_gain": 1,
                        "from_sample": sample_count - 3,
                        "to_sample": sample_count - 1,
                    }
                    for node, *_ in boards
                ]
                + [
                    {
                        "name": f"Valve command path remained alive during soak interval {sample + 1}",
                        "node": "valve",
                        "probe": "valve_commands_executed",
                        "minimum_gain": 1,
                        "from_sample": sample,
                        "to_sample": sample + 1,
                    }
                    for sample in (value - 1 for value in soak_command_samples)
                ]
                if ultra_soak
                else []
            ),
        ],
        "host_log_assertions": [
            {"name": "GroundStation preference survives discovery and process restart",
             "node": "groundstation",
             "contains": "full-bay preferred discovery master GS verified after named discovery",
             "minimum_occurrences": 3 if perform_reboots else 1},
            {"name": "GroundStation discovered every board by autonomous name",
             "node": "groundstation",
             "contains": "AB,DAQ,FC,GB,PB,RF,VB",
             "minimum_occurrences": 3 if perform_reboots else 1},
            {"name": "GroundStation attributed traffic to every board identity",
             "node": "groundstation",
             "contains": "full-bay per-board traffic attribution ready:",
             "minimum_occurrences": 3 if perform_reboots else 1},
            {"name": "GroundStation network graph labelled every board with its own traffic",
             "node": "groundstation",
             "contains": "full-bay network graph attribution ready:",
             "minimum_occurrences": 3 if perform_reboots else 1},
            {"name": "Valve acknowledgement completed the routed return path",
             "node": "groundstation",
             "contains": "full-bay valve ACK reached GroundStation"},
            *(
                [{"name": "Every ten-minute soak command returned an acknowledgement",
                  "node": "groundstation",
                  "contains": "full-bay soak valve command acknowledged",
                  "minimum_occurrences": 2 * len(soak_command_samples)},
                 *[{"name": f"{board} fresh response in soak round {index + 1}",
                    "node": "groundstation",
                    "contains": (
                        f"full-bay soak valve command acknowledged: board={board}, "
                        f"state={str(index % 2 != 0).lower()}, "
                        f"round {index + 1}/{len(soak_command_samples)}, sample {sample},"),
                    "minimum_occurrences": 1}
                   for board in ("VB", "AB")
                   for index, sample in enumerate(soak_command_samples)]]
                if ultra_soak
                else []
            ),
            {"name": "Discovery completed within its latency bound",
             "node": "groundstation",
             "contains": "full-bay discovery latency within bound"},
            {"name": "Managed variables completed within their latency bound",
             "node": "groundstation",
             "contains": "full-bay managed-variable latency within bound", "minimum_occurrences": 3},
            *[
                {"name": f"No managed-variable delivery failure: {marker}",
                 "node": "groundstation", "contains": marker, "minimum_occurrences": 0, "maximum_occurrences": 0}
                for marker in [
                    "full-bay reliable delivery missed latency deadline",
                    "full-bay reliable delivery exceeded latency bound",
                    "full-bay reliable delivery timed out",
                ]
            ],
            {"name": "Valve command acknowledgement met its latency bound",
             "node": "groundstation",
             "contains": "full-bay valve ACK latency within bound"},
            {"name": "GroundStation routed a Flight Computer command",
             "node": "groundstation",
             "contains": "full-bay Flight Computer command queued: 33"},
            {"name": "RF GPS telemetry completed the return path",
             "node": "groundstation",
             "contains": "full-bay RF GPS 1 Hz stream reached GroundStation"},
            {"name": "Flight sensor telemetry completed the return path",
             "node": "groundstation",
             "contains": "full-bay Flight sensor 5 Hz stream reached GroundStation"},
            {"name": "Flight barometer completed the 5 Hz return path",
             "node": "groundstation",
             "contains": "full-bay Flight barometer 5 Hz stream reached GroundStation"},
            # Power reports every 5 s; two reports a cadence apart do not
            # reliably reach the station inside the short window, so the
            # cadence is checked by the soak (as RFBoard26 does).
            {"name": (
                 "Power telemetry maintained its five-second cadence"
                 if ultra_soak
                 else "Power telemetry completed the return path"
             ),
             "node": "groundstation",
             "contains": (
                 "full-bay Power 5-second stream reached GroundStation"
                 if ultra_soak
                 else "full-bay Power telemetry reached GroundStation"
             )},
            {"name":"Valve battery reports remain fresh", "node":"groundstation",
             "contains":"full-bay Valve battery 1 Hz stream reached GroundStation"},
            {"name":"Valve current reports remain fresh", "node":"groundstation",
             "contains":"full-bay Valve current 1 Hz stream reached GroundStation"},
            {"name":"No valve power telemetry stale gaps", "node":"groundstation",
             "contains":"full-bay Valve power telemetry stale", "minimum_occurrences":0, "maximum_occurrences":0},
            *[
                {"name": f"GroundStation observed {node} fill-system telemetry",
                 "node": "groundstation",
                 "contains": f"full-bay fill telemetry reached GroundStation from {node}"}
                for node in ("GB", "AB", "VB", "DAQ")
            ],
            daq_observer["assertion"],
        ],
    }

    scope_can_ack_fault_expiry(topology, layouts)

    if not perform_reboots:
        # The 16-second gate covers boot and connected routing. Retained-flash
        # restart belongs to the representative 600-second soak, which leaves
        # a full 200 seconds to prove post-reboot recovery.
        topology["assertions"] = [
            assertion for assertion in topology["assertions"]
            if "restored" not in assertion["name"].lower()
            and "startup buzz" not in assertion["name"].lower()
        ]

    with tempfile.TemporaryDirectory(prefix="seds-firmware-network-") as directory:
        root = Path(directory)
        root.chmod(0o755)
        write_network_comms_config(root)
        for node, layout in layouts.items():
            path = root / f"{node}.json"
            path.write_text(json.dumps(layout, indent=2), encoding="utf-8")
            path.chmod(0o644)
        (root / "topology.json").write_text(
            json.dumps(topology, indent=2), encoding="utf-8"
        )
        (root / "topology.json").chmod(0o644)
        command = [
            *docker_run_prefix(docker)
        ]
        for node, path in roots.items():
            command += ["-v", f"{path}:/nodes/{node}:ro"]
        command += ["-v", f"{directory}:/simulation:ro", image, "bay", "--topology", "/simulation/topology.json"]
        ui.say("run", " ".join(command))
        description = (
            "ten-minute seven-board network soak"
            if ultra_soak
            else "complete seven-board plus GroundStation network simulation"
        )
        run_live(command, description)
