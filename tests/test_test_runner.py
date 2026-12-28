import contextlib
import io
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import build


class TestRunnerReportingTests(unittest.TestCase):
    def test_success_summary_is_explicit(self):
        ui = mock.Mock()
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            build._print_test_summary(
                ui,
                [
                    ("Host and Python unit tests", "PASS"),
                    ("GoogleTest unit tests", "PASS"),
                ],
            )

        self.assertIn("Firmware test summary", output.getvalue())
        self.assertIn("GoogleTest unit tests", output.getvalue())
        ui.say.assert_called_once_with("ok", "All 2 test stages passed.")

    def test_failed_stage_has_actionable_help_and_non_success_result(self):
        ui = mock.Mock()
        results = []
        output = io.StringIO()

        def fail():
            raise RuntimeError("compiler rejected test source")

        with contextlib.redirect_stdout(output):
            with self.assertRaises(build.FriendlyError) as raised:
                build._run_test_stage(
                    ui, results, "GoogleTest unit tests", fail
                )

        self.assertEqual(results, [("GoogleTest unit tests", "FAIL")])
        self.assertIn("Possible solutions", str(raised.exception))
        self.assertIn("C++17 compiler", str(raised.exception))
        self.assertIn("FAIL", output.getvalue())

    def test_ctest_zero_test_guard_is_enabled(self):
        source = Path(build.__file__).read_text(encoding="utf-8")
        self.assertIn("--no-tests=error", source)




class DaqObserverCadenceTests(unittest.TestCase):
    def test_current_and_legacy_observer_environment_matches_log_assertion(self):
        from sim import run_full
        with mock.patch.dict(run_full.os.environ, {}, clear=True):
            current = run_full.daq_loadcell_observer_config()
        self.assertEqual(current["environment"], {"GS_SIM_DAQ_LOADCELL_HZ": "40"})
        self.assertIn("40 Hz", current["assertion"]["name"])
        self.assertEqual(current["assertion"]["contains"],
                         "full-bay DAQ raw loadcell 40 Hz stream reached GroundStation")
        for rate in (1, 250, 1000):
            with self.subTest(rate=rate), mock.patch.dict(
                run_full.os.environ, {"SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ": str(rate)}, clear=True
            ):
                legacy = run_full.daq_loadcell_observer_config()
                self.assertEqual(legacy["environment"], {"GS_SIM_DAQ_LOADCELL_HZ": str(rate)})
                self.assertIn(f"{rate} Hz", legacy["assertion"]["name"])
                self.assertIn(f"{rate} Hz", legacy["assertion"]["contains"])
                self.assertEqual(legacy["assertion"]["node"], "groundstation")

    def test_invalid_rate_fails_before_docker_readiness_or_network_work(self):
        from sim import run_full
        for value in ("", "0", "-1", "1001", "40.0", "nan", "inf", "bad"):
            with self.subTest(value=value), mock.patch.dict(
                run_full.os.environ, {"SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ": value}, clear=True
            ), mock.patch.object(run_full.shutil, "which") as which, mock.patch.object(
                run_full.subprocess, "run"
            ) as execute:
                with self.assertRaisesRegex(RuntimeError, "SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ"):
                    run_full.require_docker()
                which.assert_not_called()
                execute.assert_not_called()
                with mock.patch.object(run_full, "require_docker") as ready:
                    with self.assertRaisesRegex(RuntimeError, "SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ"):
                        run_full.run_network_simulation(mock.Mock(), Path("/board"), "stm32g4")
                    ready.assert_not_called()


class NetworkSimulationBuildTypeTests(unittest.TestCase):
    def test_network_nodes_build_release_whatever_the_build_subdirectory(self):
        # Every node boots from its default Release_Script artifacts, so a
        # test run with a custom --build-subdir must still build Release.
        from sim import run_full

        class StopAfterBuilds(Exception):
            pass

        commands = []

        def record(command, *args, **kwargs):
            commands.append([str(part) for part in command])
            return mock.Mock(returncode=0)

        repositories = ["RFBoard26", "PowerBoard26", "FlightComputer26",
                        "gateway-board26", "ActuatorBoard26", "ValveBoard26",
                        "DAQ-Board"]
        repo_root = Path(run_full.__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as suite:
            for repository in repositories:
                (Path(suite) / repository / ".git").mkdir(parents=True)
            with mock.patch.dict(os.environ, {"SEDS_FIRMWARE_SIM_SUITE_ROOT": suite}), \
                    mock.patch.object(run_full, "require_docker", return_value="docker"), \
                    mock.patch.object(run_full, "resolve_simulator_image", return_value="image"), \
                    mock.patch.object(run_full.subprocess, "run", side_effect=record), \
                    mock.patch.object(run_full, "load_layout_for_build", side_effect=StopAfterBuilds):
                os.environ.pop("SEDS_FIRMWARE_SIM_SKIP_BUILD", None)
                with self.assertRaises(StopAfterBuilds):
                    run_full.run_network_simulation(mock.Mock(), repo_root, "stm32g4", "t_main")
        builds = [command for command in commands if command and command[0] == sys.executable]
        self.assertEqual(len(builds), len(repositories))
        for command in builds:
            with self.subTest(command=command):
                self.assertTrue({"--release", "release"} & set(command))
                self.assertFalse({"--debug", "debug"} & set(command))


class FlightComputerSimPeerTests(unittest.TestCase):
    """FlightComputer26 builds simulator (SEDS_FIRMWARE_SIM_TEST=1) images only
    into build/*-SimTest and refuses them anywhere else, so its network peer
    builds and boots from that folder, never build/Release."""

    def test_fc_peer_builds_into_its_sim_test_folder(self):
        from sim import run_full

        self.assertEqual(run_full.FC_NETWORK_SIM_BUILD_SUBDIR, "Release-SimTest")
        command = run_full.network_firmware_build_command(Path("/peer"), "FlightComputer26", True)
        self.assertEqual(command[command.index("--build-subdir") + 1], "Release-SimTest")
        self.assertEqual(command[command.index("--image") + 1], "factory")
        self.assertIn("--release", command)
        other = run_full.network_firmware_build_command(Path("/peer"), "ValveBoard26", True)
        self.assertNotIn("--build-subdir", other)

    def test_fc_peer_layout_comes_from_its_sim_test_folder(self):
        from sim import run_full

        class Stop(Exception):
            pass

        loaded = []

        def layout(root, build_subdir):
            loaded.append((Path(root).name, build_subdir))
            if Path(root).name == "FlightComputer26":
                raise Stop
            return {"execution": {"memory_probe_warmup_samples": 0, "memory_probes": []}}

        repositories = ["RFBoard26", "PowerBoard26", "FlightComputer26",
                        "gateway-board26", "ActuatorBoard26", "ValveBoard26",
                        "DAQ-Board"]
        repo_root = Path(run_full.__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as suite:
            for repository in repositories:
                (Path(suite) / repository / ".git").mkdir(parents=True)
            with mock.patch.dict(os.environ, {"SEDS_FIRMWARE_SIM_SUITE_ROOT": suite,
                                              "SEDS_FIRMWARE_SIM_SKIP_BUILD": "1"}), \
                    mock.patch.object(run_full, "require_docker", return_value="docker"), \
                    mock.patch.object(run_full, "resolve_simulator_image", return_value="image"), \
                    mock.patch.object(run_full.subprocess, "run", return_value=mock.Mock(returncode=0)), \
                    mock.patch.object(run_full, "load_layout_for_build", side_effect=layout):
                with self.assertRaises(Stop):
                    run_full.run_network_simulation(mock.Mock(), repo_root, "stm32g4", "t_main")
        self.assertEqual(loaded[-1], ("FlightComputer26", "Release-SimTest"))
        self.assertTrue(all(subdir is None for name, subdir in loaded[:-1]))


if __name__ == "__main__":
    unittest.main()
