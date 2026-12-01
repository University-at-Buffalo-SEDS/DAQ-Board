"""LaunchCore 3.0 security model: signing plan, signing step, team key and the
flash layout every file must agree on."""
import argparse
import hashlib
import json
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cmake"))

import build  # noqa: E402
import launchcore_signing  # noqa: E402

TEAM_KEY_ID = 0x8C831A93
TEAM_FINGERPRINT = "SHA256:931a838c8477e3bccb9dcf49d8ff39c3"


def config_values() -> dict[str, int]:
    text = (ROOT / "Bootloader/board_config.h").read_text(encoding="utf-8")
    values = {}
    for name, expr in re.findall(r"(?m)^#define\s+(\w+)\s+(.+?)\s*$", text):
        expr = re.sub(r"(?<=[0-9A-Fa-f])[uU]\b", "", expr)
        if re.fullmatch(r"[0-9xXa-fA-F()*+ ]+", expr):
            values[name] = int(eval(expr, {"__builtins__": {}}))  # noqa: S307 (digits only)
    return values


def macro(values: dict[str, int], suffix: str) -> int:
    matches = [value for name, value in values.items() if name.endswith(suffix)]
    if len(matches) != 1:
        raise AssertionError(f"expected one macro ending in {suffix}, found {len(matches)}")
    return matches[0]


class TeamKey(unittest.TestCase):
    def test_bootloader_trusts_the_team_public_key(self):
        text = (ROOT / "keys/seds-signing.pub").read_text(encoding="utf-8")
        key_line = [line for line in text.splitlines() if line.startswith("ed25519:")]
        self.assertEqual(len(key_line), 1)
        key = bytes.fromhex(key_line[0].split(":", 1)[1])
        digest = hashlib.sha256(key).digest()
        self.assertEqual(int.from_bytes(digest[:4], "little"), TEAM_KEY_ID)
        self.assertIn(f"key id: 0x{TEAM_KEY_ID:08x}", text)
        self.assertIn(TEAM_FINGERPRINT, text)
        cmake_files = [ROOT / "CMakeLists.txt", *sorted((ROOT / "cmake").glob("*.cmake"))]
        self.assertTrue(any('"${CMAKE_SOURCE_DIR}/keys/seds-signing.pub" CACHE STRING' in path.read_text(encoding="utf-8")
                            for path in cmake_files))

    def test_no_private_key_material_in_the_repository(self):
        self.assertFalse(list(ROOT.glob("keys/*.lckey")))
        self.assertFalse(list(ROOT.glob("keys/*.key")))


class SigningPlan(unittest.TestCase):
    def args(self, *argv: str) -> argparse.Namespace:
        return build.make_parser().parse_args(["build", "--release", *argv])

    def test_default_is_a_signed_flight_build(self):
        plan = launchcore_signing.plan_from_args(self.args(), env={})
        self.assertEqual(plan.mode, "team")
        self.assertIn("-DLAUNCHCORE_SIGNING=ON", plan.cmake_args(ROOT))
        self.assertIn("-DLAUNCHCORE_SIGNING_TEST_KEY=OFF", plan.cmake_args(ROOT))
        self.assertIn(f"-DLAUNCHCORE_SIGNING_PUBLIC_KEYS={ROOT / 'keys/seds-signing.pub'}",
                      plan.cmake_args(ROOT))

    def test_no_sign_builds_a_bench_bootloader(self):
        plan = launchcore_signing.plan_from_args(self.args("--no-sign"), env={})
        self.assertEqual(plan.mode, "none")
        self.assertFalse(plan.signs)
        self.assertIn("-DLAUNCHCORE_SIGNING=OFF", plan.cmake_args(ROOT))

    def test_simulator_builds_use_a_throwaway_key(self):
        plan = launchcore_signing.plan_from_args(self.args(), env={"SEDS_FIRMWARE_SIM_TEST": "1"})
        self.assertEqual(plan.mode, "test")
        self.assertIn("-DLAUNCHCORE_SIGNING_TEST_KEY=ON", plan.cmake_args(ROOT))
        explicit = launchcore_signing.plan_from_args(
            self.args("--key-file", "team.lckey"), env={"SEDS_FIRMWARE_SIM_TEST": "1"})
        self.assertEqual(explicit.mode, "team")

    def test_no_sign_refuses_key_options(self):
        with self.assertRaises(ValueError):
            launchcore_signing.plan_from_args(self.args("--no-sign", "--key-file", "k.lckey"), env={})

    def test_passphrase_sources_reach_the_signing_tool(self):
        parsed = launchcore_signing.plan_from_args(
            self.args("--key-file", "k.lckey", "--passphrase-fd", "7", "--no-keyring"), env={})
        self.assertEqual((parsed.mode, parsed.passphrase_fd, parsed.no_keyring), ("team", 7, True))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            key = root / "k.lckey"
            key.write_text("{}")
            plan = launchcore_signing.SigningPlan("team", key_file=key, passphrase_fd=7, no_keyring=True)
            image = root / "app.img"
            image.write_bytes(b"image")
            calls = []
            verified = iter([False, True])
            with mock.patch.object(launchcore_signing, "_sign_tool", return_value=root / "sign.py"), \
                 mock.patch.object(launchcore_signing, "verify_image", side_effect=lambda *a: next(verified)), \
                 mock.patch.object(launchcore_signing.subprocess, "run",
                                   side_effect=lambda cmd, **kw: calls.append((cmd, kw))):
                changed = launchcore_signing.sign_image(lambda *_: None, plan, ROOT, root, root, image)
        self.assertTrue(changed)
        command, options = calls[0]
        self.assertEqual(command[2:5], ["image", "--key-file", str(key)])
        self.assertIn("--passphrase-fd", command)
        self.assertIn("--no-keyring", command)
        self.assertEqual(options["pass_fds"], (7,))

    def test_signed_factory_image_is_rebuilt_from_the_signed_package(self):
        if not hasattr(build, "BuildConfig"):  # FlightComputer26's build.py
            with tempfile.TemporaryDirectory() as directory:
                build_dir = Path(directory)

                def fake_build(selected, _target):
                    (selected / f"{build.FIRMWARE_NAME}.factory.bin").write_bytes(b"factory")

                with mock.patch.object(build, "build", side_effect=fake_build) as built, \
                     mock.patch.object(build, "sign_application_image", return_value=True) as sign:
                    path, _ = build.select_artifact(build_dir, "factory", {})
            sign.assert_called_once()
            self.assertTrue(sign.call_args.kwargs["factory"])
            self.assertEqual([call.args[1] for call in built.call_args_list], ["factory-image"])
            self.assertEqual(path.name, f"{build.FIRMWARE_NAME}.factory.bin")
            return
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "Bootloader").mkdir()
            (root / "Bootloader/board_config.h").write_text("#define TEST_SLOT_A_BASE 0x08008000u\n")
            fields = dict(repo_root=root, build_type="Release", telemetry=True,
                          generator="Ninja", toolchain_file=root / "toolchain.cmake",
                          build_subdir="Release", project_name="TestBoard", artifact=None)
            if "use_preset" in build.BuildConfig.__dataclass_fields__:
                fields["use_preset"] = False
            cfg = build.BuildConfig(**fields)

            def fake_build(_ui, selected, _target):
                selected.build_dir.mkdir(parents=True, exist_ok=True)
                (selected.build_dir / "TestBoard.launchcore.img").write_bytes(b"img")
                (selected.build_dir / "TestBoard.factory.bin").write_bytes(b"factory")
                return selected.build_dir / "TestBoard.elf", selected.build_dir / "TestBoard.bin"

            with mock.patch.object(build, "configure_and_build", side_effect=fake_build), \
                 mock.patch.object(build, "sign_application_image", return_value=True) as sign:
                artifact = build.build_selected_artifact(mock.Mock(), cfg, "factory", None, None, False)
        sign.assert_called_once()
        self.assertTrue(sign.call_args.kwargs["factory"])
        self.assertEqual(artifact.kind, "factory")

    def test_factory_is_rebuilt_until_it_holds_the_signed_image(self):
        # The first factory rebuild relinks the application (a fresh unsigned
        # package); the helper signs it again and rebuilds once more.
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            image, factory = root / "app.img", root / "app.factory.bin"
            image.write_bytes(b"unsigned-1")
            state = {"rebuilds": 0}

            def sign(*_args):
                if image.read_bytes().startswith(b"unsigned"):
                    image.write_bytes(b"signed-" + image.read_bytes()[-1:])
                    return True
                return False

            def rebuild():
                state["rebuilds"] += 1
                if state["rebuilds"] == 1:
                    factory.write_bytes(b"BOOT" + image.read_bytes())
                    image.write_bytes(b"unsigned-2")  # relinked during the rebuild
                else:
                    factory.write_bytes(b"BOOT" + image.read_bytes())

            plan = launchcore_signing.SigningPlan("test")
            with mock.patch.object(launchcore_signing, "sign_image", side_effect=sign), \
                 mock.patch.object(launchcore_signing, "verify_image",
                                   side_effect=lambda _lc, path, _keys: path.read_bytes().startswith(b"signed")):
                self.assertTrue(launchcore_signing.sign_and_package(
                    lambda *_: None, plan, root, root, root, image, rebuild_factory=rebuild,
                    factory=factory, slot_offset=4))
            self.assertEqual(state["rebuilds"], 2)
            self.assertEqual(factory.read_bytes(), b"BOOTsigned-2")


class FlashLayout(unittest.TestCase):
    """Bootloader region, slots and every file that repeats an address."""

    def setUp(self):
        self.values = config_values()
        self.flash_base = macro(self.values, "INTERNAL_FLASH_BASE")
        self.flash_size = macro(self.values, "INTERNAL_FLASH_SIZE")
        self.erase = macro(self.values, "FLASH_ERASE_SIZE")
        self.boot_size = macro(self.values, "BOOTLOADER_SIZE")
        self.slot_base = macro(self.values, "SLOT_A_BASE")
        self.slot_size = macro(self.values, "SLOT_A_SIZE")
        self.vector = macro(self.values, "VECTOR_TABLE")

    def regions(self) -> list[tuple[str, int, int]]:
        regions = [("bootloader", self.flash_base, self.boot_size),
                   ("slot A", self.slot_base, self.slot_size)]
        for name, suffix in (("delta", "DELTA"), ("slot B", "SLOT_B"), ("provisioning", "PROVISION")):
            try:
                regions.append((name, macro(self.values, f"{suffix}_BASE"), macro(self.values, f"{suffix}_SIZE")))
            except AssertionError:
                pass
        regions.append(("metadata0", macro(self.values, "METADATA0_BASE"), self.erase))
        regions.append(("metadata1", macro(self.values, "METADATA1_BASE"), self.erase))
        regions.append(("persist", macro(self.values, "PERSIST_BASE"), macro(self.values, "PERSIST_SIZE")))
        return sorted(regions, key=lambda region: region[1])

    def test_regions_are_erase_aligned_and_disjoint(self):
        regions = self.regions()
        for name, base, size in regions:
            self.assertEqual((base - self.flash_base) % self.erase, 0, name)
            self.assertEqual(size % self.erase, 0, name)
            self.assertGreater(size, 0, name)
        for (name, base, size), (next_name, next_base, _) in zip(regions, regions[1:]):
            self.assertLessEqual(base + size, next_base, f"{name} overlaps {next_name}")
        last_name, last_base, last_size = regions[-1]
        self.assertLessEqual(last_base + last_size, self.flash_base + self.flash_size, last_name)
        self.assertEqual(self.slot_base, self.flash_base + self.boot_size)

    def test_signing_bootloader_region(self):
        # STM32G4/U5 boards: 32 KiB for the Monocypher signing bootloader. The
        # FlightComputer (H523) keeps 16 KiB with the compact verifier.
        mcu = json.loads((ROOT / "sim/board.json").read_text(encoding="utf-8"))["mcu"]
        self.assertEqual(self.boot_size, (16 if mcu == "stm32h523" else 32) * 1024)

    def test_linker_scripts_cmake_and_simulator_agree(self):
        cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        boot_script = ROOT / "Bootloader/linker_bootloader.ld"
        app_scripts = list(ROOT.glob("*_FLASH.ld"))
        if boot_script.is_file():
            boot_ld = boot_script.read_text(encoding="utf-8")
            self.assertRegex(boot_ld, rf"FLASH\s*\(rx\)\s*:\s*ORIGIN\s*=\s*0x0*{self.flash_base:X},\s*"
                                      rf"LENGTH\s*=\s*{self.boot_size // 1024}K")
        if app_scripts:
            app_ld = app_scripts[0].read_text(encoding="utf-8")
            match = re.search(r"(?:FLASH|ROM)\s*\(rx\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+),\s*"
                              r"LENGTH\s*=\s*(0x[0-9A-Fa-f]+)", app_ld)
            self.assertIsNotNone(match)
            self.assertEqual(int(match.group(1), 16), self.vector)
            self.assertEqual(int(match.group(2), 16), self.slot_base + self.slot_size - self.vector)
        if not boot_script.is_file() or not app_scripts:
            # Generated from Bootloader/board_config.h at configure time.
            self.assertIn("launchcore_generate_linker_scripts", cmake)
        offsets = set(re.findall(r"VECT_TAB_OFFSET=(0x[0-9A-Fa-f]+)U", cmake))
        if offsets:  # literal offsets (the FC computes its offset from the vector table)
            self.assertEqual({int(value, 16) for value in offsets}, {self.vector - self.flash_base})
        if "set(LAUNCHCORE_APP_SLOT_BASE" in cmake:
            self.assertIn(f"set(LAUNCHCORE_APP_SLOT_BASE 0x{self.slot_base:08X})", cmake)
            self.assertIn(f"set(LAUNCHCORE_APP_VECTOR_TABLE 0x{self.vector:08X})", cmake)
        memory = json.loads((ROOT / "sim/board.json").read_text(encoding="utf-8"))["memory"]
        self.assertEqual(memory["bootloader_size"], self.boot_size)
        self.assertEqual(memory["slot_a_base"], self.slot_base)
        self.assertEqual(memory["slot_a_size"], self.slot_size)


if __name__ == "__main__":
    unittest.main()
