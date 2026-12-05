"""A factory flash erases the board's LaunchCore persistent store by default.

Factory flash does not erase the store region on its own, so records from an
older flash layout survive into the new image (bench, 2026-11-10: a stale LCMD
record blocked compaction and the board refused every command). The erase is
an explicit option: on by default for factory images, off for app-only, and
--keep-persist / --erase-persist override it.

A factory flash also erases both LaunchCore metadata pages, whatever the store
setting (DAQ, 2026-11-30: the factory image's sequence-1 record in metadata0
lost to a sequence-174 record left in metadata1 that named the previous image,
and the bootloader rejected the new one). The factory image itself covers
metadata1 with 0xFF, so programmers that erase what they write clear it too.
An application-only flash erases no metadata: the bootloader adopts the new
image as a pending trial.
"""
import io
import re
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import build

ROOT = Path(__file__).resolve().parents[1]


def board_value(suffix):
    text = (ROOT / "Bootloader/board_config.h").read_text()
    match = re.search(r"(?m)^#define\s+\w*" + suffix + r"\s+(0x[0-9A-Fa-f]+|\d+)u?\s*$", text)
    return int(match.group(1), 0)


BASE = board_value("PERSIST_BASE")
SIZE = board_value("PERSIST_SIZE")
PAGE = board_value("FLASH_ERASE_SIZE")
FLASH = board_value("INTERNAL_FLASH_BASE")
META0 = board_value("METADATA0_BASE")
META1 = board_value("METADATA1_BASE")
PAGES = [str(page) for page in range((BASE - FLASH) // PAGE, (BASE - FLASH + SIZE) // PAGE)]
META_PAGES = [str((META0 - FLASH) // PAGE), str((META1 - FLASH) // PAGE)]


def flash_args(*extra):
    return build.make_parser().parse_args(["flash", "--release", *extra])


def factory_image(directory, metadata_pages=True):
    """A flat factory image at the flash base: through metadata1 when it
    covers both metadata pages (current mkfactory), else through the record."""
    end = META1 + PAGE if metadata_pages else META0 + 156
    path = Path(directory) / "Board.factory.bin"
    path.write_bytes(b"\xff" * (end - FLASH))
    return path


class FactoryPersistEraseTests(unittest.TestCase):
    def test_layout_is_adjacent_metadata_then_store(self):
        # One erase range on this board: metadata0, metadata1, the store.
        self.assertEqual((META1, BASE), (META0 + PAGE, META0 + 2 * PAGE))

    def test_factory_flash_erases_the_store_by_default(self):
        self.assertTrue(build.persist_erase_selected(flash_args(), "factory"))
        self.assertFalse(build.persist_erase_selected(flash_args("--image", "firmware"), "firmware"))
        self.assertFalse(build.persist_erase_selected(flash_args("--keep-persist"), "factory"))
        self.assertTrue(build.persist_erase_selected(flash_args("--image", "firmware", "--erase-persist"), "firmware"))
        with mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
            flash_args("--keep-persist", "--erase-persist")

    def test_erase_plan_per_image(self):
        def plan(kind, *extra):
            return [(r.base, r.size) for r in build.flash_erase_plan(ROOT, flash_args(*extra), kind)]
        # Factory: both metadata pages always, the store unless kept.
        self.assertEqual(plan("factory"), [(META0, BASE + SIZE - META0)])
        self.assertEqual(plan("factory", "--keep-persist"), [(META0, 2 * PAGE)])
        # Application-only (and bootloader-only): never the metadata.
        self.assertEqual(plan("firmware", "--image", "firmware"), [])
        self.assertEqual(plan("firmware", "--image", "firmware", "--erase-persist"), [(BASE, SIZE)])
        self.assertEqual(plan("bootloader", "--image", "bootloader"), [])

    def test_region_is_the_board_store_on_whole_pages(self):
        region = build.persist_region(ROOT)
        self.assertEqual((region.base, region.size), (BASE, SIZE))
        self.assertEqual([str(page) for page in region.pages], PAGES)
        self.assertTrue(PAGES)
        self.assertIn(f"0x{BASE:08X}", build.describe_persist_erase(region))

    def test_cubeprogrammer_erases_metadata_and_store_pages_before_writing(self):
        for extra, pages in (((), META_PAGES + PAGES), (("--keep-persist",), META_PAGES)):
            erase = build.flash_erase_plan(ROOT, flash_args(*extra), "factory")
            with mock.patch.object(build, "verify_stm32_target"), \
                    mock.patch.object(build, "run") as run:
                build.flash_stm32prog_cli(mock.Mock(), Path("Board.factory.bin"), "0x08000000", True,
                                          "/opt/STM32_Programmer_CLI", "port=SWD", [], erase=erase)
            command = run.call_args.args[1]
            with self.subTest(extra=extra):
                self.assertEqual(command[1:], ["-c", "port=SWD", "-e", *pages, "-w", "Board.factory.bin",
                                               "0x08000000", "-v", "-rst"])

    def test_cubeprogrammer_app_only_flash_erases_nothing(self):
        with mock.patch.object(build, "verify_stm32_target"), mock.patch.object(build, "run") as run:
            build.flash_stm32prog_cli(mock.Mock(), Path("Board.launchcore.img"), hex(board_value("SLOT_A_BASE")),
                                      True, "/opt/STM32_Programmer_CLI", "port=SWD", [], erase=[])
        self.assertNotIn("-e", run.call_args.args[1])

    def test_st_flash_erases_metadata_and_store_range_then_writes(self):
        version = mock.Mock(stdout="v1.8.0\n", stderr="", returncode=0)
        for extra, size in (((), BASE + SIZE - META0), (("--keep-persist",), 2 * PAGE)):
            erase = build.flash_erase_plan(ROOT, flash_args(*extra), "factory")
            with mock.patch.object(build, "which", return_value="/usr/bin/st-flash"), \
                    mock.patch.object(build.subprocess, "run", return_value=version), \
                    mock.patch.object(build, "run") as run:
                build.flash_st_flash(mock.Mock(), Path("Board.factory.bin"), "0x08000000", True, erase=erase)
            commands = [call.args[1] for call in run.call_args_list]
            with self.subTest(extra=extra):
                freq = ["--freq", str(build.ST_FLASH_FREQ_KHZ)]
                self.assertEqual(commands, [
                    ["st-flash", *freq, "erase", f"0x{META0:08x}", str(size)],
                    ["st-flash", *freq, "--reset", "write", "Board.factory.bin", "0x08000000"],
                ])

    def test_old_st_flash_cannot_erase_a_range(self):
        erase = build.flash_erase_plan(ROOT, flash_args(), "factory")
        version = mock.Mock(stdout="v1.7.0\n", stderr="", returncode=0)
        with mock.patch.object(build, "which", return_value="/usr/bin/st-flash"), \
                mock.patch.object(build.subprocess, "run", return_value=version), \
                mock.patch.object(build, "run") as run, \
                self.assertRaises(build.FriendlyError):
            build.flash_st_flash(mock.Mock(), Path("Board.factory.bin"), "0x08000000", True, erase=erase)
        run.assert_not_called()

    def dfu_address(self, image, addr, erase):
        process = mock.Mock(stdout=io.BytesIO(b"File downloaded successfully\n"))
        process.wait.return_value = 0
        with mock.patch.object(build, "which", return_value="/usr/bin/dfu-util"), \
                mock.patch.object(build.subprocess, "Popen", return_value=process) as popen, \
                mock.patch("sys.stdout", io.StringIO()):
            build.flash_dfu(mock.Mock(), image, addr, erase=erase)
        return popen.call_args.args[0][4]

    def test_dfu_factory_flash(self):
        with tempfile.TemporaryDirectory() as directory:
            image = factory_image(directory)
            # Store erased: mass erase first.
            erase = build.flash_erase_plan(ROOT, flash_args(), "factory")
            self.assertEqual(self.dfu_address(image, "0x08000000", erase), "0x08000000:mass-erase:force:leave")
            # Store kept: the image covers both metadata pages, which dfu-util
            # erases as it downloads them.
            erase = build.flash_erase_plan(ROOT, flash_args("--keep-persist"), "factory")
            self.assertEqual(self.dfu_address(image, "0x08000000", erase), "0x08000000:leave")
            # An image built before it covered metadata1 falls back to a mass erase.
            old = factory_image(directory, metadata_pages=False)
            self.assertEqual(self.dfu_address(old, "0x08000000", erase), "0x08000000:mass-erase:force:leave")
        with mock.patch.object(build, "which", return_value="/usr/bin/dfu-util"), \
                mock.patch.object(build.subprocess, "Popen") as popen, \
                self.assertRaises(build.FriendlyError):
            build.flash_dfu(mock.Mock(), Path("Board.bin"), "0x08004000",
                            erase=build.flash_erase_plan(ROOT, flash_args(), "factory"))
        popen.assert_not_called()

    def test_gdb_methods(self):
        with tempfile.TemporaryDirectory() as directory:
            artifact = build.BuiltArtifact("factory", factory_image(directory), "0x08000000", Path("Board.elf"))
            # The store cannot be erased over GDB.
            with mock.patch.object(build, "flash_st_util") as flash, self.assertRaises(build.FriendlyError):
                build.flash_selected(mock.Mock(), ROOT, flash_args("--method", "st-util"), artifact)
            flash.assert_not_called()
            # With the store kept, the factory image itself covers both metadata pages.
            with mock.patch.object(build, "flash_st_util") as flash:
                build.flash_selected(mock.Mock(), ROOT, flash_args("--method", "st-util", "--keep-persist"), artifact)
            flash.assert_called_once()

    def test_flash_layout_module_is_launchcores(self):
        """cmake/launchcore_flash_layout.py is LaunchCore's tools copy (the
        pinned checkout, when a configured build has fetched it)."""
        ours = (ROOT / "cmake/launchcore_flash_layout.py").read_bytes()
        for upstream in sorted([*ROOT.glob("build/*/_deps/sedslaunchcore-src/tools/launchcore_flash_layout.py"),
                               *ROOT.glob(".deps/launchcore-*/tools/launchcore_flash_layout.py")]):
            with self.subTest(upstream=str(upstream)):
                self.assertEqual(ours, upstream.read_bytes())


class FactoryImageMetadataTests(unittest.TestCase):
    """The factory image covers both metadata pages (metadata1 as 0xFF)."""

    def test_cmake_passes_metadata1_to_mkfactory(self):
        sources = "\n".join(path.read_text() for path in [ROOT / "CMakeLists.txt", *ROOT.glob("cmake/*.cmake")])
        self.assertRegex(sources, r"--metadata1-base\s+\"\$\{\w+\}\"")
        self.assertRegex(sources, r"--metadata-size\s+\"\$\{\w+\}\"")

    def test_bootloader_tick_is_a_clock(self):
        platform = (ROOT / "Bootloader/platform.c").read_text()
        self.assertIn("launchcore_dwt_init();", platform)
        self.assertRegex(platform, r"uint32_t HAL_GetTick\(void\)\s*\{[^}]*launchcore_dwt_millis\(SystemCoreClock\)")
        self.assertNotIn("tick++", platform)


if __name__ == "__main__":
    unittest.main()
