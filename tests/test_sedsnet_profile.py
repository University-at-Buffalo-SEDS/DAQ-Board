"""Debug firmware links the same release-built SEDSnet as Release firmware."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "cmake" / "sedsnet_profile.cmake"
BUILD_FILES = [ROOT / "CMakeLists.txt", *sorted((ROOT / "cmake").glob("*.cmake"))]


def evaluate(build_type: str) -> dict[str, str]:
    """Run the profile through CMake itself for one build type."""
    with tempfile.TemporaryDirectory() as directory:
        probe = Path(directory) / "probe.cmake"
        probe.write_text(
            f'include("{PROFILE.as_posix()}")\n'
            'message("SEDSNET_FORCE_RELEASE=${SEDSNET_FORCE_RELEASE}")\n'
            'message("SEDSNET_DEBUG_INFO=${SEDSNET_ENV_CARGO_PROFILE_RELEASE_EMBEDDED_DEBUG}")\n',
            encoding="utf-8")
        result = subprocess.run(
            ["cmake", f"-DCMAKE_BUILD_TYPE={build_type}", "-P", str(probe)],
            capture_output=True, text=True, check=True)
    return dict(line.split("=", 1) for line in result.stderr.splitlines() if "=" in line)


@unittest.skipUnless(shutil.which("cmake"), "CMake is required")
class SedsnetProfileTests(unittest.TestCase):
    def test_debug_and_release_both_build_sedsnet_in_release_mode(self):
        for build_type in ("Debug", "Release"):
            with self.subTest(build_type=build_type):
                self.assertEqual(evaluate(build_type)["SEDSNET_FORCE_RELEASE"], "ON")

    def test_only_debug_adds_sedsnet_debug_info(self):
        self.assertEqual(evaluate("Debug")["SEDSNET_DEBUG_INFO"], "full")
        self.assertEqual(evaluate("Release")["SEDSNET_DEBUG_INFO"], "")

    def test_profile_is_applied_before_the_sdk_is_configured(self):
        sdk = [path for path in BUILD_FILES
               if "FetchContent_MakeAvailable(sedsnet)" in path.read_text(encoding="utf-8")]
        self.assertEqual(len(sdk), 1, "SEDSnet must be configured from exactly one file")
        text = sdk[0].read_text(encoding="utf-8")
        include = re.search(r"include\([^)]*sedsnet_profile\.cmake\"?\)", text)
        self.assertIsNotNone(include, f"{sdk[0].name} does not include sedsnet_profile.cmake")
        self.assertLess(include.start(), text.index("FetchContent_MakeAvailable(sedsnet)"))

    def test_no_other_build_file_overrides_the_profile(self):
        for path in BUILD_FILES:
            if path == PROFILE:
                continue
            text = path.read_text(encoding="utf-8")
            with self.subTest(path=path.name):
                self.assertNotIn("SEDSNET_FORCE_RELEASE", text)
                self.assertNotIn("CARGO_PROFILE_RELEASE_EMBEDDED_DEBUG", text)


if __name__ == "__main__":
    unittest.main()
