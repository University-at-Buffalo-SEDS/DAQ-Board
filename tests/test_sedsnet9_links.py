import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class Sedsnet9LinkConfigurationTest(unittest.TestCase):
    """SEDSnet 9: path estimation, declared links, boot entropy, FEC profile."""

    def test_build_features(self):
        cmake = (ROOT / "cmake/sedsnet_fetch.cmake").read_text()
        self.assertIn("set(SEDSNET_PATH_ESTIMATION ON", cmake)
        telemetry = (ROOT / "Core/Src/telemetry.c").read_text()
        self.assertIn("set(SEDSNET_FEC_XOR OFF", cmake)
        self.assertIn("set(SEDSNET_FEC OFF", cmake)
        self.assertIn("set(SEDSNET_FEC_DECODE_XOR OFF", cmake)
        self.assertIn("seds_router_set_side_link_estimate(", telemetry)

    def test_boot_entropy_seeded_once_before_threads(self):
        main = (ROOT / "Core/Src/main.c").read_text()
        call = "seds_set_boot_epoch((uint16_t)(boot_generation % 65535U + 1U));"
        self.assertEqual(main.count(call), 1)
        self.assertEqual(main.count("seds_set_boot_entropy(board_boot_entropy(boot_generation));"), 1)
        self.assertLess(main.index("board_recovery_boot_generation();"), main.index(call))
        self.assertIn('set(SEDSNET_ENV_RX_REPLAY_WINDOW "256"', (ROOT / "CMakeLists.txt").read_text())
        self.assertLess(main.index(call), main.index("MX_ThreadX_Init();"))
