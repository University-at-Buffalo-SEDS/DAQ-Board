import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class IdentitySourceTests(unittest.TestCase):
    def prepare(self, header):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "sdk"
            (source / "C-Headers").mkdir(parents=True)
            (source / "C-Headers/sedsnet.h").write_text(header)
            (source / "Cargo.toml").write_text(
                '[dependencies]\ncrc32fast = { version = "1.5.2", default-features = false }\n'
                '[features]\nembedded = ["compression", "timesync", "discovery", '
                '"cryptography", "serde", "serde_json", "serde_json/alloc"]\n')
            result = subprocess.run(["cmake", f"-DSEDSNET_SOURCE_DIR={source}",
                f"-DSEDSNET_SCHEMA_FILE={ROOT / 'config/sedsnet.json'}",
                f"-DSEDSNET_CRC32_DIR={ROOT / 'third_party/embedded-crc32fast'}",
                "-P", str(ROOT / "cmake/prepare_sedsnet.cmake")],
                text=True, capture_output=True)
            return result, (source / "telemetry_config.json").exists()

    def test_legacy_offline_source_is_rejected_before_schema_mutation(self):
        result, copied = self.prepare("typedef unsigned int SedsDataType;\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("lacks required API seds_endpoint_identity", result.stderr)
        self.assertFalse(copied)

    def test_version_label_without_sender_matcher_is_rejected_before_schema_mutation(self):
        result, copied = self.prepare(
            "/* SEDSnet 4.3.7 */\n"
            "int seds_endpoint_identity();\nint seds_dtype_identity();\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("lacks required API seds_router_sender_matches_hostname", result.stderr)
        self.assertFalse(copied)

    def test_compatible_offline_source_is_prepared_without_version_pin(self):
        result, copied = self.prepare(
            "int seds_endpoint_identity(const char *, unsigned, unsigned *);\n"
            "int seds_dtype_identity(const char *, unsigned, unsigned *);\n"
            "int seds_router_sender_matches_hostname();\n"
            "typedef struct SedsRuntimeTuningConfig { unsigned batch_max_delay_ms; } SedsRuntimeTuningConfig;\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(copied)


    def test_sedsnet_10_source_without_batch_tuning_is_rejected_before_schema_mutation(self):
        # CoreLib (called from telemetry.c) sets batch_max_delay_ms, which SEDSnet 11.0.0 added.
        result, copied = self.prepare(
            "int seds_endpoint_identity(const char *, unsigned, unsigned *);\n"
            "int seds_dtype_identity(const char *, unsigned, unsigned *);\n"
            "int seds_router_sender_matches_hostname();\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("predates 11.0.0", result.stderr)
        self.assertFalse(copied)

if __name__ == "__main__":
    unittest.main()
