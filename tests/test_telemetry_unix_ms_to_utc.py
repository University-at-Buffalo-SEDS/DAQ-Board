"""Compile the board's real telemetry_unix_ms_to_utc() on the host and check its
civil dates against an independent days-to-date conversion (H. Hinnant)."""
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
UINT64_MAX = (1 << 64) - 1
DAY_MS = 86_400_000


def civil_from_days(z):
    """Days since 1970-01-01 -> (year, month, day), proleptic Gregorian."""
    z += 719_468
    era = z // 146_097
    doe = z - era * 146_097
    yoe = (doe - doe // 1_460 + doe // 36_524 - doe // 146_096) // 365
    doy = doe - (365 * yoe + yoe // 4 - yoe // 100)
    mp = (5 * doy + 2) // 153
    day = doy - (153 * mp + 2) // 5 + 1
    month = mp + 3 if mp < 10 else mp - 9
    return yoe + era * 400 + (month <= 2), month, day


def expected(unix_ms):
    secs, ms = divmod(unix_ms, 1000)
    days, sod = divmod(secs, 86_400)
    y, m, d = civil_from_days(days)
    return (y, m, d, sod // 3600, sod % 3600 // 60, sod % 60, ms)


def days_from_civil(y, m, d):
    y -= m <= 2
    era = y // 400
    yoe = y - era * 400
    doy = (153 * (m + (-3 if m > 2 else 9)) + 2) // 5 + d - 1
    doe = yoe * 365 + yoe // 4 - yoe // 100 + doy
    return era * 146_097 + doe - 719_468


def at(y, m, d, ms_of_day=0):
    return days_from_civil(y, m, d) * DAY_MS + ms_of_day


HARNESS = r"""
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
@@FUNCTION@@
static int show(uint64_t ms) {
  int32_t y; uint8_t mo, d, h, mi, s; uint16_t msec;
  if (!telemetry_unix_ms_to_utc(ms, &y, &mo, &d, &h, &mi, &s, &msec)) return 1;
  printf("%" PRIu64 " %" PRId32 " %u %u %u %u %u %u\n", ms, y, mo, d, h, mi, s, msec);
  return 0;
}
int main(int argc, char **argv) {
  int32_t y; uint8_t mo, d, h, mi, s; uint16_t msec;
  if (telemetry_unix_ms_to_utc(0, NULL, &mo, &d, &h, &mi, &s, &msec)) return 2;
  if (argc > 1 && argv[1][0] == 's') { /* every day from 1970 through 2200 */
    for (uint64_t day = 0; day < 84000U; ++day)
      if (show(day * 86400000ULL + 43200123ULL)) return 1;
    return 0;
  }
  for (int i = 1; i < argc; ++i)
    if (show(strtoull(argv[i], NULL, 10))) return 1;
  (void)y;
  return 0;
}
"""


class TelemetryUnixMsToUtcTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = (ROOT / "Core/Src/telemetry.c").read_text()
        match = re.search(r"^static bool telemetry_unix_ms_to_utc\(.*?^}\n", source, re.S | re.M)
        assert match, "telemetry_unix_ms_to_utc not found"
        cls.tmp = tempfile.TemporaryDirectory()
        cls.binary = pathlib.Path(cls.tmp.name) / "unix-ms-to-utc"
        subprocess.run(
            ["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(cls.binary)],
            input=HARNESS.replace("@@FUNCTION@@", match.group()), text=True, check=True,
            capture_output=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_binary(self, *args):
        out = subprocess.run([str(self.binary), *args], check=True, capture_output=True,
                             text=True, timeout=120).stdout
        rows = {}
        for line in out.splitlines():
            ms, *fields = (int(v) for v in line.split())
            rows[ms] = tuple(fields)
        return rows

    def test_named_dates(self):
        cases = {
            "epoch 0": (0, (1970, 1, 1, 0, 0, 0, 0)),
            "1970-12-31 last ms": (at(1971, 1, 1) - 1, (1970, 12, 31, 23, 59, 59, 999)),
            "1971-01-01": (at(1971, 1, 1), (1971, 1, 1, 0, 0, 0, 0)),
            "2000-02-28": (at(2000, 2, 28), (2000, 2, 28, 0, 0, 0, 0)),
            "2000-02-29 (leap, /400)": (at(2000, 2, 29, 45_296_789), (2000, 2, 29, 12, 34, 56, 789)),
            "2000-03-01": (at(2000, 3, 1), (2000, 3, 1, 0, 0, 0, 0)),
            "2023-12-31 last ms": (at(2024, 1, 1) - 1, (2023, 12, 31, 23, 59, 59, 999)),
            "2024-01-01": (at(2024, 1, 1), (2024, 1, 1, 0, 0, 0, 0)),
            "2024-02-28": (at(2024, 2, 28), (2024, 2, 28, 0, 0, 0, 0)),
            "2024-02-29 first ms": (at(2024, 2, 29), (2024, 2, 29, 0, 0, 0, 0)),
            "2024-02-29 last ms": (at(2024, 3, 1) - 1, (2024, 2, 29, 23, 59, 59, 999)),
            "2024-03-01": (at(2024, 3, 1), (2024, 3, 1, 0, 0, 0, 0)),
            "2024-12-31 (day 366)": (at(2024, 12, 31), (2024, 12, 31, 0, 0, 0, 0)),
            "2025-01-01": (at(2025, 1, 1), (2025, 1, 1, 0, 0, 0, 0)),
            "2100-02-28 (not leap)": (at(2100, 2, 28, 86_399_999), (2100, 2, 28, 23, 59, 59, 999)),
            "2100-03-01": (at(2100, 3, 1), (2100, 3, 1, 0, 0, 0, 0)),
            "2100-12-31 (day 365)": (at(2100, 12, 31), (2100, 12, 31, 0, 0, 0, 0)),
            "max uint64 ms": (UINT64_MAX, expected(UINT64_MAX)),
        }
        rows = self.run_binary(*(str(ms) for ms, _ in cases.values()))
        for name, (ms, want) in cases.items():
            with self.subTest(name):
                self.assertEqual(rows[ms], want)
                self.assertEqual(rows[ms], expected(ms))
        self.assertEqual(rows[UINT64_MAX][:3], (584_556_019, 4, 3))

    def test_every_day_1970_to_2200(self):
        rows = self.run_binary("sweep")
        self.assertEqual(len(rows), 84000)
        for ms, got in rows.items():
            if got != expected(ms):
                self.fail(f"{ms}: got {got}, want {expected(ms)}")


if __name__ == "__main__":
    unittest.main()
