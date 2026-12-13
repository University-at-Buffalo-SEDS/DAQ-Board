"""Bench exports from synthetic SAMPLE packets. No client or device is needed."""
import csv
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "daq_bench"))
import bench_app
import protocol as P


def sample(minor, source, last_channel=9, flags=P.MCP_VALID):
    entries = [P.McpEntry(ch, 0, 0, None, 0, None, None, None) for ch in range(8)]
    entries.append(P.McpEntry(last_channel, flags, 73, 2, -17, 0.5, 0.25, None))
    packet = P.Sample(100, 2, None, None, entries, [None] * P.ANALOG_VALUES,
                      [None, None], [None, None], minor=minor, kg50_input=source)
    return P.parse_sample(P.encode_sample(packet))


def exports(samples):
    rows = [bench_app.flatten(s) for s in samples]
    for index, row in enumerate(rows):
        row["host_time"] = float(index)
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp) / "samples.csv"
        recorder = bench_app.Recorder(path)
        try:
            for row in rows:
                recorder.write(row)
        finally:
            recorder.close()
        recorded = list(csv.DictReader(io.StringIO(path.read_text())))
    window = list(csv.DictReader(io.StringIO(bench_app.csv_text(rows))))
    return recorded, window


class BenchSourceExport(unittest.TestCase):
    def test_source_is_the_reported_id_for_each_sample(self):
        recorded, window = exports([sample(2, 1), sample(2, 0), sample(0, None),
                                    sample(2, None), sample(2, 37)])
        self.assertEqual([row["kg50_input"] for row in recorded], ["1", "0", "", "", "37"])
        self.assertEqual(window, recorded)

    def test_unmapped_channel_preserves_its_reported_unit_and_values(self):
        recorded, window = exports([sample(2, 0, 10), sample(2, 0, 82, flags=0), sample(2, 0)])
        first = json.loads(recorded[0]["unmapped_mcp"])[0]
        self.assertEqual((first["channel"], first["unit"], first["flags"], first["code"]),
                         (10, 73, P.MCP_VALID, -17))
        self.assertEqual((first["pin_v"], first["value"], first["calibrated"]), (0.5, 0.25, None))
        invalid = json.loads(recorded[1]["unmapped_mcp"])[0]
        self.assertEqual((invalid["channel"], invalid["flags"], invalid["code"]), (82, 0, None))
        self.assertEqual(recorded[2]["unmapped_mcp"], "")
        self.assertEqual(window, recorded)

    def test_single_ended_series_labels_identify_the_connector_and_pin(self):
        series = {s["key"]: s for s in bench_app.series_keys()}
        for ch, connector in [(2, "P6/3"), (3, "P6/4"), (4, "P5/3"), (5, "P5/4")]:
            with self.subTest(channel=ch):
                self.assertIn(connector, series[f"mcp{ch}_cal"]["label"])
                self.assertEqual(series[f"mcp{ch}_cal"]["unit"], "V")
