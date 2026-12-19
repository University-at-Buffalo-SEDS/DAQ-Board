"""DAQ_SD_WRITE_STATS: schema, identity, emission and the latency buckets."""
import json
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def type_id(name):
    value = 0x811c9dc5 ^ 0x5459
    for byte in name.encode():
        value = ((value ^ byte) * 0x01000193) & 0xffffffff
    return 0x10000 | (value & 0x0fffffff)


class WriteStatsWiringTests(unittest.TestCase):
    def test_schema_header_and_emission_agree(self):
        schema = json.loads((ROOT / 'config/sedsnet.json').read_text())
        entry = next(t for t in schema['types'] if t['name'] == 'DAQ_SD_WRITE_STATS')
        self.assertEqual(entry['element'], dict(kind='Static', data_type='UInt32', count=35))
        self.assertEqual((entry['reliable'], entry['endpoints']), ('Off', ['ActuatorGroundStation']))
        header = (ROOT / 'Core/Inc/sedsnet_config.h').read_text()
        self.assertIn(f'#define SEDS_DT_DAQ_SD_WRITE_STATS ((uint32_t){type_id("DAQ_SD_WRITE_STATS")}U)', header)
        stats = (ROOT / 'Core/Inc/sd_write_stats.h').read_text()
        self.assertIn('#define SD_WRITE_STATS_WORDS 35U', stats)
        health = (ROOT / 'Core/Src/board_health.c').read_text()
        self.assertIn('sd_card_write_stats_snapshot(stats_words)', health)
        self.assertIn('SEDS_DT_DAQ_SD_WRITE_STATS', health)

    def test_every_layout_word_is_filled(self):
        source = (ROOT / 'Core/Src/sd_card.c').read_text()
        body = source[source.index('void sd_card_write_stats_snapshot'):]
        body = body[:body.index('\n}\n')]
        stats = (ROOT / 'Core/Inc/sd_write_stats.h').read_text()
        names = re.findall(r'^\s+(SD_WS_\w+) = \d+', stats, re.M)
        self.assertEqual(len(names), 25)
        for name in names:
            self.assertIn(f'words[{name}', body, name)


PROGRAM = r'''
#include <assert.h>
#include <stdio.h>
#include "sd_write_stats.h"
int main(void) {
  const unsigned edges[][2] = {{0,0},{9,0},{10,1},{24,1},{25,2},{49,2},{50,3},{99,3},{100,4},{249,4},{250,5},{60000,5}};
  for (unsigned i = 0; i < sizeof edges / sizeof edges[0]; ++i) assert(sd_write_stats_bucket(edges[i][0]) == edges[i][1]);
  volatile uint32_t hist[SD_WRITE_STATS_BUCKETS] = {0}, max = 0;
  sd_write_stats_note(hist, &max, 180); sd_write_stats_note(hist, &max, 3); sd_write_stats_note(hist, &max, 120);
  assert(hist[0] == 1 && hist[4] == 2 && max == 180);
  puts("ok");
  return 0;
}
'''


class WriteStatsBucketTests(unittest.TestCase):
    def test_bucket_edges(self):
        with tempfile.TemporaryDirectory() as folder:
            binary = pathlib.Path(folder) / 'buckets'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT / 'Core/Inc'),
                            '-x', 'c', '-', '-o', str(binary)], input=PROGRAM, text=True, check=True)
            self.assertEqual(subprocess.run([str(binary)], capture_output=True, text=True, check=True).stdout, 'ok\n')


if __name__ == '__main__':
    unittest.main()
