"""LIST of the SD transfer service against the real FileX, one request per file.

The production sd_dl_list() of Core/Src/sd_card.c runs with the pinned FileX on
a card in host memory. FileX counts a folder only when a listing starts and
keeps the count in the default path; selecting the folder again for the next
request loses it, and every folder then appeared to end after its first file.
A model of FileX cannot show that, so this test uses the library itself.
"""
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
from test_sd_throughput import filex_source  # noqa: E402

KEEP = ('  g_sd_media.fx_media_default_path.fx_path_directory.fx_dir_entry_file_size = '
        'g_sd_dl_list_entries;\n')

HARNESS = r'''
#define _GNU_SOURCE
#include "fx_api.h"
#include "sd_file_wire.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#define CHECK(x) do { if (!(x)) { printf("line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define OK(x) do { UINT st_ = (x); if (st_) { printf("line %d: %s = %u\n", __LINE__, #x, st_); exit(1); } } while (0)
static FX_MEDIA g_sd_media;
static struct { uint8_t open; char name[72]; } g_sd_regular_log, g_sd_launch_log;
#define SD_DL_LIST_SCAN_PER_TURN 32U
@CODE@
static unsigned char *card, cache[16384];
static unsigned long writes;
static int fail_reads;
static void driver(FX_MEDIA *m)
{
  unsigned char *at = card + 512UL * (m->fx_media_driver_logical_sector + m->fx_media_hidden_sectors);
  const size_t n = 512UL * m->fx_media_driver_sectors;
  if (fail_reads && m->fx_media_driver_request == FX_DRIVER_READ) {
    m->fx_media_driver_status = FX_IO_ERROR;
    return;
  }
  switch (m->fx_media_driver_request) {
  case FX_DRIVER_READ: memcpy(m->fx_media_driver_buffer, at, n); break;
  case FX_DRIVER_WRITE: memcpy(at, m->fx_media_driver_buffer, n); ++writes; break;
  case FX_DRIVER_BOOT_READ: memcpy(m->fx_media_driver_buffer, card, 512); break;
  case FX_DRIVER_BOOT_WRITE: memcpy(card, m->fx_media_driver_buffer, 512); break;
  default: break;
  }
  m->fx_media_driver_status = FX_SUCCESS;
}
static void mount(unsigned long sectors, unsigned cluster)
{
  card = mmap(NULL, sectors * 512UL, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  CHECK(card != MAP_FAILED);
  OK(fx_media_format(&g_sd_media, driver, FX_NULL, cache, sizeof cache, "ARCHIVE", 2, 512, 0, sectors, 512, cluster, 255, 63));
  OK(fx_media_open(&g_sd_media, "Archive card", driver, FX_NULL, cache, sizeof cache));
  CHECK(g_sd_media.fx_media_32_bit_FAT);
  OK(fx_directory_create(&g_sd_media, "/LAUNCH"));
  OK(fx_directory_create(&g_sd_media, "/UTC"));
}
static void leaf(char *name, int dir, int i)
{ sprintf(name, "%s_archive_entry_%06d.CSV", dir ? "blue" : "green", i); }
static void add(int dir, int i)          /* file i holds i + 1 bytes */
{
  static char data[4096]; char name[64], path[72]; FX_FILE f;
  leaf(name, dir, i); sprintf(path, "%s/%s", sd_file_directory((uint8_t)dir), name);
  OK(fx_file_create(&g_sd_media, path)); OK(fx_file_open(&g_sd_media, &f, path, FX_OPEN_FOR_WRITE));
  OK(fx_file_write(&f, data, (ULONG)i + 1)); OK(fx_file_close(&f)); OK(fx_media_flush(&g_sd_media));
}
/* One request as the station sends it: BUSY is asked again. */
static uint8_t ask(int dir, int index, char *name, uint32_t *size, uint8_t *flags)
{
  static uint8_t block[SD_FILE_BLOCK_BYTES];
  uint8_t query[4] = {SD_FILE_OP_LIST, (uint8_t)dir, (uint8_t)index, (uint8_t)((unsigned)index >> 8)};
  sd_file_request_t rq;
  CHECK(sd_file_parse_request(query, sizeof query, &rq) == SD_FILE_STATUS_OK);
  CHECK(rq.dir == dir && rq.index == index);
  uint8_t status;
  int turns = 0;
  do {
    status = sd_dl_list(&rq, block, size, flags);
    CHECK(++turns < 100);
    CHECK(g_sd_media.fx_media_default_path.fx_path_directory.fx_dir_entry_name[0] == 0);
    uint8_t reply[SD_FILE_ANSWER_MAX];
    size_t n = status == SD_FILE_STATUS_OK ? strlen((char *)block) : 0;
    size_t encoded = sd_file_encode_list(reply, status, rq.dir, rq.index,
        n ? *size : 0, n ? *flags : 0, n ? (char *)block : "", n);
    CHECK(encoded == SD_FILE_LIST_HEADER + n && reply[0] == (SD_FILE_OP_LIST | SD_FILE_RESPONSE_FLAG));
    CHECK(reply[1] == status && reply[2] == dir && sd_file_get_u16(reply + 3) == index);
    CHECK(reply[10] == n && reply[11] == 0);
    if (n) {
      CHECK(sd_file_get_u32(reply + 5) == *size && reply[9] == *flags);
      memcpy(name, reply + SD_FILE_LIST_HEADER, n);
    }
    name[n] = 0;
  } while (status == SD_FILE_STATUS_BUSY);
  return status;
}
static void expect(int dir, int i)
{
  char name[512], want[64]; uint32_t size = 0; uint8_t flags = 9;
  CHECK(ask(dir, i, name, &size, &flags) == SD_FILE_STATUS_OK);
  leaf(want, dir, i); CHECK(!strcmp(name, want)); CHECK(size == (uint32_t)i + 1 && flags == 0);
}
static void expect_end(int dir, int i)
{ char name[512]; uint32_t size; uint8_t flags; CHECK(ask(dir, i, name, &size, &flags) == SD_FILE_STATUS_END); }
static void whole(int dir, int n) { for (int i = 0; i < n; ++i) expect(dir, i); expect_end(dir, n); }

static void read_error(void)
{
  add(1, 0);
  OK(fx_media_close(&g_sd_media));
  OK(fx_media_open(&g_sd_media, "Archive card", driver, FX_NULL, cache, sizeof cache));
  OK(fx_media_cache_invalidate(&g_sd_media));
  char name[512]; uint32_t size = 0; uint8_t flags = 0;
  fail_reads = 1;
  CHECK(ask(1, 0, name, &size, &flags) == SD_FILE_STATUS_IO_ERROR);
  fail_reads = 0;
  expect(1, 0); expect_end(1, 1); expect_end(2, 0);
}
static void count(int n)
{
  for (int i = 0; i < n; ++i) add(0, i);
  const unsigned long before = writes;
  whole(0, n); whole(0, n);              /* the second listing starts again */
  expect_end(2, 0);                      /* /NO_UTC does not exist */
  expect_end(1, 0);
  whole(0, n);
  CHECK(writes == before);               /* a listing never writes to the card */
}
static void two(void)
{
  for (int i = 0; i < 20; ++i) { add(0, i); if (i < 7) add(1, i); }
  whole(0, 20); whole(1, 7); whole(0, 20);
  for (int i = 0; i < 7; ++i) { expect(0, i); expect(1, i); }   /* the folders in turn, request by request */
  expect_end(1, 7); expect_end(0, 20); whole(0, 20);
}
static void skip(void)                   /* more than one turn of entries that are no log */
{
  add(0, 0);
  for (int i = 0; i < 70; ++i) { char p[72]; sprintf(p, "/LAUNCH/folder %d", i); OK(fx_directory_create(&g_sd_media, p)); }
  add(0, 1); whole(0, 2);
}
static void open_log(void)               /* a log written between, and unflushed during, the requests */
{
  static unsigned char row[700], back[700 * 64]; FX_FILE log, r, held; ULONG got; int rows = 0;
  for (int i = 0; i < 3; ++i) add(1, i);
  char name[64], path[72], seen[512]; leaf(name, 1, 3); sprintf(path, "/UTC/%s", name);
  OK(fx_file_create(&g_sd_media, path)); OK(fx_file_open(&g_sd_media, &log, path, FX_OPEN_FOR_WRITE));
  strcpy(g_sd_regular_log.name, path); g_sd_regular_log.open = 1;
  for (int i = 4; i < 10; ++i) add(1, i);
  for (int pass = 0; pass < 4; ++pass)
    for (int i = 0; i <= 10; ++i) {
      memset(row, 'a' + rows % 26, sizeof row); OK(fx_file_write(&log, row, sizeof row)); ++rows;
      if (rows % 5 == 0) OK(fx_media_flush(&g_sd_media));
      held = log;
      if (i == 10) expect_end(1, 10);
      else if (i != 3) expect(1, i);
      else {
        uint32_t size; uint8_t flags = 0;
        CHECK(ask(1, 3, seen, &size, &flags) == SD_FILE_STATUS_OK);
        CHECK(!strcmp(seen, name) && flags == SD_FILE_ENTRY_OPEN && size <= (uint32_t)rows * sizeof row);
      }
      CHECK(!memcmp(&held, &log, sizeof log));   /* the writer's handle is untouched */
    }
  OK(fx_file_close(&log)); OK(fx_media_flush(&g_sd_media));
  OK(fx_media_close(&g_sd_media)); OK(fx_media_open(&g_sd_media, "Archive card", driver, FX_NULL, cache, sizeof cache));
  OK(fx_file_open(&g_sd_media, &r, path, FX_OPEN_FOR_READ)); OK(fx_file_read(&r, back, sizeof back, &got));
  CHECK(got == (ULONG)rows * sizeof row);
  for (ULONG k = 0; k < got; ++k) CHECK(back[k] == 'a' + (k / sizeof row) % 26);
}
static void added(int same_cluster)
{
  for (int i = 0; i < 3; ++i) add(0, i);
  expect(0, 0); expect(0, 1);
  for (int i = 3; i < 23; ++i) add(0, i);
  if (same_cluster) { for (int i = 2; i < 23; ++i) expect(0, i); expect_end(0, 23); }
  else {  /* The folder got new clusters: this listing ends in order, without an error ... */
    int i = 2; char name[512], want[64]; uint32_t size; uint8_t flags, status;
    while ((status = ask(0, i, name, &size, &flags)) == SD_FILE_STATUS_OK) { leaf(want, 0, i); CHECK(!strcmp(name, want)); ++i; }
    CHECK(status == SD_FILE_STATUS_END && i >= 3);
  }
  whole(0, 23);                          /* ... and the next one has every file. */
}
int main(int argc, char **argv)
{
  CHECK(argc == 3); fx_system_initialize();
  const int small = atoi(argv[2]);       /* 512-byte clusters: 16 entries each; else the board's 32 KiB */
  if (small) mount(100000, 1); else mount(8000000, 64);
  if (!strcmp(argv[1], "read_error")) read_error();
  else if (!strcmp(argv[1], "two")) two();
  else if (!strcmp(argv[1], "skip")) skip();
  else if (!strcmp(argv[1], "open")) open_log();
  else if (!strcmp(argv[1], "added")) added(!small);
  else if (!strcmp(argv[1], "pages")) {
    for (int i = 0; i < 70; ++i) add(0, i);
    expect(0, 65); expect(0, 65); expect(0, 2); expect(0, 68); expect_end(0, 70);
    expect_end(0, 65535); expect(0, 0);
  } else count(atoi(argv[1]));
  puts("ok"); return 0;
}
'''


def production_code():
    text = (ROOT / 'Core/Src/sd_card.c').read_text()
    state = text[text.index('static uint8_t g_sd_dl_list_valid'):text.index('static uint32_t g_sd_dl_last_ms;')]
    code = text[text.index('static uint8_t sd_dl_name_is_open_log('):text.index('/* Opens (or keeps) the read handle')]
    return state + code


class SdListFilexTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fx = filex_source()
        if fx is None:
            raise unittest.SkipTest('Configure a firmware build to fetch the pinned FileX source')
        cls.tmp = tempfile.TemporaryDirectory(prefix='daq-sd-list-')
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.flags = ['-I', str(ROOT / 'Core/Inc'), '-I', str(fx / 'common/inc'), '-I', str(fx / 'ports/generic/inc'),
                     '-DFX_STANDALONE_ENABLE', '-DFX_INCLUDE_USER_DEFINE_FILE']
        subprocess.run(['cc', '-O1', '-w', *cls.flags, '-c', *map(str, sorted((fx / 'common/src').glob('*.c')))],
                       check=True, cwd=cls.tmp.name)
        cls.objects = sorted(map(str, pathlib.Path(cls.tmp.name).glob('*.o')))
        cls.model = cls.build('model', production_code())

    @classmethod
    def build(cls, name, code):
        exe = os.path.join(cls.tmp.name, name)
        subprocess.run(['cc', '-std=gnu11', '-O1', '-Wall', '-Wno-unused-function', '-Werror', *cls.flags,
                        '-x', 'c', '-', '-x', 'none', *cls.objects, '-o', exe],
                       input=HARNESS.replace('@CODE@', code), text=True, check=True)
        return exe

    def run_case(self, case, model=None):
        for small in '01':
            with self.subTest(case=case, small_clusters=small):
                run = subprocess.run([model or self.model, case, small], capture_output=True, text=True, timeout=60)
                self.assertEqual((run.returncode, run.stdout), (0, 'ok\n'), run.stderr)

    def test_every_file_is_listed(self):
        for files in ('0', '1', '3', '5', '50'):
            self.run_case(files)

    def test_sparse_duplicate_and_rewound_page_requests(self):
        self.run_case('pages')

    def test_media_read_failure_is_not_an_empty_directory(self):
        self.run_case('read_error')

    def test_two_folders_in_turn(self):
        self.run_case('two')

    def test_entries_that_are_no_log_are_skipped_over_several_turns(self):
        self.run_case('skip')

    def test_open_log_is_listed_and_not_disturbed(self):
        self.run_case('open')

    def test_file_added_during_a_listing(self):
        self.run_case('added')

    def test_without_the_kept_count_the_listing_ends_after_one_file(self):
        code = production_code()
        old = self.build('old', code.replace(KEEP, '')) if KEEP in code else self.model
        for case, passes in (('0', True), ('1', True), ('3', False), ('50', False), ('two', False),
                             ('skip', False), ('open', False), ('added', False)):
            for small in '01':
                run = subprocess.run([old, case, small], capture_output=True, text=True, timeout=60)
                self.assertEqual(run.returncode == 0, passes, (case, small, run.stdout))
                if not passes:
                    self.assertIn('== SD_FILE_STATUS_OK', run.stdout)


if __name__ == '__main__':
    unittest.main()
