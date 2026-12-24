"""Power-loss tail recovery against the real FileX on a card in host memory.

A log is written the way the DAQ writer writes it (sector-aligned writes from
a 16 KiB staging buffer, a reserve ahead or, as the build defaults to, a file
that grows a cluster at a time; the FAT on the card before data goes into a
reserve's clusters or right after a write that linked new ones; syncs that
write the size), on clusters that still hold
rows of an older boot. Power is then cut: FileX's state and cache are dropped,
no flush, no close. The card is mounted again and the production
sd_recover_log_tails() of Core/Src/sd_card.c runs. The file must then hold
every row whose bytes reached the card before the cut, exactly as written,
and no row of the older boot.
"""
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
from test_sd_raw_queue import function  # noqa: E402
from test_sd_throughput import filex_source  # noqa: E402

HARNESS = r'''
#define _GNU_SOURCE
#include "fx_api.h"
#include "sd_tail_scan.h"
#include "sd_raw_record_format.h"
#include "sd_record_format.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#define CHECK(x) do { if (!(x)) { printf("line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define OK(x) do { UINT st_ = (x); if (st_) { printf("line %d: %s = %u\n", __LINE__, #x, st_); exit(1); } } while (0)
static FX_MEDIA g_sd_media;
typedef struct { FX_FILE file; _Alignas(32) UCHAR buffer[16U * 1024U]; uint8_t open, links_pending; } sd_log_t;
static sd_log_t g_sd_regular_log, g_sd_launch_log;
#define sd_media_flush() fx_media_flush(&g_sd_media)
static uint32_t HAL_GetTick(void) { return 0U; }
static volatile uint32_t g_sd_max_flush_ms;
@CODE@
/* ---- RAM card ---- */
#define CARD_SECTORS 8000000UL
static unsigned char *card, cache[4096];
static unsigned long writes;
static ULONG last_sector, last_count;            /* the last write command */
static unsigned char last_before[64 * 512];      /* its sectors' content before */
UINT _fx_utility_FAT_entry_write(FX_MEDIA *media_ptr, ULONG cluster, ULONG next_cluster);
static long io_left = -1;                        /* 0: the card is gone, every command fails */
static unsigned long ios;
static void driver(FX_MEDIA *m)
{
  if (io_left == 0 && m->fx_media_driver_request != FX_DRIVER_RELEASE_SECTORS) {
    m->fx_media_driver_status = FX_IO_ERROR; return;
  }
  if (io_left > 0) --io_left;
  ++ios;
  unsigned char *at = card + 512UL * (m->fx_media_driver_logical_sector + m->fx_media_hidden_sectors);
  const size_t n = 512UL * m->fx_media_driver_sectors;
  switch (m->fx_media_driver_request) {
  case FX_DRIVER_READ: memcpy(m->fx_media_driver_buffer, at, n); break;
  case FX_DRIVER_WRITE:
    if (n <= sizeof last_before) {
      memcpy(last_before, at, n);
      last_sector = (ULONG)(m->fx_media_driver_logical_sector + m->fx_media_hidden_sectors);
      last_count = m->fx_media_driver_sectors;
    }
    memcpy(at, m->fx_media_driver_buffer, n); ++writes; break;
  case FX_DRIVER_BOOT_READ: memcpy(m->fx_media_driver_buffer, card, 512); break;
  case FX_DRIVER_BOOT_WRITE: memcpy(card, m->fx_media_driver_buffer, 512); break;
  default: break;
  }
  m->fx_media_driver_status = FX_SUCCESS;
}
static void mount(void) { OK(fx_media_open(&g_sd_media, "DAQ SD", driver, FX_NULL, cache, sizeof cache)); }
/* Power cut: FileX state, cache and handles are gone; only the card stays. */
static void power_cut(void)
{
  const unsigned long before = writes;
  OK(fx_media_abort(&g_sd_media));          /* drops FileX's state without any I/O */
  CHECK(writes == before);
  memset(&g_sd_media, 0, sizeof g_sd_media); memset(cache, 0, sizeof cache);
  memset(&g_sd_regular_log, 0, sizeof g_sd_regular_log); memset(&g_sd_launch_log, 0, sizeof g_sd_launch_log);
}

/* ---- Rows in the firmware's own format ---- */
typedef struct {
  uint64_t utc0, up0;      /* network time and uptime at the first row; utc0 0: local time */
  uint64_t raw, scalar;    /* last sequence numbers */
  uint64_t vb_up0, vb_seq;
  unsigned i;
  sd_raw_format_cache_t format;
} boot_t;
static int row(boot_t *b, char *out, int *anchor)
{
  const unsigned i = b->i++;
  const uint64_t up = b->up0 + i / 4U, utc = b->utc0 ? b->utc0 + i / 4U : 0U;
  *anchor = 1;
  if (i % 97U == 50U) {                       /* VB pressure: the VB's clock */
    *anchor = 0;
    char raw[12], psi[24]; snprintf(raw, sizeof raw, "%u", 1000U + i % 300U); sd_format_float(psi, 512.25f);
    return sd_format_csv_sensor_record(out, 384, utc ? utc - 3U : 0U, b->vb_up0 + i / 4U, "valve_pressure_psi",
                                       raw, psi, ++b->vb_seq);
  }
  if (i % 1009U == 700U) {                    /* calibration change, in-stream */
    *anchor = 0;
    return snprintf(out, 384, "# calibration,kg1000_slope=%u.5,kg1000_intercept=0,mcp_vref_v=2.4\r\n", i);
  }
  if (i % 23U == 11U) {                       /* 100 ms scalar row */
    char value[24]; sd_format_float(value, 1.25f + (float)(i % 50U));
    return sd_format_csv_record(out, 384, utc, up, "analog_in_1_v", value, ++b->scalar);
  }
  const unsigned channel = i % 3U;
  const uint64_t seq = ++b->raw;
  return sd_format_csv_raw_record(out, 384, utc, up, up * 1000U + (i * 250U) % 1000U, 1000000U,
      channel == 0U ? "kg1000_v" : channel == 1U ? "kg50_v" : "chamber_pressure_v", 0,
      (int32_t)(4000000 - (int32_t)(seq % 9000U) * 917), 0.123456789f + (float)(seq % 977U) * 1e-5f,
      12.3456789f + (float)(seq % 613U) * 0.01f, 25.0625f, 41234, seq, &b->format);
}

/* The bytes the log should hold: header, then rows. ends[k] is the end of
 * line k and anchors[k] whether it is a DAQ row (a recovery commit point). */
#define STREAM_MAX (12U * 1024U * 1024U)
#define LINES_MAX 200000U
static char *stream; static size_t stream_len, header_len;
static uint64_t ends[LINES_MAX]; static unsigned char anchors[LINES_MAX]; static unsigned lines;
static void build_stream(boot_t *b, size_t bytes)
{
  stream = malloc(STREAM_MAX); CHECK(stream);
  static const char header[] = SD_CSV_HEADER "# seds-sd,format=daq,version=5,board=DAQ\r\n";
  memcpy(stream, header, sizeof header - 1U); stream_len = header_len = sizeof header - 1U; lines = 0;
  while (stream_len < bytes) {
    int anchor; const int n = row(b, stream + stream_len, &anchor); CHECK(n > 0);
    stream_len += (size_t)n; ends[lines] = stream_len; anchors[lines++] = (unsigned char)anchor;
    CHECK(lines < LINES_MAX && stream_len + 512U < STREAM_MAX);
  }
}

/* ---- Older boot: its rows fill the clusters, then its file is deleted ---- */
static void seed_old_rows(const char *path, boot_t *old, size_t bytes)
{
  static char chunk[65536]; FX_FILE f; size_t used = 0, total = 0;
  OK(fx_file_create(&g_sd_media, (CHAR *)path)); OK(fx_file_open(&g_sd_media, &f, (CHAR *)path, FX_OPEN_FOR_WRITE));
  while (total < bytes) {
    int anchor; const int n = row(old, chunk + used, &anchor); used += (size_t)n;
    if (used > sizeof chunk - 512U) { OK(fx_file_write(&f, chunk, (ULONG)used)); total += used; used = 0; }
  }
  OK(fx_file_close(&f)); OK(fx_file_delete(&g_sd_media, (CHAR *)path)); OK(fx_media_flush(&g_sd_media));
  OK(fx_media_close(&g_sd_media)); mount();      /* the free-cluster search starts at the freed clusters */
}

/* ---- The writer's pattern (Core/Src/sd_card.c), on g_sd_regular_log ---- */
#define RESERVE (2UL * 1024UL * 1024UL)
#define LOW_WATER (256UL * 1024UL)
static FX_FILE *log_file = &g_sd_regular_log.file;
static unsigned char stage[16384]; static size_t staged, fed;
static int fat_flush_after_allocate = 1, head_flush = 1;
static int prealloc = 1;           /* 0: the build default, DAQ_SD_PREALLOCATE_ENABLE=0 */
static uint64_t card_end;          /* end of the last write that went to the card */
static void allocate(int at_sync)
{
  const ULONG64 offset = log_file->fx_file_current_file_offset;
  if (!prealloc) return;
  OK(fx_file_allocate(log_file, RESERVE));
  if (offset) { OK(fx_file_seek(log_file, 0)); OK(fx_file_extended_seek(log_file, offset)); }
  if (!at_sync && offset && fat_flush_after_allocate) OK(sd_media_flush_fat());
}
static void file_write(size_t n)
{
  const ULONG64 tail = log_file->fx_file_current_available_size - log_file->fx_file_current_file_offset;
  if (tail < n + LOW_WATER) allocate(0);
  const ULONG clusters = log_file->fx_file_total_clusters;
  OK(fx_file_write(log_file, stage, (ULONG)n));
  /* sd_log_flush: a write that linked new clusters puts the FAT on the card. */
  if (log_file->fx_file_total_clusters != clusters && fat_flush_after_allocate) OK(sd_media_flush_fat());
  memmove(stage, stage + n, staged - n); staged -= n;
  if (log_file->fx_file_current_file_offset % 512U == 0U) card_end = log_file->fx_file_current_file_offset;
}
static void write_sectors(void)   /* sd_log_flush_sectors */
{
  const ULONG64 offset = log_file->fx_file_current_file_offset;
  const size_t head = (size_t)((512U - offset % 512U) % 512U);
  if (head && staged > head + 512U) { file_write(head); if (head_flush) OK(sd_media_flush_fat()); }
  const size_t tail = (size_t)((log_file->fx_file_current_file_offset + staged) % 512U);
  if (staged > tail) file_write(staged - tail);
}
static void sync_log(void)        /* the periodic sync */
{
  if (staged) file_write(staged);
  const ULONG64 avail = log_file->fx_file_current_available_size, offset = log_file->fx_file_current_file_offset;
  if (prealloc && avail - offset < RESERVE) allocate(1);
  OK(fx_media_flush(&g_sd_media));
  card_end = log_file->fx_file_current_file_offset;
}
static void feed_to(size_t end)        /* whole rows, as the writer stages them */
{
  for (unsigned k = 0; k < lines; ++k) if (ends[k] >= end) { end = (size_t)ends[k]; break; }
  if (end > stream_len) end = stream_len;
  while (fed < end) {
    size_t n = end - fed; if (n > 200U) n = 200U;
    if (staged + n > sizeof stage) write_sectors();
    memcpy(stage + staged, stream + fed, n); staged += n; fed += n;
  }
}
static void open_log(const char *path, size_t header)
{
  OK(fx_file_create(&g_sd_media, (CHAR *)path));
  OK(fx_file_open(&g_sd_media, log_file, (CHAR *)path, FX_OPEN_FOR_WRITE));
  g_sd_regular_log.open = 1; allocate(0);
  feed_to(header); file_write(staged); OK(fx_media_flush(&g_sd_media));
}

/* ---- Checks after the cut ---- */
static ULONG64 recorded_size(const char *path)
{
  FX_FILE f; OK(fx_file_open(&g_sd_media, &f, (CHAR *)path, FX_OPEN_FOR_READ));
  const ULONG64 size = f.fx_file_current_file_size; OK(fx_file_close(&f)); return size;
}
/* Longest prefix of the stream that the card holds along the file's chain. */
static size_t card_prefix(const char *path)
{
  static char back[65536]; FX_FILE f; ULONG got; size_t at = 0;
  OK(fx_file_open(&g_sd_media, &f, (CHAR *)path, FX_OPEN_FOR_WRITE));
  f.fx_file_current_file_size = f.fx_file_current_available_size; OK(fx_file_seek(&f, 0));
  while (at < stream_len && fx_file_read(&f, back, sizeof back, &got) == FX_SUCCESS && got) {
    for (ULONG k = 0; k < got && at < stream_len; ++k, ++at) if (back[k] != stream[at]) goto out;
  }
out:
  f.fx_file_modified = FX_FALSE; (void)fx_file_close(&f); return at;
}
static uint64_t last_anchor_end(size_t limit)
{
  uint64_t end = 0;
  for (unsigned k = 0; k < lines && ends[k] <= limit; ++k) if (anchors[k]) end = ends[k];
  return end;
}
/* The recovered file is exactly a prefix of the stream: no foreign rows.
 * released: its clusters end with the size (no reserve left). */
static ULONG64 check_file_as(const char *path, UINT *attributes, int released)
{
  static char back[65536]; FX_FILE f; ULONG got; size_t at = 0;
  OK(fx_file_attributes_read(&g_sd_media, (CHAR *)path, attributes));
  OK(fx_file_open(&g_sd_media, &f, (CHAR *)path, FX_OPEN_FOR_READ));
  const ULONG64 size = f.fx_file_current_file_size;
  CHECK(size <= stream_len);
  CHECK(!released || f.fx_file_current_available_size == (size + 511U) / 512U * 512U ||
        f.fx_file_current_available_size <= size + (ULONG64)g_sd_media.fx_media_sectors_per_cluster * 512U);
  while (fx_file_read(&f, back, sizeof back, &got) == FX_SUCCESS && got) {
    CHECK(memcmp(back, stream + at, got) == 0); at += got;
  }
  CHECK(at == size); OK(fx_file_close(&f)); return size;
}
static ULONG64 check_file(const char *path, UINT *attributes) { return check_file_as(path, attributes, 1); }
/* After the stream ends on the card, the next bytes are the older boot's rows. */
static void check_foreign_rows_follow(const char *path, size_t prefix, const boot_t *old)
{
  static char back[8192]; FX_FILE f; ULONG got;
  OK(fx_file_open(&g_sd_media, &f, (CHAR *)path, FX_OPEN_FOR_WRITE));
  f.fx_file_current_file_size = f.fx_file_current_available_size;
  /* Without a reserve the chain can end right after the written rows. */
  if (f.fx_file_current_available_size < prefix + sizeof back) {
    f.fx_file_modified = FX_FALSE; (void)fx_file_close(&f); return;
  }
  OK(fx_file_extended_seek(&f, prefix)); OK(fx_file_read(&f, back, sizeof back - 1U, &got)); back[got] = 0;
  f.fx_file_modified = FX_FALSE; (void)fx_file_close(&f);
  char stamp[24]; snprintf(stamp, sizeof stamp, "\r\n%llu", (unsigned long long)(old->utc0 ? old->utc0 / 100000U : 0U));
  CHECK(strstr(back, "\r\n") != NULL && (old->utc0 == 0 || strstr(back, stamp) != NULL));
}

static const char *LOG = "/UTC/DAQ_1766400000000_000.CSV";
static boot_t new_boot(int local)
{
  boot_t b = {0}; b.utc0 = local ? 0U : 1766400000000ULL + 1000U; b.up0 = 61000U; b.raw = 180000U; b.scalar = 900U;
  b.vb_up0 = 7000U; b.vb_seq = 40U; return b;
}
/* An older boot of the same board, at the same uptime and with sequences that
 * continue the new file's: only its network time differs (40 minutes). */
static boot_t old_boot(const boot_t *now, unsigned skew_rows)
{
  boot_t b = *now; b.utc0 = now->utc0 ? now->utc0 - 2400000U : 0U; b.i = skew_rows;
  b.raw += skew_rows; b.scalar += skew_rows / 23U; return b;
}

static void scenario(const char *name, size_t total, size_t synced, int torn)
{
  boot_t b = new_boot(0), old = old_boot(&b, 0);
  OK(fx_directory_create(&g_sd_media, "/UTC"));
  seed_old_rows("/UTC/OLD.CSV", &old, total + 6U * 1024U * 1024U);
  build_stream(&b, total + 4096U);
  /* fx_file_write takes clusters from the free-cluster search start, which
   * FSINFO may put past the deleted file: start it at the old rows. */
  if (!prealloc) g_sd_media.fx_media_cluster_search_start = FX_FAT_ENTRY_START;
  open_log(LOG, header_len);
  for (size_t at = 4096; at < synced; at += 300000U) { feed_to(at < synced ? at : synced); sync_log(); }
  feed_to(synced); sync_log();
  const uint64_t size0 = card_end;
  feed_to(total);                             /* written after the last sync, never synced */
  const uint64_t written = card_end;
  CHECK(written > size0 + 1024U);
  if (torn && last_count > 2U) {               /* the last command reached the card only in part */
    const ULONG keep = last_count / 2U;
    memcpy(card + 512UL * (last_sector + keep), last_before + 512UL * keep, 512UL * (last_count - keep));
  }
  power_cut(); mount();
  CHECK(recorded_size(LOG) == size0);
  const size_t prefix = card_prefix(LOG);
  if (!torn) CHECK(prefix >= written);
  check_foreign_rows_follow(LOG, prefix, &old);
  sd_recover_log_tails();
  UINT attributes = 0; const ULONG64 size = check_file(LOG, &attributes);
  CHECK((attributes & FX_ARCHIVE) == 0);
  CHECK(size >= last_anchor_end(prefix));     /* every row that reached the card */
  CHECK(size <= prefix);
  CHECK(g_sd_tail_files == 1 && g_sd_tail_errors == 0 && g_sd_tail_bytes == size - size0);
  printf("%s size0=%llu written=%llu prefix=%llu recovered=%llu\n", name, (unsigned long long)size0,
         (unsigned long long)written, (unsigned long long)prefix, (unsigned long long)size);
  /* Mount again: nothing more to do, nothing changes. */
  const unsigned long before = writes;
  power_cut(); mount(); sd_recover_log_tails();
  CHECK(check_file(LOG, &attributes) == size && writes - before <= 1U);
  OK(fx_media_close(&g_sd_media));
}

/* A log cut 0.8 MB after its last sync, mounted again, ready for recovery. */
static uint64_t prepare_cut(const char *path, size_t total, size_t synced, size_t *expect)
{
  boot_t b = new_boot(0), old = old_boot(&b, 0);
  OK(fx_directory_create(&g_sd_media, "/UTC"));
  seed_old_rows("/UTC/OLD.CSV", &old, total + 3U * 1024U * 1024U);
  build_stream(&b, total + 4096U);
  open_log(path, header_len); feed_to(synced); sync_log();
  const uint64_t size0 = card_end;
  feed_to(total);
  power_cut(); mount();
  *expect = (size_t)last_anchor_end(card_prefix(path));
  CHECK(recorded_size(path) == size0 && *expect > size0);
  return size0;
}

/* The card goes away after `fail` commands of the recovery. The file never
 * shrinks below its recorded size, and with the card back the next boot
 * recovers all of it. */
static void pulled(long fail)
{
  size_t expect; const uint64_t size0 = prepare_cut(LOG, 1300000U, 500000U, &expect);
  const unsigned long before = ios;
  io_left = fail; sd_recover_log_tails(); io_left = -1;
  printf("pulled ios=%lu errors=%u\n", ios - before, g_sd_tail_errors);
  if (fail >= 0 && (unsigned long)fail < ios - before) CHECK(g_sd_tail_errors >= 1U);
  (void)fx_media_abort(&g_sd_media);
  memset(&g_sd_media, 0, sizeof g_sd_media); memset(cache, 0, sizeof cache);
  memset(&g_sd_regular_log, 0, sizeof g_sd_regular_log); memset(&g_sd_launch_log, 0, sizeof g_sd_launch_log);
  mount();
  UINT attributes; CHECK(check_file_as(LOG, &attributes, 0) >= size0);
  g_sd_tail_errors = 0; sd_recover_log_tails();
  CHECK(check_file(LOG, &attributes) == expect && (attributes & FX_ARCHIVE) == 0 && g_sd_tail_errors == 0);
}

int main(int argc, char **argv)
{
  CHECK(argc == 3 || argc == 4); fx_system_initialize();
  const int small = atoi(argv[2]);            /* 512-byte clusters; else the board's 32 KiB */
  card = mmap(NULL, CARD_SECTORS * 512UL, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  CHECK(card != MAP_FAILED);
  OK(fx_media_format(&g_sd_media, driver, FX_NULL, cache, sizeof cache, "SEDS_DAQ", 2, 512, 0, CARD_SECTORS, 512,
                     small ? 1 : 64, 255, 63));
  mount();
  const char *c = argv[1];
  if (!strcmp(c, "cut")) scenario(c, 5U * 1024U * 1024U + 777U, 2500000U, 0);
  else if (!strcmp(c, "pulled")) pulled(argc == 4 ? atol(argv[3]) : -1);
  else if (!strcmp(c, "boundary")) {          /* size on a cluster boundary, one more cluster linked, no rows in it */
    boot_t b = new_boot(0);
    OK(fx_directory_create(&g_sd_media, "/UTC"));
    build_stream(&b, 300000U);
    const ULONG cb = g_sd_media.fx_media_sectors_per_cluster * 512U;
    const size_t n = stream_len / cb * cb;
    OK(fx_file_create(&g_sd_media, (CHAR *)LOG));
    OK(fx_file_open(&g_sd_media, log_file, (CHAR *)LOG, FX_OPEN_FOR_WRITE)); g_sd_regular_log.open = 1;
    for (size_t at = 0; at < n; at += 16384U)
      OK(fx_file_write(log_file, stream + at, (ULONG)(n - at < 16384U ? n - at : 16384U)));
    OK(fx_media_flush(&g_sd_media));            /* the size on the card: n, a whole number of clusters */
    OK(fx_file_allocate(log_file, cb));          /* the next cluster linked, then power lost */
    log_file->fx_file_modified = FX_FALSE; OK(fx_media_flush(&g_sd_media));
    power_cut(); mount();
    CHECK(recorded_size(LOG) == n);
    sd_recover_log_tails();
    UINT attributes; CHECK(g_sd_tail_errors == 0U && g_sd_tail_files == 0U);
    CHECK(check_file(LOG, &attributes) == n && (attributes & FX_ARCHIVE) == 0);
    FX_FILE f; OK(fx_file_open(&g_sd_media, &f, (CHAR *)LOG, FX_OPEN_FOR_READ));
    CHECK(f.fx_file_current_available_size == n); OK(fx_file_close(&f));   /* the extra cluster released */
    power_cut(); mount(); sd_recover_log_tails(); CHECK(g_sd_tail_errors == 0U);
  }
  else if (!strcmp(c, "corrupt")) {           /* a broken chain: left alone, the other folders still recovered */
    size_t expect; const uint64_t size0 = prepare_cut(LOG, 1300000U, 500000U, &expect);
    boot_t b = new_boot(1);
    OK(fx_directory_create(&g_sd_media, "/NO_UTC"));
    FX_FILE f; ULONG next = 0;
    OK(fx_file_open(&g_sd_media, &f, (CHAR *)LOG, FX_OPEN_FOR_READ));
    const ULONG first = f.fx_file_first_physical_cluster; OK(fx_file_close(&f));
    OK(_fx_utility_FAT_entry_read(&g_sd_media, first, &next)); CHECK(next != first);
    OK(_fx_utility_FAT_entry_write(&g_sd_media, first, 1U));   /* points at a reserved cluster */
    OK(fx_media_flush(&g_sd_media));
    /* A second, healthy log with a tail, in /NO_UTC. */
    free(stream); build_stream(&b, 900000U);
    const char *path = "/NO_UTC/DAQ_60500_000.CSV";
    g_sd_regular_log.open = 0; memset(log_file, 0, sizeof *log_file); staged = fed = 0;
    open_log(path, header_len); feed_to(300000U); sync_log();
    const uint64_t local0 = card_end; feed_to(880000U);
    power_cut(); mount();
    const size_t local_expect = (size_t)last_anchor_end(card_prefix(path));
    UINT attributes;
    CHECK(fx_file_open(&g_sd_media, &f, (CHAR *)LOG, FX_OPEN_FOR_READ) == FX_FILE_CORRUPT);
    const unsigned long before = writes;
    sd_recover_log_tails();
    CHECK(g_sd_tail_errors == 1U && g_sd_tail_files == 1U);
    CHECK(check_file(path, &attributes) == local_expect && local_expect > local0);
    /* The broken log's entry is as it was: size and ARCHIVE. */
    OK(fx_file_attributes_read(&g_sd_media, (CHAR *)LOG, &attributes)); CHECK(attributes & FX_ARCHIVE);
    CHAR name[FX_MAX_LONG_NAME_LEN]; UINT a; ULONG size = 0; UINT y, mo, d, h, mi, se;
    OK(fx_directory_default_set(&g_sd_media, "/UTC"));
    OK(fx_directory_first_full_entry_find(&g_sd_media, name, &a, &size, &y, &mo, &d, &h, &mi, &se));
    while (strcmp(name, "DAQ_1766400000000_000.CSV") != 0)
      OK(fx_directory_next_full_entry_find(&g_sd_media, name, &a, &size, &y, &mo, &d, &h, &mi, &se));
    OK(fx_directory_default_set(&g_sd_media, FX_NULL));
    CHECK(size == size0 && writes > before);
  } else if (!strcmp(c, "full")) {            /* no free cluster left: recovery needs none, and frees the reserve */
    size_t expect; const uint64_t size0 = prepare_cut(LOG, 1300000U, 500000U, &expect);
    FX_FILE f; ULONG64 got = 1;
    OK(fx_file_create(&g_sd_media, "/FILL.BIN")); OK(fx_file_open(&g_sd_media, &f, "/FILL.BIN", FX_OPEN_FOR_WRITE));
    while (g_sd_media.fx_media_available_clusters && got)
      OK(fx_file_extended_best_effort_allocate(&f, (ULONG64)g_sd_media.fx_media_available_clusters *
             g_sd_media.fx_media_sectors_per_cluster * 512U, &got));
    OK(fx_file_close(&f)); OK(fx_media_flush(&g_sd_media));
    CHECK(g_sd_media.fx_media_available_clusters == 0U);
    sd_recover_log_tails();
    UINT attributes; CHECK(check_file(LOG, &attributes) == expect && expect > size0 && g_sd_tail_errors == 0U);
    CHECK(g_sd_media.fx_media_available_clusters > 0U);  /* the reserve past the rows is released */
  }
  else if (!strcmp(c, "torn")) scenario(c, 3U * 1024U * 1024U + 4321U, 1200000U, 1);
  else if (!strcmp(c, "short_default")) { prealloc = 0; scenario(c, 2520000U, 2500000U, 0); } /* within one cluster */
  else if (!strcmp(c, "cut_default")) { prealloc = 0; scenario(c, 5U * 1024U * 1024U + 777U, 2500000U, 0); }
  else if (!strcmp(c, "torn_default")) { prealloc = 0; scenario(c, 3U * 1024U * 1024U + 4321U, 1200000U, 1); }
  else if (!strcmp(c, "short")) scenario(c, 600000U, 400000U, 0);
  else if (!strcmp(c, "header_only")) scenario(c, 900000U, 0U, 0);
  else if (!strcmp(c, "no_fat_flush") || !strcmp(c, "no_fat_flush_default")) { /* the former writer: FAT only at the sync */
    prealloc = strcmp(c, "no_fat_flush_default") != 0;
    /* With 512-byte clusters FileX's small FAT cache writes some links out of
     * order; the chain the card holds then fails to open. Board cards use
     * 32 KiB clusters. */
    if (!prealloc && small) { puts("ok"); return 0; }
    boot_t b = new_boot(0), old = old_boot(&b, 0);
    OK(fx_directory_create(&g_sd_media, "/UTC"));
    seed_old_rows("/UTC/OLD.CSV", &old, 9U * 1024U * 1024U);
    build_stream(&b, 5U * 1024U * 1024U);
    fat_flush_after_allocate = 0;
    if (!prealloc) g_sd_media.fx_media_cluster_search_start = FX_FAT_ENTRY_START;
    open_log(LOG, header_len); feed_to(1000000U); sync_log();
    const uint64_t size0 = card_end;
    feed_to(5U * 1024U * 1024U - 1000U);
    const uint64_t written = card_end;
    power_cut(); mount();
    const size_t prefix = card_prefix(LOG);
    sd_recover_log_tails();
    UINT attributes; const ULONG64 size = check_file(LOG, &attributes);
    /* Rows in clusters the card's FAT does not link are gone (with 512-byte
     * clusters FileX's small FAT cache happens to write entries out early). */
    CHECK(g_sd_media.fx_media_sectors_per_cluster == 1U || (prefix < written && size < written - 512U * 1024U));
    printf("%s size0=%llu written=%llu recovered=%llu\n", c, (unsigned long long)size0,
           (unsigned long long)written, (unsigned long long)size);
  } else if (!strcmp(c, "no_head_flush")) {  /* the sync's partial sector rewrite left in the cache */
    boot_t b = new_boot(0), old = old_boot(&b, 0);
    OK(fx_directory_create(&g_sd_media, "/UTC"));
    seed_old_rows("/UTC/OLD.CSV", &old, 4U * 1024U * 1024U);
    build_stream(&b, 2U * 1024U * 1024U);
    head_flush = 0;
    open_log(LOG, header_len); feed_to(500000U); sync_log();
    const uint64_t size0 = card_end;
    CHECK(size0 % 512U != 0U);
    feed_to(1500000U);
    power_cut(); mount(); sd_recover_log_tails();
    /* Nothing comes back, unless FileX happened to evict the sector (with
     * 512-byte clusters its FAT reads cycle the small cache). */
    UINT attributes; const ULONG64 size = check_file(LOG, &attributes);
    CHECK(size == size0 || g_sd_media.fx_media_sectors_per_cluster == 1U);
  } else if (!strcmp(c, "local")) {           /* no UTC yet: /NO_UTC, local rows, uptime in the name */
    boot_t b = new_boot(1), old = b; old.up0 -= 20000U; old.raw -= 1000U;
    OK(fx_directory_create(&g_sd_media, "/NO_UTC"));
    seed_old_rows("/NO_UTC/OLD.CSV", &old, 4U * 1024U * 1024U);
    build_stream(&b, 2U * 1024U * 1024U);
    const char *path = "/NO_UTC/DAQ_60500_000.CSV";
    open_log(path, header_len); feed_to(300000U); sync_log();
    const uint64_t size0 = card_end;
    feed_to(1500000U);
    const uint64_t written = card_end;
    power_cut(); mount();
    const size_t prefix = card_prefix(path);
    sd_recover_log_tails();
    UINT attributes; const ULONG64 size = check_file(path, &attributes);
    CHECK(size >= last_anchor_end(prefix) && prefix >= written && size > size0);
  } else if (!strcmp(c, "clean")) {           /* a closed log is left alone */
    boot_t b = new_boot(0), old = old_boot(&b, 0);
    OK(fx_directory_create(&g_sd_media, "/UTC"));
    seed_old_rows("/UTC/OLD.CSV", &old, 4U * 1024U * 1024U);
    build_stream(&b, 1U * 1024U * 1024U);
    open_log(LOG, header_len); feed_to(stream_len); sync_log();
    OK(fx_file_truncate_release(log_file, (ULONG)log_file->fx_file_current_file_size));
    log_file->fx_file_dir_entry.fx_dir_entry_attributes &= (UCHAR)~FX_ARCHIVE;
    log_file->fx_file_modified = FX_TRUE; OK(fx_file_close(log_file)); OK(fx_media_flush(&g_sd_media));
    power_cut(); mount();
    const unsigned long before = writes;
    sd_recover_log_tails();
    UINT attributes; CHECK(check_file(LOG, &attributes) == stream_len && writes - before <= 1U);
    CHECK(g_sd_tail_files == 0 && g_sd_tail_errors == 0);
  } else if (!strcmp(c, "old_firmware")) {    /* closed, ARCHIVE still set: cleared, size kept */
    boot_t b = new_boot(0);
    OK(fx_directory_create(&g_sd_media, "/UTC"));
    build_stream(&b, 300000U);
    open_log(LOG, header_len); feed_to(stream_len); sync_log();
    OK(fx_file_truncate_release(log_file, (ULONG)log_file->fx_file_current_file_size));
    OK(fx_file_close(log_file)); OK(fx_media_flush(&g_sd_media));
    power_cut(); mount(); sd_recover_log_tails();
    UINT attributes; CHECK(check_file(LOG, &attributes) == stream_len && (attributes & FX_ARCHIVE) == 0);
    CHECK(g_sd_tail_files == 0 && g_sd_tail_errors == 0);
  } else return 2;
  puts("ok"); return 0;
}
'''


def production_code():
    text = (ROOT / 'Core/Src/sd_card.c').read_text()
    block = text[text.index('/* ---- Power-loss tail recovery'):text.index('/* ---- End of power-loss tail recovery ---- */')]
    flush = text.index('static UINT sd_media_flush_fat(void)\n{')
    return function(text[flush:], 'sd_media_flush_fat') + '\n' + block


class SdTailRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fx = filex_source()
        if fx is None:
            raise unittest.SkipTest('Configure a firmware build to fetch the pinned FileX source')
        cls.tmp = tempfile.TemporaryDirectory(prefix='daq-sd-tail-')
        cls.addClassCleanup(cls.tmp.cleanup)
        flags = ['-I', str(ROOT / 'Core/Inc'), '-I', str(fx / 'common/inc'), '-I', str(fx / 'ports/generic/inc'),
                 '-DFX_STANDALONE_ENABLE', '-DFX_INCLUDE_USER_DEFINE_FILE']
        sources = sorted(map(str, (fx / 'common/src').glob('*.c')))
        for start in range(0, len(sources), 32):   # at most four compilers at once
            procs = [subprocess.Popen(['cc', '-O1', '-w', *flags, '-c', *sources[i:i + 8]], cwd=cls.tmp.name)
                     for i in range(start, min(start + 32, len(sources)), 8)]
            for proc in procs:
                if proc.wait() != 0:
                    raise RuntimeError('FileX host build failed')
        objects = sorted(map(str, pathlib.Path(cls.tmp.name).glob('*.o')))
        cls.exe = os.path.join(cls.tmp.name, 'tail')
        subprocess.run(['cc', '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Wno-unused-function',
                        '-Wno-unused-parameter', '-Werror', *flags, '-x', 'c', '-', '-x', 'none', *objects,
                        '-o', cls.exe], input=HARNESS.replace('@CODE@', production_code()), text=True, check=True)

    def run_case(self, case, *extra):
        out = []
        for small in '01':
            with self.subTest(case=case, small_clusters=small, extra=extra):
                run = subprocess.run([self.exe, case, small, *extra], capture_output=True, text=True, timeout=120)
                self.assertEqual((run.returncode, run.stdout.splitlines()[-1:]), (0, ['ok']), run.stdout + run.stderr)
                out.append(run.stdout)
        return out

    def test_rows_written_after_the_last_sync_come_back_and_old_rows_do_not(self):
        # 2.6 MiB written after the last sync, across a reserve top-up, on
        # clusters holding an older boot's rows that continue its sequences.
        self.run_case('cut')

    def test_a_short_tail_and_a_log_that_was_never_synced_after_its_header(self):
        self.run_case('short')
        self.run_case('header_only')

    def test_without_preallocation_the_build_default(self):
        # The file grows a cluster at a time inside fx_file_write; each write
        # that linked a cluster is followed by the FAT.
        self.run_case('cut_default')
        # Rows past the size still in the last synced cluster: no new cluster.
        self.run_case('short_default')
        self.run_case('torn_default')

    def test_a_torn_last_write_keeps_every_row_before_the_tear(self):
        self.run_case('torn')

    def test_local_time_log_in_no_utc(self):
        self.run_case('local')

    def test_closed_logs_are_left_as_they_are(self):
        self.run_case('clean')
        self.run_case('old_firmware')

    def test_card_pulled_during_recovery(self):
        # Count the recovery's card commands, then pull the card after each
        # of a spread of them: the file keeps at least its recorded size, and
        # with the card back the next boot recovers all of it.
        run = subprocess.run([self.exe, 'pulled', '0', '-1'], capture_output=True, text=True, timeout=120)
        self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
        total = int(run.stdout.split('ios=')[1].split()[0])
        self.assertGreater(total, 5)
        points = sorted({0, 1, 2, 3, total - 2, total - 1} | set(range(0, total, max(1, total // 12))))
        for fail in points:
            self.run_case('pulled', str(fail))

    def test_size_on_a_cluster_boundary_with_a_further_cluster(self):
        # FileX stands on the next cluster when the size is a whole number of
        # clusters; recovery must still release it, not fail every boot.
        self.run_case('boundary')

    def test_broken_chain_is_left_alone_and_other_logs_recover(self):
        self.run_case('corrupt')

    def test_full_card(self):
        self.run_case('full')

    def test_without_the_head_sector_flush_nothing_comes_back(self):
        self.run_case('no_head_flush')

    def test_without_the_fat_flush_after_allocate_the_rows_past_the_old_chain_are_lost(self):
        self.run_case('no_fat_flush')
        self.run_case('no_fat_flush_default')


if __name__ == '__main__':
    unittest.main()
