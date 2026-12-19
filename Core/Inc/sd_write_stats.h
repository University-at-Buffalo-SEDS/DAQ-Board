#ifndef SD_WRITE_STATS_H
#define SD_WRITE_STATS_H
/* DAQ_SD_WRITE_STATS: why SD records were lost and how long the card made the
 * writer wait. 35 UInt32 words, little-endian, every five seconds beside
 * BOARD_HEALTH (docs/sd-write-path.md "Write statistics"). Every counter
 * counts since boot and wraps modulo 2^32.
 *
 * Raw ADC records (load cells, chamber PT, supply) are lost only at
 * enqueue, by one of the RAW_* causes; BOARD_HEALTH word 18 is their sum plus
 * RAW_UNFORMATTABLE. A latency is the elapsed HAL milliseconds of one call:
 * f_write is one fx_file_write of staged rows (cluster allocation included),
 * f_sync one fx_media_flush (FAT copies, FSINFO, directory entries and the
 * wait for the card to finish programming). */
#include <stdint.h>

#define SD_WRITE_STATS_VERSION 1U
#define SD_WRITE_STATS_WORDS 35U
#define SD_WRITE_STATS_BUCKETS 6U

enum {
  SD_WS_VERSION = 0,
  SD_WS_RAW_NOT_READY = 1,      /* refused before the SD services started */
  SD_WS_RAW_POOL_FULL = 2,      /* no free raw block: the writer fell behind */
  SD_WS_RAW_QUEUE_FULL = 3,     /* raw pointer queue full */
  SD_WS_RAW_OPTIONAL_SHED = 4,  /* optional channels shed at the backlog limit */
  SD_WS_RAW_UNFORMATTABLE = 5,  /* dequeued but could not be formatted */
  SD_WS_ROWS_REQUIRED_DROPPED = 6, /* required scalar rows (VB/chamber) */
  SD_WS_ROWS_OPTIONAL_DROPPED = 7, /* optional scalar/snapshot rows */
  SD_WS_PRESSURE_REFUSED = 8,   /* VB pressure records refused; the VB retries them */
  SD_WS_WRITE_ERRORS = 9,       /* failed FileX writes/flushes (retried) */
  SD_WS_DMA_ERRORS = 10,
  SD_WS_DMA_TIMEOUTS = 11,
  SD_WS_DMA_RECOVERIES = 12,    /* SDMMC resets; each forces card re-init */
  SD_WS_RAW_BACKLOG_PEAK = 13,  /* most raw records queued at once */
  SD_WS_RAW_BLOCKS = 14,        /* bits 0-15 peak raw blocks in use, 16-31 total */
  SD_WS_SYNCS = 15,             /* completed periodic/requested syncs */
  SD_WS_SYNCS_DEFERRED = 16,    /* periodic syncs postponed while catching up */
  SD_WS_WRITE_MAX_MS = 17,
  SD_WS_SYNC_MAX_MS = 18,
  SD_WS_OPEN_MAX_MS = 19,       /* longest log file create + open + header */
  SD_WS_WRITE_HIST = 20,        /* six f_write latency buckets */
  SD_WS_SYNC_HIST = 26,         /* six f_sync latency buckets */
  SD_WS_MOUNT_MS = 32,          /* last successful card init + mount, ms */
  SD_WS_READY_UPTIME_MS = 33,   /* uptime when logging first became ready; UINT32_MAX never */
  SD_WS_RAW_LOST_UNMOUNTED = 34 /* part of words 2-3 lost while no card was mounted */
};
_Static_assert(SD_WS_SYNC_HIST + SD_WRITE_STATS_BUCKETS == SD_WS_MOUNT_MS, "Write stats layout");
_Static_assert(SD_WS_RAW_LOST_UNMOUNTED + 1 == SD_WRITE_STATS_WORDS, "Write stats layout");

/* Bucket upper bounds (exclusive), ms: <10, 10-25, 25-50, 50-100, 100-250, >=250. */
static inline unsigned sd_write_stats_bucket(uint32_t ms)
{
  return ms < 10U ? 0U : ms < 25U ? 1U : ms < 50U ? 2U : ms < 100U ? 3U : ms < 250U ? 4U : 5U;
}

static inline void sd_write_stats_note(volatile uint32_t *histogram, volatile uint32_t *max, uint32_t ms)
{
  ++histogram[sd_write_stats_bucket(ms)];
  if (ms > *max) *max = ms;
}
#endif
