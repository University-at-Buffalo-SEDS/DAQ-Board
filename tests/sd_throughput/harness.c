/* SD logging throughput model: the production writer (Core/Src/sd_card.c),
 * the production IDMA adapter (Core/Src/sd_storage_io.c) and real FileX run on
 * the host against a virtual-time SD card. Producers offer raw ADC records and
 * the 10 Hz optional snapshot rows at fixed rates while the card injects long
 * busy stalls. (Load cells have no scalar SD rows; raw records are their copy.)
 *
 * Time is virtual and single-CPU. The writer is the lowest-priority thread:
 * its CPU work (charged per formatted record) is stretched by the share other
 * threads take, and it blocks during card transfers and busy time while the
 * producers keep running. Each write command costs a fixed card program time
 * plus a per-byte term; PROG_FIXED_US defaults to the 6 ms that reproduces the
 * bench (about 1.7k records/s accepted at 2410 offered with the 4 KiB writer).
 * That figure is fitted, not measured: tests/test_sd_throughput.py also runs a
 * 2-15 ms range. Not cycle accurate; no claim about any individual card.
 *
 * Power loss: the run also reports what a cut at any instant would lose
 * (loss_sync_*: back to the last synced size; loss_tail_*: back to what boot
 * tail recovery rebuilds), and POWER_CUT_MS cuts power for real, mounts again
 * and runs the production recovery. */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>

/* Writes FileX issues inside fx_media_flush (FAT copies, FSINFO, directory
 * entry) are the f_sync metadata writes; SYNC_STALL_* adds card busy time to
 * each of them. */
#include "fx_api.h"
UINT _fx_utility_FAT_entry_read(FX_MEDIA *media_ptr, ULONG cluster, ULONG *entry_ptr);
static uint8_t g_in_sync;
static UINT harness_media_flush(FX_MEDIA *media);
#undef fx_media_flush
#define fx_media_flush harness_media_flush
#include "sd_card.c"
#include "sd_storage_io.c"
#undef fx_media_flush
static void note_sync(uint64_t size);
static void note_linked(uint64_t available);
static UINT harness_media_flush(FX_MEDIA *media)
{
  /* A flush that writes the regular log's directory entry puts its size on
   * the card: that is the durable end of the file without tail recovery. */
  const uint8_t entry = g_sd_regular_log.open && g_sd_regular_log.file.fx_file_modified;
  g_in_sync = 1U;
#ifdef FX_DISABLE_ERROR_CHECKING
  const UINT status = _fx_media_flush(media);
#else
  const UINT status = _fxe_media_flush(media);
#endif
  g_in_sync = 0U;
  if (status == FX_SUCCESS && entry && !g_sd_regular_log.file.fx_file_modified)
    note_sync(g_sd_regular_log.file.fx_file_current_file_size);
  /* Every flush writes the whole FAT cache: the chain on the card then ends
   * at the file's allocated size. */
  if (status == FX_SUCCESS && g_sd_regular_log.open) note_linked(g_sd_regular_log.file.fx_file_current_available_size);
  return status;
}

#ifndef OFFER_RAW_HZ
#define OFFER_RAW_HZ 2410U
#endif
/* Optional snapshots per second (SD_OPTIONAL_SNAPSHOT_ROWS rows each). */
#ifndef OFFER_SCALAR_HZ
#define OFFER_SCALAR_HZ 10U
#endif
#ifndef STALL_MS
#define STALL_MS 400U
#endif
#ifndef STALL_PERIOD_MS
#define STALL_PERIOD_MS 4000U
#endif
#ifndef RUN_MS
#define RUN_MS 20000U
#endif
/* Card/bus model. 20 MHz 4-bit SDMMC = 10 bytes/us on the bus. */
#ifndef BUS_BYTES_PER_US
#define BUS_BYTES_PER_US 10U
#endif
#ifndef CMD_US
#define CMD_US 60U
#endif
#ifndef PROG_FIXED_US
#define PROG_FIXED_US 6000U
#endif
#ifndef PROG_BYTES_PER_US
#define PROG_BYTES_PER_US 10U
#endif
/* Writer CPU per formatted row and its share of the CPU while runnable. */
#ifndef RAW_RECORD_US
#define RAW_RECORD_US 40U
#endif
#ifndef CSV_ROW_US
#define CSV_ROW_US 60U
#endif
#ifndef WRITER_CPU_SHARE_PCT
#define WRITER_CPU_SHARE_PCT 70U
#endif
/* Extra card busy time for each f_sync metadata write, uniformly spread over
 * [SYNC_STALL_MIN_MS, SYNC_STALL_MAX_MS] (0 = none). */
#ifndef SYNC_STALL_MIN_MS
#define SYNC_STALL_MIN_MS 0U
#endif
#ifndef SYNC_STALL_MAX_MS
#define SYNC_STALL_MAX_MS SYNC_STALL_MIN_MS
#endif
/* Per-transfer firmware overhead (thread wake-ups, CMD13 polls, IRQ hand-off)
 * charged on every read and write command. */
#ifndef IO_OVERHEAD_US
#define IO_OVERHEAD_US 0U
#endif
/* Files already in /NO_UTC (one per earlier boot) before this boot's file is
 * created. Each is a real FileX long-name entry, as the firmware creates. */
#ifndef PREPOPULATE_FILES
#define PREPOPULATE_FILES 0U
#endif
/* 1: acquisition offers records from power-up, before the card is mounted
 * and the first file is open (the firmware's boot order). 0: the measured
 * load starts once the first file is open. */
#ifndef BOOT_LOAD
#define BOOT_LOAD 0U
#endif
/* Card identification time inside HAL_SD_Init (ACMD41 power-up loop). */
#ifndef CARD_INIT_MS
#define CARD_INIT_MS 0U
#endif
/* Power cut this long after the measured load starts (0: none): the card
 * keeps only writes whose programming finished, FileX state is dropped, and
 * the production mount runs again, tail recovery included. */
/* An earlier boot's log of this many MiB, left open by a power loss (ARCHIVE
 * set, a 2 MiB reserve past its size), for the boot-time recovery cost. */
#ifndef PREPOPULATE_OPEN_MB
#define PREPOPULATE_OPEN_MB 0U
#endif
#ifndef POWER_CUT_MS
#define POWER_CUT_MS 0U
#endif
#define CARD_SECTORS (UINT64_C(4) * 1024U * 1024U * 1024U / 512U)

TX_THREAD sd_writer_thread;
uint32_t g_model_primask;
SD_HandleTypeDef hsd1;
static SDMMC_TypeDef g_sdmmc;
static uint64_t g_now_us, g_end_us, g_offer_start_us, g_offer_stop_us;
static jmp_buf g_stop;
static uint8_t g_drained, g_warmup_sent;
static uint32_t g_backlog_peak;
static uint8_t *g_card;

/* Card state */
static uint64_t g_xfer_end_us, g_busy_until_us, g_next_stall_us;
static uint8_t g_xfer_pending, g_xfer_write;
static uint32_t g_cmd_writes, g_cmd_reads, g_sectors_written, g_stalls;
static uint32_t g_data_writes, g_data_sectors; /* outside fx_media_flush */
static uint32_t g_write_hist[8];
static uint64_t g_sync_seed = 1U;
static uint32_t g_sync_stalls;
static uint64_t g_log_open_us; /* sectors per write command: 1,2-7,8,9-15,16-31,32-63,64-127,128+ */

/* Producers */
static uint64_t g_next_raw_us, g_next_scalar_us, g_raw_offered, g_scalar_offered, g_raw_seq;
static uint64_t g_raw_credit_milli;
static uint32_t g_charged_raw, g_charged_csv;

/* ---- Loss window: what a power cut at time t would lose ----
 * Each raw record's capture time, each write command's end of programming
 * with the file bytes it carried, and each sync's directory size. Without
 * tail recovery the file ends at the last synced size; with it, at the end
 * of the bytes whose programming finished (the FAT is on the card first). */
typedef struct { uint64_t done_us; uint32_t sector, count; uint64_t size; uint8_t partial; } write_event_t;
typedef struct { uint64_t us, size; } sync_event_t;
static uint64_t *g_seq_us; static size_t g_seq_cap;
static write_event_t *g_writes; static size_t g_write_events, g_write_cap;
static sync_event_t g_syncs[4096]; static size_t g_sync_events;
static sync_event_t *g_links; static size_t g_link_events, g_link_cap;
static uint64_t g_cut_us;
static void note_sync(uint64_t size)
{
  if (g_sync_events < sizeof g_syncs / sizeof g_syncs[0]) g_syncs[g_sync_events++] = (sync_event_t){g_now_us, size};
}
static void note_linked(uint64_t available)
{
  if (g_link_events && g_links[g_link_events - 1U].size == available) return;
  if (g_link_events == g_link_cap) {
    g_link_cap = g_link_cap ? g_link_cap * 2U : 4096U;
    g_links = realloc(g_links, g_link_cap * sizeof *g_links);
    if (!g_links) abort();
  }
  g_links[g_link_events++] = (sync_event_t){g_now_us, available};
}
static void note_write(uint32_t sector, uint32_t count, uint64_t done_us)
{
  if (g_write_events == g_write_cap) {
    g_write_cap = g_write_cap ? g_write_cap * 2U : 65536U;
    g_writes = realloc(g_writes, g_write_cap * sizeof *g_writes);
    if (!g_writes) abort();
  }
  /* Writes inside a flush come from FileX's cache: a partial sector holds
   * file bytes only up to the current size. */
  g_writes[g_write_events++] = (write_event_t){done_us, sector, count,
      g_sd_regular_log.open ? g_sd_regular_log.file.fx_file_current_file_size : 0U, g_in_sync};
}
/* The last few writes' previous card content, to undo those a cut interrupts. */
static uint8_t g_undo[4][64U * 512U]; static uint32_t g_undo_sector[4], g_undo_count[4];
static uint64_t g_undo_done[4]; static unsigned g_undo_next;

static void producers_until(uint64_t t);
static void maybe_start(void);
static void advance_to(uint64_t t)
{
  maybe_start();
  if (t <= g_now_us) return;
  if (g_cut_us && t >= g_cut_us && g_now_us < g_cut_us) {
    producers_until(g_cut_us); g_now_us = g_cut_us; longjmp(g_stop, 3);
  }
  producers_until(t);
  g_now_us = t;
  if (g_now_us >= g_end_us) longjmp(g_stop, 1);
}
static void advance(uint64_t us) { advance_to(g_now_us + us); }

/* Charge the writer's formatting CPU since the last observation point. */
static void settle_cpu(void)
{
  if (g_model_primask) return;
  const uint32_t raw = g_sd_raw_records_written_count, csv = g_sd_csv_rows_written_count;
  const uint64_t work = (uint64_t)(raw - g_charged_raw) * RAW_RECORD_US +
      (uint64_t)(csv - g_charged_csv) * CSV_ROW_US;
  g_charged_raw = raw; g_charged_csv = csv;
  if (work) advance(work * 100U / WRITER_CPU_SHARE_PCT);
}

uint32_t HAL_GetTick(void) { settle_cpu(); return (uint32_t)(g_now_us / 1000U); }
uint64_t board_uptime_ticks(void) { return g_now_us / 1000U; }
ULONG tx_time_get(void) { settle_cpu(); return (ULONG)(g_now_us / 1000U); }
TX_THREAD *tx_thread_identify(void) { return &sd_writer_thread; }
UINT tx_thread_sleep(ULONG ticks)
{
  settle_cpu();
  if (ticks == 1U && g_drained && !g_sd_io_active && !g_xfer_pending) longjmp(g_stop, 2);
  /* ThreadX wakes on a tick boundary: sleep(1) ends at the next tick. */
  advance_to((g_now_us / 1000U + ticks) * 1000U);
  return TX_SUCCESS;
}

/* ---- ThreadX objects (single CPU, never contended) ---- */
UINT tx_queue_create(TX_QUEUE *q, CHAR *name, UINT size, VOID *start, ULONG bytes)
{
  (void)name; q->tx_queue_message_size = size;
  q->tx_queue_start = start; q->tx_queue_capacity = (UINT)(bytes / (size * sizeof(ULONG)));
  q->tx_queue_end = q->tx_queue_start + q->tx_queue_capacity * size;
  q->tx_queue_read = q->tx_queue_write = q->tx_queue_start; q->tx_queue_enqueued = 0U;
  return TX_SUCCESS;
}
UINT tx_queue_send(TX_QUEUE *q, VOID *message, ULONG wait)
{
  (void)wait;
  if (q->tx_queue_enqueued == q->tx_queue_capacity) return TX_QUEUE_FULL;
  memcpy(q->tx_queue_write, message, q->tx_queue_message_size * sizeof(ULONG));
  q->tx_queue_write += q->tx_queue_message_size;
  if (q->tx_queue_write == q->tx_queue_end) q->tx_queue_write = q->tx_queue_start;
  ++q->tx_queue_enqueued; return TX_SUCCESS;
}
UINT tx_queue_receive(TX_QUEUE *q, VOID *message, ULONG wait)
{
  (void)wait;
  if (!q->tx_queue_enqueued) return TX_QUEUE_EMPTY;
  memcpy(message, q->tx_queue_read, q->tx_queue_message_size * sizeof(ULONG));
  q->tx_queue_read += q->tx_queue_message_size;
  if (q->tx_queue_read == q->tx_queue_end) q->tx_queue_read = q->tx_queue_start;
  --q->tx_queue_enqueued; return TX_SUCCESS;
}
/* Block count follows ThreadX on Cortex-M: one 4-byte owner word per block.
 * Each host block carries its owning pool in a 16-byte header. */
UINT tx_block_pool_create(TX_BLOCK_POOL *p, CHAR *name, ULONG block, VOID *start, ULONG bytes)
{
  (void)name; (void)start; block = (block + 3U) & ~3UL;
  p->tx_block_pool_size = bytes; p->tx_block_pool_block_size = block;
  p->tx_block_pool_total = p->tx_block_pool_available = (UINT)(bytes / (block + 4U));
  p->free_list = calloc(p->tx_block_pool_total, sizeof(*p->free_list));
  for (UINT i = 0; i < p->tx_block_pool_total; ++i) {
    UCHAR *raw = malloc(block + 16U);
    *(TX_BLOCK_POOL **)(void *)raw = p; p->free_list[i] = raw + 16U;
  }
  p->free_top = p->tx_block_pool_total;
  return TX_SUCCESS;
}
UINT tx_block_allocate(TX_BLOCK_POOL *p, VOID **block, ULONG wait)
{
  (void)wait;
  if (!p->free_top) return TX_NO_MEMORY;
  *block = p->free_list[--p->free_top]; --p->tx_block_pool_available;
  return TX_SUCCESS;
}
UINT tx_block_release(VOID *block)
{
  TX_BLOCK_POOL *p = *(TX_BLOCK_POOL **)(void *)((UCHAR *)block - 16U);
  p->free_list[p->free_top++] = block; ++p->tx_block_pool_available;
  return TX_SUCCESS;
}
UINT tx_event_flags_create(TX_EVENT_FLAGS_GROUP *g, CHAR *name) { (void)name; g->flags = 0U; return TX_SUCCESS; }
UINT tx_event_flags_set(TX_EVENT_FLAGS_GROUP *g, ULONG flags, UINT option)
{ (void)option; g->flags |= flags; return TX_SUCCESS; }
static void card_complete_transfer(void);
UINT tx_event_flags_get(TX_EVENT_FLAGS_GROUP *g, ULONG requested, UINT option, ULONG *actual, ULONG wait)
{
  if (!(g->flags & requested) && wait != TX_NO_WAIT) {
    settle_cpu();
    card_complete_transfer(); /* Only the IDMA wait blocks on an event group. */
  }
  if (!(g->flags & requested)) return TX_NO_EVENTS;
  *actual = g->flags & requested;
  if (option == TX_OR_CLEAR) g->flags &= ~requested;
  return TX_SUCCESS;
}

/* ---- SD card ---- */
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *h)
{
  if (CARD_INIT_MS) advance((uint64_t)CARD_INIT_MS * 1000U);
  h->Instance = &g_sdmmc; h->State = HAL_SD_STATE_READY; h->ErrorCode = 0U;
  h->SdCard.LogBlockNbr = (uint32_t)CARD_SECTORS; h->SdCard.LogBlockSize = 512U;
  h->CID[0] = 0x1234U;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *h) { h->State = HAL_SD_STATE_RESET; return HAL_OK; }
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef *h, uint32_t w) { (void)h; (void)w; return HAL_OK; }
HAL_StatusTypeDef HAL_SD_GetCardInfo(SD_HandleTypeDef *h, HAL_SD_CardInfoTypeDef *info) { *info = h->SdCard; return HAL_OK; }
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *h)
{
  (void)h; settle_cpu(); advance(CMD_US);
  return g_now_us < g_busy_until_us ? HAL_SD_CARD_PROGRAMMING : HAL_SD_CARD_TRANSFER;
}
static uint32_t write_bucket(uint32_t n)
{
  return n == 1 ? 0 : n < 8 ? 1 : n == 8 ? 2 : n < 16 ? 3 : n < 32 ? 4 : n < 64 ? 5 : n < 128 ? 6 : 7;
}
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef *h, uint8_t *data, uint32_t sector, uint32_t count)
{
  (void)h;
  if ((uint64_t)sector + count > CARD_SECTORS || g_xfer_pending) return HAL_ERROR;
  if (count <= 64U) {
    const unsigned u = g_undo_next++ % 4U;
    memcpy(g_undo[u], g_card + (uint64_t)sector * 512U, (size_t)count * 512U);
    g_undo_sector[u] = sector; g_undo_count[u] = count;
  }
  memcpy(g_card + (uint64_t)sector * 512U, data, (size_t)count * 512U);
  g_xfer_end_us = g_now_us + CMD_US + IO_OVERHEAD_US + (uint64_t)count * 512U / BUS_BYTES_PER_US;
  uint64_t busy = PROG_FIXED_US + (uint64_t)count * 512U / PROG_BYTES_PER_US;
  if (g_in_sync && SYNC_STALL_MAX_MS != 0U) {
    g_sync_seed = g_sync_seed * 6364136223846793005ULL + 1442695040888963407ULL;
    const uint32_t spread = SYNC_STALL_MAX_MS - SYNC_STALL_MIN_MS + 1U;
    const uint32_t ms = SYNC_STALL_MIN_MS + (uint32_t)((g_sync_seed >> 33) % spread);
    busy += (uint64_t)ms * 1000U; ++g_sync_stalls;
  }
  if (g_next_stall_us && g_now_us >= g_next_stall_us) {
    busy += (uint64_t)STALL_MS * 1000U; ++g_stalls;
    g_next_stall_us += (uint64_t)STALL_PERIOD_MS * 1000U;
  }
  g_busy_until_us = g_xfer_end_us + busy;
  if (count <= 64U) g_undo_done[(g_undo_next - 1U) % 4U] = g_busy_until_us;
  note_write(sector, count, g_busy_until_us);
  g_xfer_pending = 1U; g_xfer_write = 1U;
  ++g_cmd_writes; g_sectors_written += count; ++g_write_hist[write_bucket(count)];
  if (!g_in_sync) { ++g_data_writes; g_data_sectors += count; }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef *h, uint8_t *data, uint32_t sector, uint32_t count)
{
  (void)h;
  if ((uint64_t)sector + count > CARD_SECTORS || g_xfer_pending) return HAL_ERROR;
  memcpy(data, g_card + (uint64_t)sector * 512U, (size_t)count * 512U);
  g_xfer_end_us = g_now_us + CMD_US + IO_OVERHEAD_US + (uint64_t)count * 512U / BUS_BYTES_PER_US;
  g_xfer_pending = 1U; g_xfer_write = 0U; ++g_cmd_reads;
  return HAL_OK;
}
static void card_complete_transfer(void)
{
  if (!g_xfer_pending) return;
  advance_to(g_xfer_end_us);
  sd_storage_io_irq();
}
void HAL_SD_IRQHandler(SD_HandleTypeDef *h)
{
  if (!g_xfer_pending) return;
  g_xfer_pending = 0U;
  if (g_xfer_write) HAL_SD_TxCpltCallback(h); else HAL_SD_RxCpltCallback(h);
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { (void)irq; }
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { (void)irq; }

/* ---- Board services the writer reads ---- */
daq_calibration_t daq_calibration_current(void) { return g_sd_calibration; }
/* The SD transfer service is telemetry-only: compiled out of this model. */

/* ---- Producers: the acquisition thread every 2 ms, loadcell rows at 250 Hz each ---- */
static const uint8_t k_channels[] = {0U, 1U, 6U, 9U, 2U, 3U};
static void offer_raw(uint64_t t)
{
  g_raw_credit_milli += (uint64_t)OFFER_RAW_HZ * DAQ_ACQUISITION_PERIOD_MS;
  uint16_t count = (uint16_t)(g_raw_credit_milli / 1000U);
  g_raw_credit_milli -= (uint64_t)count * 1000U;
  if (!count) return;
  sd_raw_adc_record_t batch[SD_RAW_BATCH_MAX];
  if (count > SD_RAW_BATCH_MAX) count = SD_RAW_BATCH_MAX;
  for (uint16_t i = 0; i < count; ++i) {
    const uint64_t seq = ++g_raw_seq;
    if (seq < g_seq_cap) g_seq_us[seq] = t;
    batch[i] = (sd_raw_adc_record_t){0U, (uint32_t)(t / 1000U), (uint32_t)seq,
        (int32_t)(4123456 - (int32_t)(seq % 9000U) * 917), 0.123456789f + (float)(seq % 977U) * 1.0e-5f,
        12.3456789f + (float)(seq % 613U) * 0.01f, 25.0625f, 41234, k_channels[seq % sizeof k_channels],
        0 /* in range */, (uint16_t)((t + seq * 333U) % 1000U)};
  }
  g_raw_offered += count;
  if (sd_raw_backlog_records() > g_backlog_peak) g_backlog_peak = sd_raw_backlog_records();
  (void)sd_card_enqueue_raw_adc_samples(batch, count, &g_sd_calibration);
}
static void producers_until(uint64_t t)
{
  if (!g_offer_start_us) return;
  const uint64_t saved_now = g_now_us;
  while (1) {
    const uint64_t next = g_next_raw_us < g_next_scalar_us ? g_next_raw_us : g_next_scalar_us;
    if (next > t || next >= g_offer_stop_us) break;
    g_now_us = next > saved_now ? next : saved_now;
    const uint32_t mask = g_model_primask; g_model_primask = 0U;
    if (next == g_next_raw_us) {
      offer_raw(next); g_next_raw_us += DAQ_ACQUISITION_PERIOD_MS * 1000U;
    } else {
      const uint64_t period = 1000000U / (OFFER_SCALAR_HZ ? OFFER_SCALAR_HZ : 1U);
      float values[SD_OPTIONAL_SNAPSHOT_ROWS];
      for (unsigned i = 0U; i < SD_OPTIONAL_SNAPSHOT_ROWS; ++i) values[i] = 12.5f + (float)i * 0.25f;
      (void)sd_card_enqueue_optional_snapshot(values, g_now_us / 1000U, &g_sd_calibration);
      g_scalar_offered += SD_OPTIONAL_SNAPSHOT_ROWS; g_next_scalar_us += period;
    }
    g_model_primask = mask;
  }
  g_now_us = saved_now;
}

/* ---- Verification of the bytes on the card through FileX ---- */
static uint64_t *g_row_end, *g_row_seq; static size_t g_rows_kept;
static int verify_log(uint64_t *rows, uint64_t *raw_rows, uint64_t *bad)
{
  FX_FILE file; ULONG got; uint64_t at = 0U;
  g_rows_kept = 0U;
  if (fx_file_open(&g_sd_media, &file, g_sd_regular_log.name, FX_OPEN_FOR_READ) != FX_SUCCESS) return -1;
  static char chunk[65536]; char line[1024]; size_t used = 0U; uint64_t expect = 1U;
  *rows = *raw_rows = *bad = 0U;
  uint8_t header = 1U;
  /* The SEDS-SD format block follows the column header byte for byte. */
  static const char format_block[] = SD_FORMAT_BLOCK; size_t format_at = 0U;
  while (fx_file_read(&file, chunk, sizeof chunk, &got) == FX_SUCCESS && got) {
    for (ULONG i = 0; i < got; ++i, ++at) {
      if (used + 1U >= sizeof line) { ++*bad; used = 0U; continue; }
      line[used++] = chunk[i];
      if (chunk[i] != '\n') continue;
      line[used] = '\0'; used = 0U;
      if (header) { header = 0U; if (strcmp(line, SD_CSV_HEADER) != 0) ++*bad; continue; }
      if (format_at < sizeof format_block - 1U) {
        const size_t n = strlen(line);
        if (strncmp(line, format_block + format_at, n) != 0) ++*bad;
        format_at += n; continue;
      }
      if (line[0] == '#') continue;
      ++*rows;
      if (strlen(line) < 3 || line[strlen(line) - 2] != '\r') { ++*bad; continue; }
      unsigned commas = 0U; for (char *p = line; *p; ++p) commas += *p == ',';
      if (commas != 12U) { ++*bad; continue; }
      if (strstr(line, ",\"")) continue; /* scalar rows quote their value */
      /* Raw rows keep their acquisition sequence in the final column. */
      const char *last = strrchr(line, ',');
      const uint64_t seq = strtoull(last + 1, NULL, 10);
      ++*raw_rows;
      if (g_rows_kept < g_seq_cap) { g_row_end[g_rows_kept] = at + 1U; g_row_seq[g_rows_kept++] = seq; }
      if (seq < expect) ++*bad; /* duplicated or reordered */
      expect = seq + 1U;
    }
  }
  if (used) ++*bad; /* torn final line */
  /* Optional copy of the exact bytes for format comparison. */
  const char *dump = getenv("SD_THROUGHPUT_DUMP");
  if (dump && fx_file_seek(&file, 0U) == FX_SUCCESS) {
    FILE *out = fopen(dump, "wb");
    while (out && fx_file_read(&file, chunk, sizeof chunk, &got) == FX_SUCCESS && got) fwrite(chunk, 1U, got, out);
    if (out) fclose(out);
  }
  (void)fx_file_close(&file);
  return 0;
}

static uint32_t g_raw_dropped0, g_line_dropped0, g_raw_enq0, g_drain_flush;
static uint64_t g_drained_us;
static void maybe_start(void)
{
  if (!g_log_open_us && g_sd_regular_log.open) g_log_open_us = g_now_us ? g_now_us : 1U;
  if (BOOT_LOAD && !g_offer_start_us) {
    /* Power-up: acquisition runs before the card is mounted. */
    g_offer_start_us = g_now_us ? g_now_us : 1U;
    g_offer_stop_us = g_offer_start_us + (uint64_t)RUN_MS * 1000U;
    g_next_raw_us = g_next_scalar_us = g_offer_start_us;
    if (!OFFER_SCALAR_HZ) g_next_scalar_us = UINT64_MAX;
    if (STALL_MS) g_next_stall_us = g_offer_start_us + (uint64_t)STALL_PERIOD_MS * 1000U / 2U;
    g_warmup_sent = 1U;
  }
  /* Warm-up: one row opens the session file (and, on this freshly formatted
   * card, creates its directory: a one-time 64-sector cluster clear). The
   * measured load starts once that file is open, as on a provisioned card. */
  if (!g_offer_start_us && g_sd_ready && !g_warmup_sent) {
    g_warmup_sent = 1U;
    const uint32_t mask = g_model_primask; g_model_primask = 0U;
    (void)sd_card_enqueue_csv_row("valve_pressure_psi", g_now_us / 1000U, 1.0f, &g_sd_calibration);
    g_model_primask = mask;
  }
  if (!g_offer_start_us && g_sd_ready && g_sd_regular_log.open && g_sd_queue.tx_queue_enqueued == 0U) {
    g_offer_start_us = g_now_us + 100000U;
    g_offer_stop_us = g_offer_start_us + (uint64_t)RUN_MS * 1000U;
    g_next_raw_us = g_next_scalar_us = g_offer_start_us;
    if (!OFFER_SCALAR_HZ) g_next_scalar_us = UINT64_MAX;
    if (STALL_MS) g_next_stall_us = g_offer_start_us + (uint64_t)STALL_PERIOD_MS * 1000U / 2U;
    if (POWER_CUT_MS) g_cut_us = g_offer_start_us + (uint64_t)POWER_CUT_MS * 1000U;
    g_raw_dropped0 = g_sd_raw_records_dropped_count; g_line_dropped0 = g_sd_line_drop_count;
    g_raw_enq0 = g_sd_raw_records_enqueued_count;
  }
  if (g_offer_start_us && g_now_us >= g_offer_stop_us && !g_drained) {
    const uint8_t empty = g_sd_raw_queue.tx_queue_enqueued == 0U && !g_sd_raw_pending &&
        g_sd_queue.tx_queue_enqueued == 0U && !g_sd_line_pending &&
        g_sd_raw_records_enqueued_count == g_sd_raw_records_written_count + g_sd_raw_records_io_lost_count;
    if (empty && !g_drained_us) { g_drained_us = g_now_us; g_drain_flush = g_sd_flush_count; }
    if (g_drained_us && g_sd_flush_count > g_drain_flush + 1U) g_drained = 1U;
  }
}

/* Provision the card before power-up, as an earlier boot left it: the same
 * format parameters as sd_format_and_mark, the marker, the volume label and
 * PREPOPULATE_FILES earlier boot files in /NO_UTC. Instant (no virtual time). */
static VOID setup_driver(FX_MEDIA *media)
{
  const uint64_t sector = (uint64_t)media->fx_media_driver_logical_sector + media->fx_media_hidden_sectors;
  const size_t bytes = (size_t)media->fx_media_driver_sectors * 512U;
  media->fx_media_driver_status = FX_SUCCESS;
  switch (media->fx_media_driver_request) {
    case FX_DRIVER_READ: memcpy(media->fx_media_driver_buffer, g_card + sector * 512U, bytes); break;
    case FX_DRIVER_WRITE: memcpy(g_card + sector * 512U, media->fx_media_driver_buffer, bytes); break;
    case FX_DRIVER_BOOT_READ: memcpy(media->fx_media_driver_buffer, g_card, 512U); break;
    case FX_DRIVER_BOOT_WRITE: memcpy(g_card, media->fx_media_driver_buffer, 512U); break;
    default: break;
  }
}
static int provision_card(unsigned files)
{
  static FX_MEDIA media; static UCHAR cache[8U * 512U]; FX_FILE file;
  static const char marker[] = "SEDS DAQ FAT volume v1\r\n";
  fx_system_initialize();
  if (fx_media_format(&media, setup_driver, FX_NULL, cache, sizeof cache, "SEDS_DAQ", 2U, 512U, 0U,
                      (ULONG)CARD_SECTORS, 512U, 64U, 255U, 63U) != FX_SUCCESS ||
      fx_media_open(&media, "setup", setup_driver, FX_NULL, cache, sizeof cache) != FX_SUCCESS ||
      fx_media_volume_set(&media, "SEDS_DAQ") != FX_SUCCESS ||
      fx_file_create(&media, SD_PROVISION_MARKER) != FX_SUCCESS ||
      fx_file_open(&media, &file, SD_PROVISION_MARKER, FX_OPEN_FOR_WRITE) != FX_SUCCESS ||
      fx_file_write(&file, (VOID *)marker, sizeof marker - 1U) != FX_SUCCESS ||
      fx_file_close(&file) != FX_SUCCESS) return -1;
  if (files && fx_directory_create(&media, "/NO_UTC") != FX_SUCCESS) return -1;
  for (unsigned i = 0U; i < files; ++i) {
    char name[64];
    snprintf(name, sizeof name, "/NO_UTC/DAQ_%u_000.CSV", 1500U + i * 7U);
    if (fx_file_create(&media, name) != FX_SUCCESS) return -1;
  }
  if (PREPOPULATE_OPEN_MB) {
    static const char path[] = "/UTC/DAQ_1766400000000_000.CSV";
    if (fx_directory_create(&media, "/UTC") != FX_SUCCESS || fx_file_create(&media, (CHAR *)path) != FX_SUCCESS ||
        fx_file_open(&media, &file, (CHAR *)path, FX_OPEN_FOR_WRITE) != FX_SUCCESS ||
        fx_file_allocate(&file, (ULONG)PREPOPULATE_OPEN_MB * 1024U * 1024U) != FX_SUCCESS) return -1;
    /* The size its last sync wrote; ARCHIVE is still set from the create. */
    file.fx_file_current_file_size = (ULONG64)(PREPOPULATE_OPEN_MB - 2U) * 1024U * 1024U + 4321U;
    file.fx_file_modified = FX_TRUE;
    if (fx_file_close(&file) != FX_SUCCESS) return -1;
  }
  return fx_media_close(&media) == FX_SUCCESS ? 0 : -1;
}

/* ---- Loss window analysis ---- */
static int32_t *g_cluster_index; static ULONG g_index_clusters;
static void map_chain(void)
{
  g_index_clusters = g_sd_media.fx_media_total_clusters + FX_FAT_ENTRY_START;
  free(g_cluster_index); g_cluster_index = malloc(g_index_clusters * sizeof *g_cluster_index);
  if (!g_cluster_index) abort();
  for (ULONG c = 0U; c < g_index_clusters; ++c) g_cluster_index[c] = -1;
  FX_FILE file;
  if (fx_file_open(&g_sd_media, &file, g_sd_regular_log.name, FX_OPEN_FOR_READ) != FX_SUCCESS) return;
  ULONG cluster = file.fx_file_first_physical_cluster; int32_t k = 0;
  while (cluster >= FX_FAT_ENTRY_START && cluster < g_index_clusters) {
    ULONG next = 0U;
    g_cluster_index[cluster] = k++;
    if (_fx_utility_FAT_entry_read(&g_sd_media, cluster, &next) != FX_SUCCESS || next == cluster) break;
    cluster = next;
  }
  (void)fx_file_close(&file);
}
static uint64_t file_offset(uint32_t sector)
{
  const uint64_t logical = sector - g_sd_media.fx_media_hidden_sectors, start = g_sd_media.fx_media_data_sector_start;
  const ULONG spc = g_sd_media.fx_media_sectors_per_cluster;
  if (logical < start || !g_cluster_index) return UINT64_MAX;
  const uint64_t relative = logical - start, cluster = relative / spc + FX_FAT_ENTRY_START;
  if (cluster >= g_index_clusters || g_cluster_index[cluster] < 0) return UINT64_MAX;
  return ((uint64_t)g_cluster_index[cluster] * spc + relative % spc) * 512U;
}
/* Durable end of the file at t: last synced size, and end of programmed bytes. */
static void durable_at(uint64_t t, uint64_t *synced, uint64_t *programmed)
{
  uint64_t linked = 0U;
  *synced = *programmed = 0U;
  for (size_t i = 0U; i < g_sync_events && g_syncs[i].us <= t; ++i) *synced = g_syncs[i].size;
  for (size_t i = 0U; i < g_link_events && g_links[i].us <= t; ++i) linked = g_links[i].size;
  for (size_t i = 0U; i < g_write_events && g_writes[i].done_us <= t; ++i) {
    const uint64_t at = file_offset(g_writes[i].sector);
    if (at == UINT64_MAX) continue;
    uint64_t end = at + (uint64_t)g_writes[i].count * 512U;
    if (g_writes[i].partial && end > g_writes[i].size) end = g_writes[i].size;
    if (end > *programmed) *programmed = end;
  }
  /* Bytes in clusters the card's FAT does not link yet cannot be read back. */
  if (*programmed > linked) *programmed = linked;
}
static size_t rows_within(uint64_t end)
{
  size_t lo = 0U, hi = g_rows_kept;
  while (lo < hi) { const size_t mid = (lo + hi) / 2U; if (g_row_end[mid] <= end) lo = mid + 1U; else hi = mid; }
  return lo;
}
static int cmp_u64(const void *a, const void *b)
{ const uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b; return x < y ? -1 : x > y; }
static void report_window(const char *name, uint64_t *ms, uint64_t *records, size_t n)
{
  uint64_t sum = 0U, rsum = 0U, rmax = 0U;
  for (size_t i = 0U; i < n; ++i) { sum += ms[i]; rsum += records[i]; if (records[i] > rmax) rmax = records[i]; }
  qsort(ms, n, sizeof *ms, cmp_u64);
  printf("loss_%s_ms_max=%llu loss_%s_ms_p99=%llu loss_%s_ms_mean=%.1f loss_%s_records_max=%llu loss_%s_records_mean=%.1f\n",
         name, (unsigned long long)(n ? ms[n - 1U] : 0U), name, (unsigned long long)(n ? ms[n * 99U / 100U] : 0U),
         name, n ? (double)sum / (double)n : 0.0, name, (unsigned long long)rmax, name, n ? (double)rsum / (double)n : 0.0);
}
/* Every 1 ms of the measured load (after its first second): the age of the
 * newest raw record a cut would keep, and how many offered records it loses. */
static void loss_window(void)
{
  if (!g_offer_start_us || !g_rows_kept) return;
  map_chain();
  const uint64_t start = g_offer_start_us + 1000000U, stop = g_offer_stop_us;
  const size_t n = stop > start ? (size_t)((stop - start) / 1000U) : 0U;
  uint64_t *sync_ms = calloc(n + 1U, 8U), *sync_rec = calloc(n + 1U, 8U);
  uint64_t *prog_ms = calloc(n + 1U, 8U), *prog_rec = calloc(n + 1U, 8U);
  if (!sync_ms || !sync_rec || !prog_ms || !prog_rec) abort();
  size_t ei = 0U, si = 0U, li = 0U, offered = 0U; uint64_t synced = 0U, programmed = 0U, linked = 0U;
  for (size_t k = 0U; k < n; ++k) {
    const uint64_t t = start + (uint64_t)k * 1000U;
    for (; si < g_sync_events && g_syncs[si].us <= t; ++si) synced = g_syncs[si].size;
    for (; li < g_link_events && g_links[li].us <= t; ++li) linked = g_links[li].size;
    for (; ei < g_write_events && g_writes[ei].done_us <= t; ++ei) {
      const uint64_t at = file_offset(g_writes[ei].sector);
      if (at == UINT64_MAX) continue;
      uint64_t end = at + (uint64_t)g_writes[ei].count * 512U;
      if (g_writes[ei].partial && end > g_writes[ei].size) end = g_writes[ei].size;
      if (end > programmed) programmed = end;
    }
    while (offered + 1U < g_seq_cap && offered + 1U <= g_raw_seq && g_seq_us[offered + 1U] <= t) ++offered;
    const size_t a = rows_within(synced), b = rows_within(programmed < linked ? programmed : linked);
    sync_ms[k] = a ? (t - g_seq_us[g_row_seq[a - 1U]]) / 1000U : 0U;
    prog_ms[k] = b ? (t - g_seq_us[g_row_seq[b - 1U]]) / 1000U : 0U;
    const uint64_t first = g_rows_kept ? g_row_seq[0] - 1U : 0U; /* offered before the log's first raw row */
    sync_rec[k] = offered > first + a ? offered - first - a : 0U;
    prog_rec[k] = offered > first + b ? offered - first - b : 0U;
  }
  report_window("sync", sync_ms, sync_rec, n);
  report_window("tail", prog_ms, prog_rec, n);
  free(sync_ms); free(sync_rec); free(prog_ms); free(prog_rec);
}

/* Power cut at g_cut_us: keep only finished writes, drop FileX, mount again. */
static void power_cut_and_recover(void)
{
  for (unsigned j = 1U; j <= 4U; ++j) {
    const unsigned u = (g_undo_next - j) % 4U;
    if (g_undo_count[u] && g_undo_done[u] > g_cut_us)
      memcpy(g_card + (uint64_t)g_undo_sector[u] * 512U, g_undo[u], (size_t)g_undo_count[u] * 512U);
  }
  const uint64_t offered = g_raw_seq;
  g_end_us = UINT64_MAX; g_offer_stop_us = g_now_us; g_model_primask = 0U;
  g_xfer_pending = 0U; g_sd_io_active = 0U; g_sd_io_reinit = 0U; g_sd_io_events.flags = 0U;
  g_busy_until_us = g_now_us;
  (void)fx_media_abort(&g_sd_media);
  memset(&g_sd_regular_log.file, 0, sizeof g_sd_regular_log.file); g_sd_regular_log.open = 0U;
  memset(&g_sd_launch_log.file, 0, sizeof g_sd_launch_log.file); g_sd_launch_log.open = 0U;
  g_sd_media_mounted = 0U; g_sd_ready = 0U; g_sd_hardware_ready = 1U;
  /* What the card held at the cut, mapped through the file's chain. */
  if (fx_media_open(&g_sd_media, "cut", sd_filex_driver, FX_NULL, g_sd_media_cache, sizeof(g_sd_media_cache)) != FX_SUCCESS) {
    puts("cut_mount=failed"); return;
  }
  map_chain();
  uint64_t synced, programmed;
  durable_at(g_cut_us, &synced, &programmed);
  (void)fx_media_close(&g_sd_media);
  const uint64_t started = g_now_us;
  const UINT status = sd_mount_or_provision();
  const uint64_t recovery_us = g_now_us - started;
  FX_FILE file; uint64_t recovered = 0U;
  if (status == FX_SUCCESS && fx_file_open(&g_sd_media, &file, g_sd_regular_log.name, FX_OPEN_FOR_READ) == FX_SUCCESS) {
    recovered = file.fx_file_current_file_size; (void)fx_file_close(&file);
  }
  uint64_t rows, raw_rows, bad;
  const int v = status == FX_SUCCESS ? verify_log(&rows, &raw_rows, &bad) : -1;
  const uint64_t first = g_rows_kept ? g_row_seq[0] - 1U : 0U;
  printf("cut_ms=%llu cut_offered_raw=%llu cut_synced_bytes=%llu cut_programmed_bytes=%llu cut_recovered_bytes=%llu\n",
         (unsigned long long)((g_cut_us - g_offer_start_us) / 1000U), (unsigned long long)(offered - first),
         (unsigned long long)synced, (unsigned long long)programmed, (unsigned long long)recovered);
  printf("cut_rows_synced=%zu cut_rows_programmed=%zu cut_rows_recovered=%zu cut_verify=%d cut_bad=%llu "
         "cut_recovery_ms=%.1f\n", rows_within(synced), rows_within(programmed), (size_t)g_rows_kept, v,
         (unsigned long long)(v == 0 ? bad : 0U), recovery_us / 1000.0);
#ifdef SD_TAIL_SCAN_H
  printf("tail_files=%u tail_bytes=%u tail_errors=%u\n", g_sd_tail_files, g_sd_tail_bytes, g_sd_tail_errors);
#endif
}

int main(void)
{
  g_card = mmap(NULL, (size_t)(CARD_SECTORS * 512U), PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  if (g_card == MAP_FAILED) return 2;
  hsd1.Instance = &g_sdmmc;
  if ((BOOT_LOAD != 0U || PREPOPULATE_FILES != 0U || PREPOPULATE_OPEN_MB != 0U) && provision_card(PREPOPULATE_FILES) != 0) return 4;
  g_seq_cap = (size_t)((uint64_t)OFFER_RAW_HZ * (RUN_MS + 2000U) / 1000U) + 4096U;
  g_seq_us = calloc(g_seq_cap, sizeof *g_seq_us); g_row_end = calloc(g_seq_cap, sizeof *g_row_end);
  g_row_seq = calloc(g_seq_cap, sizeof *g_row_seq);
  if (!g_seq_us || !g_row_end || !g_row_seq) return 5;
  g_end_us = (uint64_t)(RUN_MS + 60000U) * 1000U;
  if (sd_card_init(NULL) != TX_SUCCESS) return 3;
  const int phase = setjmp(g_stop);
  if (phase == 0) sd_card_writer_thread_entry(0U);
  if (phase == 3) { power_cut_and_recover(); return 0; }
  const uint64_t offered_us = g_offer_stop_us - g_offer_start_us;
  const uint32_t raw_dropped = g_sd_raw_records_dropped_count - g_raw_dropped0;
  const uint32_t line_dropped = g_sd_line_drop_count - g_line_dropped0;
  const uint32_t accepted = g_sd_raw_records_enqueued_count - g_raw_enq0;
  printf("drained=%u\n", phase == 2);
  printf("offered_scalar=%llu\n", (unsigned long long)g_scalar_offered);
  printf("offered_raw=%llu offered_raw_per_s=%.0f\n", (unsigned long long)g_raw_offered,
         g_raw_offered * 1e6 / (double)offered_us);
  printf("accepted_raw=%u raw_dropped=%u line_dropped=%u essential_telemetry_dropped=%u\n",
         accepted, raw_dropped, line_dropped, g_sd_essential_telemetry_dropped);
  printf("written_raw=%u written_csv=%u io_lost=%u write_errors=%u\n", g_sd_raw_records_written_count,
         g_sd_csv_rows_written_count, g_sd_raw_records_io_lost_count, g_sd_write_error_count);
  printf("written_raw_per_s=%.0f\n", (g_sd_raw_records_written_count) * 1e6 /
         (double)((g_drained_us ? g_drained_us : g_now_us) - g_offer_start_us));
  printf("raw_slots_peak=%u raw_pool_blocks=%u stalls=%u max_write_ms=%u max_flush_ms=%u flushes=%u\n",
         g_sd_raw_slots_peak, g_sd_raw_pool.tx_block_pool_total, g_stalls, g_sd_max_write_ms,
         g_sd_max_flush_ms, g_sd_flush_count);
  printf("raw_backlog_peak=%u optional_admit_limit=%u\n", g_backlog_peak, (unsigned)SD_OPTIONAL_RAW_ADMIT_LIMIT);
#ifdef SD_WRITE_STATS_VERSION
  {
    uint32_t w[SD_WRITE_STATS_WORDS]; sd_card_write_stats_snapshot(w);
    printf("drop_not_ready=%u drop_pool_full=%u drop_queue_full=%u drop_optional_shed=%u drop_unformattable=%u "
           "rows_required_dropped=%u rows_optional_dropped=%u syncs=%u syncs_deferred=%u "
           "write_max_ms=%u sync_max_ms=%u open_max_ms=%u backlog_peak=%u\n",
           w[SD_WS_RAW_NOT_READY], w[SD_WS_RAW_POOL_FULL], w[SD_WS_RAW_QUEUE_FULL], w[SD_WS_RAW_OPTIONAL_SHED],
           w[SD_WS_RAW_UNFORMATTABLE], w[SD_WS_ROWS_REQUIRED_DROPPED], w[SD_WS_ROWS_OPTIONAL_DROPPED],
           w[SD_WS_SYNCS], w[SD_WS_SYNCS_DEFERRED], w[SD_WS_WRITE_MAX_MS], w[SD_WS_SYNC_MAX_MS],
           w[SD_WS_OPEN_MAX_MS], w[SD_WS_RAW_BACKLOG_PEAK]);
    printf("write_hist_ms=%u,%u,%u,%u,%u,%u sync_hist_ms=%u,%u,%u,%u,%u,%u\n",
           w[SD_WS_WRITE_HIST], w[SD_WS_WRITE_HIST + 1], w[SD_WS_WRITE_HIST + 2], w[SD_WS_WRITE_HIST + 3],
           w[SD_WS_WRITE_HIST + 4], w[SD_WS_WRITE_HIST + 5], w[SD_WS_SYNC_HIST], w[SD_WS_SYNC_HIST + 1],
           w[SD_WS_SYNC_HIST + 2], w[SD_WS_SYNC_HIST + 3], w[SD_WS_SYNC_HIST + 4], w[SD_WS_SYNC_HIST + 5]);
    printf("mount_ms=%u ready_uptime_ms=%u lost_unmounted=%u\n",
           w[SD_WS_MOUNT_MS], w[SD_WS_READY_UPTIME_MS], w[SD_WS_RAW_LOST_UNMOUNTED]);
  }
#endif
  printf("boot_log_open_ms=%.1f sync_stalls=%u\n", g_log_open_us ? (g_log_open_us - (BOOT_LOAD ? g_offer_start_us : 0U)) / 1000.0 : -1.0, g_sync_stalls);
  printf("cmd_writes=%u cmd_reads=%u sectors_written=%u sectors_per_write=%.1f data_writes=%u data_sectors_per_write=%.1f\n",
         g_cmd_writes, g_cmd_reads, g_sectors_written, g_cmd_writes ? (double)g_sectors_written / g_cmd_writes : 0.0,
         g_data_writes, g_data_writes ? (double)g_data_sectors / g_data_writes : 0.0);
  printf("write_hist=%u,%u,%u,%u,%u,%u,%u,%u\n", g_write_hist[0], g_write_hist[1], g_write_hist[2],
         g_write_hist[3], g_write_hist[4], g_write_hist[5], g_write_hist[6], g_write_hist[7]);
  if (phase == 2) {
    uint64_t rows, raw_rows, bad;
    g_end_us = UINT64_MAX;
    const int v = verify_log(&rows, &raw_rows, &bad);
    printf("verify=%d file_rows=%llu file_raw_rows=%llu file_bad=%llu\n", v, (unsigned long long)rows,
           (unsigned long long)raw_rows, (unsigned long long)bad);
    loss_window();
#ifdef SD_TAIL_SCAN_H
    printf("tail_files=%u tail_bytes=%u tail_errors=%u\n", g_sd_tail_files, g_sd_tail_bytes, g_sd_tail_errors);
#endif
  }
  return 0;
}
