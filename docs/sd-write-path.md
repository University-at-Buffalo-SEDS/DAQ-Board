# SD write path and throughput

## Bench fault (2026-11)

The live bench offered about 2410 raw records/s, but the writer accepted only
1703/s and rejected 706/s. Processing kept pace with acceptance at about
1660/s, so the raw pool stayed full: accepted minus processed held at about
7800 records. There were no SD write errors, and `sd_max_write_ms` was 398.

## Where the time went

The limit was SD command latency, not CPU.

### CPU per raw record

Instruction counts were taken for the production code under QEMU
`mps2-an505` (Cortex-M33), using the firmware's `-Os` and FPU flags. These are
instruction counts, not cycles.

| Step | M33 instructions |
|---|---|
| `sd_format_csv_raw_record` (130-byte row) | 3054 |
| Copy of the row into the log buffer (newlib-nano memcpy) | 541 |
| Bounce copy into the IDMA buffer (former path) | about 520 |
| Enqueue copy of a 40-byte record | under 50 |
| Software CRC | none; SDMMC computes CRC16 in hardware |

That totals about 4.1k instructions, or 26-38 µs at 160 MHz. At 1.7k
records/s this is 4-7% of the CPU.

### Card commands per 4 KiB batch (former writer)

Each 4 KiB batch ended at an arbitrary byte offset. FileX therefore did all of
the following for every batch:

- read the partial head sector;
- wrote that head sector;
- wrote at most 7 sectors directly;
- later wrote the dirty tail sector, out of order.

Commands averaged 4.1 sectors. Every command also paid:

- CMD12, then CMD13 polling;
- a `tx_thread_sleep(1)` per poll while the card was busy, so busy time was
  rounded up to whole 1 ms ticks.

Multi-block writes were capped at 8 sectors and always copied through the
bounce buffer.

SDMMC1 uses internal DMA on a 4-bit bus at 20 MHz (PLL1P 80 MHz / (2 x 2)).
The media is synced (`fx_media_flush`) once per second, on file open and close,
and on a power-loss notice.

## Change

### Sector-aligned staging

Each open log stages rows in a 16 KiB buffer, `_Alignas(32)`.
`sd_log_flush_sectors` works as follows:

- When the buffer is full, it writes up to the last sector boundary and keeps
  fewer than 512 bytes staged.
- If a sync or the header left the file offset mid-sector, it first completes
  that one sector on its own.
- After that, every write starts sector-aligned at the front of the buffer, so
  FileX passes whole sectors straight to the driver.

### Zero-copy IDMA

`sd_hal_write` hands 32-byte-aligned internal-SRAM sources (the log buffers and
the FileX cache) to IDMA in place. One command carries up to
`SD_STORAGE_IO_MAX_SECTORS` (64). Any other source still uses the 4 KiB bounce
buffer.

### Result

A steady-state data write is now one 31-32 sector command, against about 2.3
commands of 4.1 sectors plus a read per 4 KiB before.

## File format

Rows and headers are unchanged. Aligned writes never pad or reorder bytes; only
the write boundaries moved.

`tests/test_sd_throughput.py` compares the new output with the former
writer's output for the same records:

- the whole file for a raw-only run;
- each stream in order for a mixed run.

The interleaving of raw rows and loadcell rows follows writer scheduling,
exactly as before.

## Drops after the fire (2026-12)

The 12-13 recording holds 146 DAQ `BOARD_HEALTH` reports. The SD drop
counter (word 18) was 7717 in the first report, at DAQ uptime 1425 s, and
did not change for the rest of the recording, launch window included
(2930 raw records/s, about 3640/s in the launch window). Enqueued equals
written in every report, with no write errors and one card initialization.
The launch file has no `record_sequence` gap in the raw stream; its only
holes are in `valve_pressure_psi`, VB data that never reached the DAQ over
the network. The 7717 records were lost in the first 24 minutes of that
boot, before the recording started. The station shows the counter since
boot, so the "dropped" warning stayed on for the whole fire.

The firmware did not report why, so `DAQ_SD_WRITE_STATS` now does (below).
Two causes fit the size of the loss, about 2.6 s of records at 2930/s,
which is the size of the raw pool:

- **The boot window.** Records are queued from power-up; no card is mounted
  until initialization, mount and the first log file open finish. If that
  takes longer than the pool lasts, the rest is lost. Words 32-34 give the
  mount time, the uptime when logging became ready, and the records lost
  while no card was mounted.
- **Slow metadata writes.** Every sync writes single sectors: both FAT
  copies, FSINFO and the directory entries. A card that holds such a write
  busy for 100-250 ms makes one sync take more than a second. The host model
  (below) reproduces this: at 2930/s each sync takes about 1.4 s, the
  backlog passes the optional-channel limit, and optional channels are shed.
  The sync histogram (words 26-31) shows whether the card does this.

### Changes

- **Write statistics.** Drops by cause, backlog peak, and f_write and f_sync
  latency histograms, sent every 5 s (`DAQ_SD_WRITE_STATS`).
- **Card programming overlaps formatting.** A write returns when its data
  is on the bus, not when the card has finished programming. The next
  transfer waits for the card instead, and the writer formats rows during
  the wait. A sync (`FX_DRIVER_FLUSH`) waits until the card is ready, so a
  completed sync still means the data is on the card.
- **Sync cadence.** The periodic sync stays at 1 s while the writer keeps
  up. When it is behind (more than 256 raw records queued), the sync waits
  until it has caught up, but never more than 5 s. Requested syncs (flush,
  power loss, clock step) never wait.

### Write statistics

`DAQ_SD_WRITE_STATS`, 35 UInt32 words every 5 s beside `BOARD_HEALTH`,
layout in `Core/Inc/sd_write_stats.h`, counters since boot:

| Word | Meaning |
|---|---|
| 0 | Version (1) |
| 1 | Raw records refused before the SD services started |
| 2 | Raw records lost: no free raw block (writer behind or no card) |
| 3 | Raw records lost: raw queue full |
| 4 | Optional raw channels shed at the backlog limit |
| 5 | Raw records that could not be formatted |
| 6 / 7 | Required / optional scalar rows dropped |
| 8 | VB pressure records refused while full (the VB resends them) |
| 9 | FileX write or flush errors (retried) |
| 10-12 | SDMMC DMA errors, timeouts, recoveries |
| 13 | Raw backlog peak, records |
| 14 | Bits 0-15 peak raw blocks in use, bits 16-31 total raw blocks |
| 15 / 16 | Syncs done / periodic syncs deferred |
| 17-19 | Longest f_write, f_sync, log file open, ms |
| 20-25 | f_write latency: <10, 10-25, 25-50, 50-100, 100-250, >=250 ms |
| 26-31 | f_sync latency, same buckets |
| 32 | Last successful card initialization and mount, ms |
| 33 | Uptime when logging first became ready, ms (UINT32_MAX: not yet) |
| 34 | Part of words 2-3 lost while no card was mounted |

Words 1-5 add up to `BOARD_HEALTH` word 18.

## Power loss

The loss window is the data since the last successful sync: 1 s while the
writer keeps up, at most 5 s while it catches up after a stall. That covers:

- up to 16 KiB staged per open log (about 50 ms at the bench rate);
- data already on the card whose FAT and directory size update waits for the
  sync;
- records still queued in the RAM pools, which can be up to about 3 s when a
  card stall delays the sync.

A power-loss notice syncs immediately.

The partial last sector written by a sync is rewritten once by the next aligned
write. The former writer rewrote such a sector on every 4 KiB batch, about 50
times per second.

## RAM and flash

To fund the extra 24 KiB of staging, the raw pool went from 332 to 321 KiB and
the line pool from 62 to 49 KiB. Both still meet the existing three-second
target on the target build:

| Pool | Before | After | Required |
|---|---|---|---|
| Raw (records) | 7808 | 7552 | 7532, for 2500/s x 3 s |
| Line (rows) | 2240 | 1792 | 1532, for 500/s x 3 s |

Raw-pool stall tolerance:

- 3.1 s at 2410 records/s;
- 2.1 s at 3615 records/s.

Optional raw channels are still shed above a 500 ms backlog. The release
firmware is unchanged in total size:

- RAM: 785,136 of 786,432 B (1,296 B free);
- flash: 894,032 of 1,900,032 B (47%).

## Throughput model and test

`tests/sd_throughput/harness.c` runs the production `sd_card.c` and
`sd_storage_io.c` with the fetched FileX on the host, against a virtual-time
card:

- each write command costs `CMD_US`, plus a bus transfer at 10 bytes/µs, plus
  `PROG_FIXED_US`, plus a programming term at 10 bytes/µs;
- an injected 400 ms busy stall occurs every 4 s;
- the writer's CPU is charged at 40 µs per raw row and 60 µs per CSV row, with
  70% of the CPU available to it.

A 6 ms per-command latency reproduces the bench with the former writer. That
value is fitted, not measured. The model is not cycle-accurate.

Model results at 6 ms per command:

| | Former writer | This writer |
|---|---|---|
| Capacity | 1744 records/s | 7017 records/s |
| 2410/s with 400 ms stalls | 13,156 of 48,200 dropped | 0 dropped |

Zero drops at 1.5 x 2410 = 3615/s with 400 ms stalls hold from 2 to 16 ms per
command. Drops start at 17 ms per command. There, the backlog after a stall
passes the existing optional-channel shedding limit (500 ms of ADC-rate
records), and optional raw channels are shed. At 1.0 x the rate, zero drops
hold up to 25 ms.

The former writer already dropped at 2 ms per command at 3615/s, and at 4 ms
per command at 2410/s.

### Slow metadata writes and late cards

More harness knobs (compile-time defines):

- `SYNC_STALL_MIN_MS`/`SYNC_STALL_MAX_MS`: every write issued inside
  `fx_media_flush` (FAT copies, FSINFO, directory entries) holds the card
  busy for a further random 100-250 ms, for example;
- `BOOT_LOAD=1` offers records from power-up, before the card is mounted;
  `CARD_INIT_MS` delays card initialization; `PREPOPULATE_FILES` puts that
  many earlier logs in `/NO_UTC`; `IO_OVERHEAD_US` adds a per-command cost.

Model results, 20 s (boot: 10 s), records lost / offered. "Before" is
origin/dev 8818b91, "after" this change; every loss was an optional channel
shed at the backlog limit, none a load cell, chamber PT or supply record:

| Case | Before | After |
|---|---|---|
| 2930/s, 3640/s, no stalls | 0 | 0 |
| 2930/s, syncs with 100-250 ms metadata writes | 3210 / 58,600 | 2887 / 58,600 |
| 3640/s, same | 6945 / 72,800 | 6014 / 72,800 |
| 3640/s, 250 ms metadata writes | 10,780 / 72,800 | 9162 / 72,800 |
| 3640/s, metadata stalls and a 400 ms data stall every 4 s | 10,563 / 72,800 | 7786 / 72,800 |
| Boot, card ready at once, 0 or 2000 old files | 0 | 0 |
| Boot, card initialization 1 s | 942 / 29,300 | 817 / 29,300 |

With slow metadata writes a sync takes 1.4-2 s in the model, during which
the backlog passes the optional-channel limit (500 ms of records at the
ADC rate). Overlapping card programming with formatting and deferring
syncs while behind recover 10-25 % of the shed records; the rest is the
backlog limit's choice to keep half the raw pool for protected channels.

Run the test with:

```sh
python3 -m unittest tests.test_sd_throughput -v
```

## DWT bench procedure (hardware, for the bench operator)

1. Configure and build a profile image, using at most four jobs:

   ```sh
   ./build.py build --release --build-subdir Profile_Script
   cmake -S . -B build/Profile_Script -DDAQ_SD_PROFILE=ON
   cmake --build build/Profile_Script -j4
   ```

   Build the same image from the commit before this change as well, for
   comparison.
2. Flash it the usual way and run the bench load: 2410 records/s offered, plus
   the usual network rows.
3. Wait at least 30 s. Then read `g_sd_profile` twice over SWD, 10 s apart, for
   example with `p g_sd_profile` in arm-none-eabi-gdb against the profile ELF.
   At the same moments, read the BOARD_HEALTH and SD diagnostics:
   - raw enqueued, written, dropped and flushed;
   - `sd_write_errors`;
   - `sd_max_write_ms`.

   With the debugger, also read `g_sd_dma_max_wait_ms`, `g_sd_max_flush_ms`
   and `g_sd_raw_slots_peak`.
4. Compute each value from the deltas over the 10 s, with clock = 160e6:

   | Measure | Formula | Expected |
   |---|---|---|
   | Encode cycles per record | `encode_cycles / records` | about 4-6k |
   | Card-wait share of wall time | `io_cycles / (clock x 10 s)` | former writer close to 1 means SD-bound |
   | Encode share of wall time | `encode_cycles / (clock x 10 s)` | under 0.15 |
   | ms per command | `io_cycles / (io_writes + io_reads) / 160e3` | compare with the 6 ms model fit |
   | Sectors per write | `io_sectors_written / io_writes` | former about 4; new 20 or more |
   | Busy-poll tick rounding | `ready_sleeps` per command, and `ready_sleep_cycles / ready_sleeps` | about 160k cycles = 1 ms; whole-tick waits per command show how much latency is tick rounding |
   | Sync cost | `sync_cycles / syncs` | |

5. Read the result:
   - **SD-bound:** I/O share is high and encode share is low.
   - **CPU-starved by other threads:** neither I/O nor encode accounts for the
     wall time.
   - **Fix confirmed:** with the new image, rejected = 0, accepted = offered,
     and accepted minus processed returns near 0 after each card stall.
