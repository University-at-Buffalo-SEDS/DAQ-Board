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

Rows written after the last sync are already in the file's own clusters, and
the next boot reads them back. Whether a cut finds them linked depends on the
FAT write that follows each write into a new cluster, and that write waits
while the raw backlog is above 256 records. Model bounds at 3640 records/s
(details below), counting from the newest row a cut keeps:

- about 80 ms normally;
- about 0.5 s with 400 ms card stalls;
- about 2.2 s with slow (100-250 ms) metadata writes;
- under a sustained backlog the FAT writes wait for the sync, which can be
  deferred to 5 s: the former worst case, about 5 s plus the RAM queue.

**While writing:**

- **FAT before or right after data.** A write that links new clusters
  (`fx_file_write` growing the file, the build default) is followed by a FAT
  write (`sd_media_flush_fat`). With preallocation on, the FAT is written
  after each `fx_file_allocate`, before data goes into the reserve, and each
  sync keeps a whole 2 MiB reserve ahead (`sd_reserve_at_sync`). The FAT
  write is skipped while the raw backlog is above 256 records; the next
  write or the sync then takes it along. This keeps a card with slow FAT
  writes at its former throughput.
- **The partial sector.** FileX keeps a partial-sector write in its cache.
  The first aligned write after a sync completes the sync's partial sector,
  and that sector goes to the card at once. The rows after a sync then start
  on the card at the recorded size.
- `sd_media_flush_fat` writes the FAT and FileX's dirty cached sectors. It
  does not write the open logs' directory entries or FSINFO. The size on the
  card therefore stays at the last sync, which always ends on a whole row.
- **ARCHIVE marks an open log.** FileX sets it at creation; a clean close
  clears it.

**At boot** (`sd_recover_log_tails`, first mount of a provisioned card, before
any log opens):

- For `/UTC`, `/NO_UTC` and `/LAUNCH`, it takes the newest `DAQ*.CSV`. The
  DAQ never deletes or renames, so that is the file the last boot wrote.
- Only a file with ARCHIVE set and allocated space past its recorded size
  is scanned.
- The scan (`Core/Inc/sd_tail_scan.h`) first reads up to 8 KiB before the size
  to learn where the file stands. Then it reads on, past the size, one whole
  CRLF row at a time.
- A row is accepted only if it continues the file:
  - 13 fields, digits where digits belong, a known `time_source`;
  - uptime ticks that match `monotonic_ms`;
  - local rows: timestamp equal to `monotonic_ms`;
  - network rows: after 2020, and at the file's own UTC offset within 2 s;
  - raw rows: `record_sequence` +1 to +65536, and `monotonic_ms` not more than
    250 ms back;
  - other rows: `monotonic_ms` within 10 s, and the scalar sequence within a
    window.
- `# calibration` lines and VB rows pass only when a DAQ row after them is
  accepted.
- The first row that does not continue ends the scan: a torn sector, zeros,
  or an older boot's rows in reused clusters.
- The size is set to the end of the last accepted DAQ row, and the clusters
  past it are released (`sd_tail_release`), in an order a second power loss
  cannot break:
  1. the chain end at the last kept cluster;
  2. the entry: size, ARCHIVE cleared, dates kept;
  3. the clusters past the end, which until then are only lost clusters.

  `fx_file_truncate_release` writes all of this in one flush, whose FAT
  sectors can reach the card in any order. In the host test, a cut inside
  that flush left the chain pointing into free clusters, and the file failed
  to open (`FX_FILE_CORRUPT`).
- A read error or a broken chain leaves the file as it was, ARCHIVE
  included, for the next boot. The other folders are still recovered.
- A second power cut between steps 1 and 3 (a few card commands at boot)
  leaves the clusters past the end as lost clusters: allocated in the FAT,
  in no file, until a chkdsk-style repair on a computer. The file itself is
  whole. That is at most the space linked past the last row: with
  preallocation one 2 MiB reserve plus a cluster, without it (the build
  default) at most one 32 KiB cluster, per log and per such cut. The DAQ
  does not reclaim them; that would need a scan of every chain on the card.
- A size on a cluster boundary with a further cluster linked (FileX then
  stands on that next cluster) is handled by walking from the first cluster.
- Debugger counters: `g_sd_tail_files`, `g_sd_tail_bytes`, `g_sd_tail_errors`.
- The scan borrows the launch log's handle and its 16 KiB staging buffer. It
  adds no RAM buffer.

Every reader (station SD import, SD merge, FlightForge) then sees the whole
file without changes.

**What a cut still loses:**

- records queued in the RAM pools;
- up to 16 KiB staged per open log, plus the last partial sector;
- the write in flight and, for a write into a new cluster, until its FAT
  write is done;
- while the backlog is above 256 records, the clusters linked since the last
  FAT write.

The 5 s sync deferral widens the window only while the backlog holds the FAT
writes back. A power-loss notice still syncs at once.

**Limits:**

- In a `/NO_UTC` (local-time) file, rows of an older boot that continue its
  sequence and uptime exactly would be accepted. Network-time files compare
  UTC as well.
- A network time step of 2 s or more ends the scan at the step. The writer
  syncs at such a step anyway.
- Boot cost after a power loss: opening the file walks its whole FAT chain,
  about one FAT sector per 4 MiB of file. Releasing the tail walks only from
  the recorded size. In the model, a 1 GiB open log adds about 120 ms to the
  mount, and a 3 GiB part about 230 ms. Records offered during that time are
  queued; at 3640/s only optional channels were shed (118 and 446 of
  72,800).
- Boot cost on every first mount, even after a clean shutdown: the walk reads
  every entry of `/UTC`, `/NO_UTC` and `/LAUNCH` to find the newest log. That
  is about one directory sector per 5 long-named files. In the model, 2000
  logs add about 100 ms to the mount, about 50 µs per file. On a card with a
  0.3-1 ms single-sector read, that would be about 0.1-0.4 s per 2000 logs.

**Model** (`tests/test_sd_throughput.py`, 3640 raw records/s, 6 ms per
command; a cut at any 1 ms instant of the load):

| Case | Before (origin/dev 142c54e): last sync | After: tail recovery |
|---|---|---|
| No stalls, age of newest kept row, max / mean | 1119 / 580 ms | 77 / 38 ms |
| No stalls, records lost, max / mean | 4070 / 2110 | 281 / 139 |
| 400 ms stall every 4 s, max / mean | 1505 / 631 ms | 538 / 79 ms |
| 10-30 ms per metadata write, max / mean | 1421 / 763 ms | 333 / 114 ms |
| 100-250 ms per metadata write, max / mean | 3685 / 2127 ms | 2183 / 1116 ms |
| 5460/s, 400 ms stalls, max / mean | 1508 / 659 ms | 679 / 95 ms |

`POWER_CUT_MS` cuts power in the model: writes whose programming has not
finished are undone, FileX is dropped, and the production mount and recovery
run again. At 3640/s, cuts at 5.0 s, 7.35 s and 9.87 s, at 12.9 s with 400 ms
stalls, and at 8.8 s with 100-250 ms metadata writes recovered exactly the
rows whose bytes were programmed and linked (18,017, 26,649, 35,721, 46,861
and 26,673 raw rows), against 14,586, 25,844, 33,356, 46,541 and 20,214 at the
last sync. Recovery took 32-40 ms of mount time (0.7 s with slow metadata
writes). The FileX test
`tests/test_sd_tail_recovery.py` covers more cases with 512 B and 32 KiB
clusters, on clusters seeded with an older boot's rows that continue the new
file's sequences:

- cuts with and without preallocation;
- a torn last write;
- a log never synced after its header;
- a `/NO_UTC` log;
- closed logs and logs closed by the former firmware;
- negative controls without the FAT or head-sector writes.

**Cost:** about two single-sector FAT commands per 32 KiB of data. In the
model at 3640/s, commands went from 929 to 1322 in 20 s; data commands stay
at about 20 sectors each. Optional channels shed, before / after, of the
offered raw records (no protected record was lost in any case):

| Case | Before | After |
|---|---|---|
| 2930/s or 3640/s, no stalls; 3640/s and 5460/s with 400 ms stalls | 0 | 0 |
| 2930/s, 100-250 ms metadata writes | 2887 / 58,600 | 3449 / 58,600 |
| 3640/s, same | 6014 / 72,800 | 6361 / 72,800 |
| 3640/s, 250 ms metadata writes | 9162 / 72,800 | 9653 / 72,800 |
| 3640/s, metadata stalls and a 400 ms data stall every 4 s | 7786 / 72,800 | 7685 / 72,800 |
| Boot, 2000 old files / card initialization 1 s | 0 / 810 | 0 / 817 |
| Boot after a power loss, open 1 GiB / 3 GiB log | 0 / 102 | 118 / 446 |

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

Power-loss tail recovery (release build, before / after): RAM 769,712 B
both (97.87%; the scan reuses the launch log's handle and staging buffer);
flash 956,472 / 960,472 B (+4,000 B).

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
  `fx_media_flush` (FAT copies, FSINFO, directory entries, and since tail
  recovery the FAT write after a write into a new cluster) holds the card
  busy for a further random 100-250 ms, for example;
- `POWER_CUT_MS` and `PREPOPULATE_OPEN_MB`: see "Power loss";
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
