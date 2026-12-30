# DAQ Board firmware

**Firmware design** · [SDD (PDF)](docs/DAQ-Board-SDD.pdf) · [Editable source](docs/sdd/README.md) · [Overleaf ZIP](docs/DAQ-Board-SDD-Overleaf.zip)

The DAQ Board targets the STM32U585 and samples fill-system instrumentation for
publication over the SEDSNet CAN-FD network. The board uses rolling SEDSNet `main` and
SEDS LaunchCore 4.2 (pinned commit) and SEDS CoreLib 0.1.1 (pinned commit;
the shared BOARD_HEALTH words, stamp accessors, the error log and the
safety-type declaration, see
[docs/corelib.md](docs/corelib.md)), fetched by CMake without submodules.

The bootloader is a LaunchCore 3.0 signing bootloader: it runs only images
signed with the team key (`keys/seds-signing.pub`), so `./build.py build`
signs the image and asks for the key passphrase; `--no-sign` builds a bench
bootloader instead. CRC-32 and SHA-256 run on the CRC unit and the HASH
peripheral. See [docs/launchcore-security.md](docs/launchcore-security.md).

LaunchCore derives the 2 MiB flash layout, linker scripts, Slot A, OTA staging,
and persistent regions from `Bootloader/board_config.h`. OTA artifacts use the
`.seds` extension and the build selects the update form supported by that
layout.

```sh
./build.py build --release
./build.py flash --release --method stm32prog-cli
./build.py clean
./build.py test
./build.py test --all --release
./build.py test --all --release --ultra-soak
```

A factory flash (the default `--image factory`) also erases the board's
LaunchCore persistent store, so records from an older flash layout cannot
survive into the new image and block the store. It wipes the cached flight
state, boot identity, recovery floor, commissioning record, load-cell
calibration and KG50/KG1000 input settings (GroundStation sends its own again). With `stm32prog-cli` and `st-flash` (1.8.0
or newer) only the store pages are erased. `dfu` cannot erase a page range, so
it mass-erases the whole chip (including the OTA delta region) before writing
the factory image. `st-util` and `stlink-gdbserver` cannot erase and refuse
unless you pass `--keep-persist`. Pass `--keep-persist` to keep the store, or
`--erase-persist` to erase it with an app-only flash.

Bridge networking is the default and is what qualification uses. Only on Docker
hosts that cannot create bridge interfaces, prefix the command with
`SEDS_FIRMWARE_SIM_DOCKER_NETWORK=host`; the linked GroundStation then needs
permission to bind port 443, or the network stage fails. The linked test requires GroundStation
to label all seven graph nodes, attribute real payload traffic to each board,
and correlate a routed valve command with its returned state ACK.

The linked test builds every peer with `SEDS_FIRMWARE_SIM_TEST=1`. The
FlightComputer26 peer builds into and boots from its `build/Release-SimTest`
(`FC_NETWORK_SIM_BUILD_SUBDIR` in `sim/run_full.py`): FC's `build.py` builds
simulator (throwaway-key) images only into `build/*-SimTest` folders and
refuses to flash or package one, so its `build/Release` never holds one.

`--ultra-soak` keeps the normal 16-second full-network test first, then adds a
separate 600,000 ms firmware-time fault/rejoin, command/ACK, and memory-leak
qualification. Commands must execute and return an ACK throughout the soak,
including its final interval.

The normal blank-board flash writes the complete factory image at `0x08000000`.
Use `./build.py flash --help` for alternate programmers.

### Power loss during a store write

A power loss during a store write does not need the store erase a factory
flash does. During the boot
phase (from `persistent_store_boot_begin` until `persistent_store_runtime_start`,
while MAIN is the only store user) every `persistent_store_init()` first undoes
a store write that a power loss cut off
(`launchcore_persist_repair_interrupted_strict` in `Core/Src/persistent_store.c`):
an interrupted provisioning, an interrupted compaction or a torn last record.
The first call is in `persistent_store_boot_begin`, before the boot identity
and the controls are checked; later boot-time callers run it again, which
changes nothing on a healthy store. After the boot phase
`persistent_store_init()` only checks (strict probe). Every value a write
reported as stored stays; the value being written is the old or the new one.
Before this the board refused its store after such a power loss until the
store was erased. The Flight Computer and the Valve and Actuator boards do the
same.

A bank that holds no journal commit (an interrupted provisioning, or bytes an
older layout left there) is erased without being refused. With no committed
bank left the store is VIRGIN, and the boot provisions boot identity 1 exactly
like a new part: there is no stored value to keep, and none is invented. A
boot-time store write that fails without a power loss can also leave a torn
record; the failed write already turned the controls off for that boot, and the
next boot-phase `persistent_store_init()` undoes the record.

Damage no interrupted write leaves (a damaged record followed by more data, a
damaged header, equal generations, read errors) is not changed and is still
refused: the controls stay off and `g_persistent_store_errors` counts it. The
reason is kept in RAM for the debugger: `g_persistent_store_boot_health` is the
LaunchCore strict health after the repair of the last boot-phase
`persistent_store_init()` (1 virgin, 2 healthy, 3 corrupt, 4 ambiguous,
0 unknown/read error), and `g_persistent_store_repairs` is 1 once any
boot-phase call repaired the store (until the next restart). Nothing reports
these over the network yet.

A record that was written completely but later fails its CRC, with only erased
flash after it, looks exactly like a torn append, so the repair drops it and
the key reads its previous value. On the STM32U5 a changed flash quadword
fails the ECC check instead of reading back as a valid but wrong value, so
this is practically unreachable.

Each boot-phase `persistent_store_init()` on a healthy store costs one strict
probe, as before; the repair writes only when it finds an interrupted write.
`tests/test_store_power_loss.py` runs the production store code over the
LaunchCore journal on a model of this store (16 KiB, two 8 KiB pages, 16-byte quadword programming), cutting power at every
program unit and erase.

#### A half-programmed flash quadword (ECC)

A power loss while a 16-byte flash quadword is programmed can leave one whose
ECC no longer matches. Reading it sets `FLASH_ECCR.ECCD` and raises NMI;
before, `NMI_Handler` looped forever and the board was dead (the store is read
before the watchdog starts, so nothing ended that, and every boot read the
same quadword). This board now handles it as the Flight Computer does.

- The store is non-cacheable: `store_mpu_config()` in `Core/Src/main.c` maps
  it with an MPU region (normal memory, not cacheable, never executed) before
  the ICACHE is turned on, so no store read is served from the ICACHE and
  every one reaches the flash and its ECC check. The rest of the memory map is
  the default one (privileged code only, as all code here runs).
- Every store read goes through `Bootloader/storage_internal_flash.c` one
  quadword at a time, with interrupts off for that quadword. It first reads
  another store quadword (so the quadword is not served from the flash read
  buffer), clears `ECCD` and `ECCC` (a new error is recorded only while both
  flags are clear), then reads the quadword. `NMI_Handler` first asks
  `storage_ecc_fault()`: a double error in user flash while a store quadword
  is read is cleared and the handler returns, whatever address `FLASH_ECCR`
  reports (a wrong address must not turn a store fault into a reset loop; a
  lasting double error in code flash loops whatever the handler does). A
  system-flash one (`SYSF_ECC`) is not a store fault. The quadword then reads
  as zero, so LaunchCore sees damage: a torn record or an uncommitted bank is
  repaired as above, other damage is refused.
- If the NMI has not been taken after the read's barriers and a bounded wait,
  the reader counts the double error itself; an NMI of it that still comes
  before the read ends is recognised once (`store_late`). The flag is cleared
  at the start and at the end of every store quadword read, so it never
  swallows a later NMI.
- An erased-looking quadword that the ECC corrected (one programmed bit,
  `FLASH_ECCR.ECCC` at that quadword's address) cannot be programmed either; it
  also reads as zero, so the repair removes it instead of the next write
  failing. A correction elsewhere (a code fetch) does not count.
- `FLASH_ECCR` names the quadword as `BK_ECC` (bank 2) plus `ADDR_ECC`, its
  byte offset in the bank. The board recorded `FLASH_ECCR=0x802fa000` for the
  damaged metadata page at `0x081fa000` on 2026-09-22
  ([boot recovery](docs/boot-recovery-20260922.md)), which matches.
- The write readback uses the same read, so a quadword that fails the ECC
  check after programming is a verify error, not an NMI.
- Any other NMI resets the board at once (`NVIC_SystemReset`) unless the IWDG
  runs and the HAL tick is below 30,000 ms; then the IWDG resets it, so a
  lasting fault cannot reset the board in a fast loop. The U5 IWDG has no
  running flag, and `RCC_BDCR.LSIRDY` says nothing here because
  `SystemClock_Config` turns the LSI on for DAC1. So `board_watchdog_start()`
  sets `g_watchdog_running` just before its start command (also when the setup
  then times out and `g_watchdog_started` stays 0), and `IWDG_SW` clear in the
  option bytes counts as running (the hardware starts the IWDG at reset). An
  IWDG kept running across a warm reset is not seen before
  `board_watchdog_start()` of the next boot; an NMI then resets at once. The
  32-bit tick also passes through the 30 s window on rollover.
- The bootloader never reads the store and is built without this code
  (`BOARD_STORE_ECC_READS` is set for the application only).
- Diagnostics (RAM only): `g_store_ecc_faults` counts store quadwords read as
  damaged (every read of one counts), `g_store_ecc_detection` holds
  `FLASH_ECCR` of the last store double error, `g_store_ecc_addr_mismatch`
  counts store double errors reported at another address, and
  `g_store_ecc_foreign` system-flash double errors during a store read.

Not covered: an ECC fault in the LaunchCore metadata pages (as on 2026-09-22)
or in code flash is still a foreign NMI.

A store read costs a second flash read, the uncached reads and a few register
accesses per quadword, with interrupts off for well under a microsecond each;
the store is read at boot and when a store value is written. Code and other
flash reads keep the ICACHE. `tests/test_store_flash_ecc.py` compiles the
production driver, `NMI_Handler` and the store boot over a model of the U5
flash ECC (flags that record only while clear, a one-quadword read buffer, an
NMI taken at once, later, after the read or never). It does not prove the real
timing or that the ICACHE skips the non-cacheable store; the bench checks
below do.

- [ ] MUST PASS BEFORE THE NEXT FIRE. Bench, debugger, no gas: halt at the
  start of `main` after a cold power-up (all power off 10 s): `g_watchdog_running`
  is 0 and `FLASH->OPTR` has `IWDG_SW` (bit 16) set. After
  `board_watchdog_start()` `g_watchdog_running` is 1, also with the IWDG setup
  timeout forced (hold the config wait past 100 ms so `g_watchdog_config_error`
  is 1). If `IWDG_SW` reads 0, the option bytes select the hardware watchdog: a
  configuration finding.
- [ ] MUST PASS BEFORE THE NEXT FIRE. Bench, debugger: after `store_mpu_config()`
  `MPU->CTRL` is 5 and region 0 covers `0x081FC000`-`0x081FFFFF`
  (`MPU->RBAR`/`MPU->RLAR` with `MPU->RNR` = 0, attribute index 0, `MPU->MAIR0`
  low byte `0x44`). With the ICACHE monitors on (`ICACHE_CR.HITMEN`/`MISSMEN`),
  reading one store quadword twice adds no hit (`ICACHE_HMONR` unchanged).
- [ ] MUST PASS BEFORE THE NEXT FIRE. Bench, debugger, no gas: start a store
  write and cut power during it (or interrupt a quadword program with a reset
  from the debugger) until a boot shows `g_store_ecc_faults` above 0. The board
  must finish booting, the store controls must be ready after the repair,
  `g_store_ecc_detection` must show `ECCD` with `BK_ECC` and the quadword's
  offset, and `g_store_ecc_addr_mismatch` must be 0.
- [ ] Bench: an NMI forced before the watchdog starts (`SCB->ICSR.NMIPENDSET`)
  resets the board at once; one forced within 30 s of the start with the IWDG
  running ends in an IWDG reset (`IWDGRSTF`); one forced after 30 s resets at
  once (`SFTRSTF`).

## SD-card data logging

Insert the SD card before powering the DAQ Board. On first use, firmware looks
for the `SEDSDAQ.ID` provisioning marker. If the marker is absent—or the volume
cannot be mounted—the entire card is erased and formatted as FAT, and the marker
is created. Later reboots see the marker and **do not reformat the card**. Do not
insert a card containing data you want to retain unless it was already prepared
by this firmware and contains that marker.

Firmware writes one regular session file, `DAQ_<network-time>_<sequence>.CSV`,
per session. A session runs from boot, or from the end of a launch window, until
the next launch window or power-off, and its file receives every row: raw ADC
conversions, board supply, telemetry snapshots, packet diagnostics and VB
OX-tank pressure. Each launch window, from Launch acceptance through T+20 s (T0
= the Ground Station deadline minus 20 s), goes to exactly one
`DAQ_LAUNCH_<network-time>_<sequence>.CSV` file with all channels; when the
window ends a new regular session file opens. The window opens when the
launch clock arrives (the station publishes it as Launch is accepted, one
countdown, normally 10 s, before T0), so the countdown, igniter and pilot
opening are in the launch file; it never opens more than 15 s
(`SD_LAUNCH_LEAD_MAX_MS`) before T0 or after T0.
From 0.5 s before the window opens until it closes, acquisition also reads the board
supply (VMAIN through VMON and the LM74202 IMON, both on ADC1) every
`DAQ_SUPPLY_LAUNCH_PERIOD_MS` (4 ms) instead of every 100 ms and writes it as
`input_voltage_v`/`input_current_a` records in the load-cell record stream, so
supply dips line up with load-cell samples. Each reading is two polled ADC1
conversions (about 26 us each at 16 MHz with 391.5-cycle sampling, roughly
60 us with HAL overhead, under 2% of the acquisition thread), and adds about
56 KB/s of SD rows during the 20.5 s window.
Rows are assigned by capture time when UTC is known, so neither transition loses
or duplicates a row. A calibration change writes an in-stream
`# calibration,...` line instead of starting a file. A file is split only before
it reaches 3 GiB (headroom below FAT32's 4 GiB file limit); the session
continues in the next part with uptime and sequences unbroken.

DAQ and FC share the [SD CSV format](docs/sd-record-format.md). Records include
network/local time, independent 64-bit boot uptime ticks, the nominal clock
frequency (1000 Hz), and a per-stream sequence. Uptime remains usable when
network UTC is corrected. Raw rows preserve ADC code, raw/calibrated values
and ADC temperature. Failed and partial writes retain their pending records;
queue rejection and storage errors are counted. The default live network cap
is 100 sensor packets/s total. Each load-cell conversion is stored once, as a
raw record; the SEDSnet KG1000/KG50 values are rebuilt from those records, so
there is no separate SD copy of them. Sensor names follow `<sensor>_<unit>`;
see [SD sensor names](docs/sd-record-format.md#daq-sensor-names) for the full
list and the mapping from older names (`kg1000_network`, `mcp3564r_raw`, ...).
Every file begins with the four active
load-cell calibration coefficients and contains both raw and calibrated sample
values. Values use nine-significant-digit decimal scientific notation, preserving
the original binary32 samples on replay without requiring newlib float printf.
GroundStation publishes those coefficients as retained
`DAQ_LOADCELL_CALIBRATION` (ID 137); DAQ stores them in LaunchCore persistent
storage. A changed calibration closes the current log and starts a new file so
one file is never interpreted using mixed calibration epochs.

Before removing the card, power the board down normally and wait a few seconds.
The writer stages records in a 16 KiB buffer per open file and writes whole,
sector-aligned blocks that IDMA reads in place (see
[SD write path](docs/sd-write-path.md)). It flushes the FAT volume once per
second (and immediately when the input-voltage power-loss threshold is crossed).
Raw batches are serviced with bounded work so CSV rows and flushes cannot starve.
The networking worker polls at a one-millisecond interval with the 1 kHz
RTOS tick, and scans its stack only every 250 ms. Acquisition accounts for work
time in its 2 ms period and exposes overruns as `g_daq_sample_overrun_count`.
CAN reception drains the three-frame hardware FIFO from its interrupt into a
64-slot software ring. Waiting for the worker's millisecond poll can lose burst
traffic, including discovery fragments needed to refresh a working route.
`g_fdcan_rx_hw_overflow_count` counts hardware loss notifications;
`g_fdcan_rx_ring_drop_count` counts frames rejected by the full software ring.
The ISR leaves the consumer's tail alone when the ring is full.
RX notifications are enabled only after HAL enters its started state, and
overflow-only notifications also drain retained frames rather than leaving a
full FIFO blocked after the original new-message event was cleared.
When the transmit FIFO is full, a running ThreadX caller sleeps one tick
between checks, retaining the five-millisecond timeout. This prevents a
disconnected CAN bus from starving the lower-priority SD writer. Interrupt
and startup callers do not sleep. The isolated-CAN test requires zero SD row
or raw-batch drops and at least two observations after its startup warmup.
ADC acquisition uses the MCP3564R data-ready signal on PB10/EXTI10. TIM2
is not used to schedule or poll ADC reads.
The created FAT volume is directly readable on macOS, Linux, and Windows.

The SD card is optional for board operation. If it is absent or cannot be
mounted, acquisition and SEDSNet still start, a rate-limited `WARNING` is sent
to GroundStation, and firmware retries card detection once per second. A card
inserted later begins a new timestamped log without rebooting the DAQ board.
Initial card negotiation also runs in the SD worker: pre-scheduler startup only
configures the handle. An unready card must not delay starting CAN/acquisition.

The runtime schema is `config/sedsnet.json`. The STM32U585 memory map, ADC and
other simulated devices, firmware artifacts, probes, and fault cases are in
`sim/board.json`. Full validation builds release firmware and OTA images,
enforces chip and allocator limits, boots the real ELF in FirmwareSimulator,
profiles long-running traffic, and verifies linked discovery, synchronization,
managed variables, and command/ACK traffic.


## DAC output limit

The DAC1 signal generator ([dac-validation.md](docs/dac-validation.md)) is
limited to **0.10–2.00 V at the P10 connector** so it cannot damage the
analog inputs it is looped into. Every request (GroundStation, ST-Link bench)
is in connector volts.

Outputs are numbered after the board on every interface (station wire, SD
rows `dac_ch1_*`, bench protocol, tools):

| Output | Channel index | P10 pin (net) | MCU |
|---|---|---|---|
| OUT1 | 0 | 5 (`DAC1_OUT`) | PA5, DAC1 OUT2 |
| OUT2 | 1 | 2 (`DAC2_OUT`) | PA4, DAC1 OUT1 |

`Core/Inc/daq_dac_map.h` is the only place that maps a board output to the
MCU channel.

- **Output gain.** Connector volts = `DAQ_DAC_OUTPUT_GAIN` x DAC-pin volts,
  a build option (CMake `-DDAQ_DAC_OUTPUT_GAIN=<1..4>`, default **1**). The
  DAQ hardware is unreworked (no x2 U19 rework), so connector volts = pin
  volts and the 0.10–2.00 V limit applies at the pin and the connector
  alike: codes **125–2481** of 4095 at the nominal 3.3 V VDDA. Per the
  schematic review the unreworked U19 is wired with positive feedback and
  may latch to a rail; verify P10 with a meter before looping it into an
  analog input (docs/dac-validation.md).
- **If a board is ever reworked to a x2 U19, build it with gain 2** (pin
  0.05–1.00 V, codes 63–1240). Building gain 1 for a reworked board would
  let P10 reach **4.00 V**, twice the limit, into whatever input is looped
  there. CMake warns whenever the gain is not 1, and `tools/daq_bench info`
  shows the gain the board was built with. GroundStation divides by its own
  gain (`backend/src/daq_dac/model.rs` `BUFFER_GAIN`, 1): keep the two equal.
- Accuracy: with the output buffer on, the datasheet specifies DAC accuracy
  from 0.2 V at the pin, so at gain 1 levels of 0.10–0.20 V are allowed but
  may read a few millivolts off.
- A request whose levels leave the limit (DC level, or offset -/+ amplitude
  for any waveform) is **refused** with result 7 (`OUT_OF_RANGE`) and the
  output is left unchanged: 0.10 and 2.00 V are accepted, 0.0999 and 2.0001 V
  refused. GroundStation and the ST-Link bench tool refuse such requests
  before sending them.
- The volts-to-code conversion saturates to the derived code window, so no
  table can hold an out-of-range code.
- A last-resort guard where the firmware writes the DAC clamps every code
  into the window that keeps the pin within the derived pin window for the
  **measured** VDDA (a lifted +3V3A lowers the top code). It should never
  act; if it does, `g_daq_dac_guard_clamps` counts it and `DAQ_DAC_STATUS`
  flag bit 3 is set.
- At boot, reset and whenever no one drives it, the DAC is disabled: the pin
  is high impedance and the 1 MOhm pulldown holds it at 0 V. This is safer
  than driving 0.10 V.
- Change the connector limit only in `Core/Inc/daq_dac_wave.h`
  (`DAQ_DAC_CONNECTOR_MIN_MV`, `DAQ_DAC_CONNECTOR_MAX_MV`), together with
  GroundStation's `backend/src/daq_dac/model.rs` and `waveform.rs`.

## ST-Link bench link

With only an ST-Link plugged in (no CAN network), `tools/daq_bench` reads every
ADC channel (MCP3564R codes, pin volts, load-cell raw and calibrated values,
STM32 analog inputs, VDDA, both DAC readbacks), plots every channel live in a
desktop window (`python3 tools/daq_bench/daq_bench.py ui`: it sets up its venv
and finds the ST-Link by itself), and drives the DAC with a DC level or any
built-in waveform the station can play (`set-wave`), within the same limit,
and switches the KG50 input between P8 and the P6 differential
(`kg50-input`, network down only; the station's choice wins once it is
connected). `status` reports acquisition health (which parts run, why the
others do not, when the board retries them), the KG50 input and the DAQ's
own thread CPU load. It uses the STLINK-V3 virtual COM port on J4
(USART1, 115200 8N1); the firmware stays silent until the tool talks to it.
The network always has priority: the bench may drive the DAC only after 3 s
without CAN traffic, and any CAN traffic turns bench outputs off. See
[stlink-bench.md](docs/stlink-bench.md) (including how to read the
acquisition diagnostics over SWD without halting the board) and
`tools/daq_bench/README.md`.

## Regenerating with STM32CubeMX

Open the checked-in `.ioc` file and generate with the CMake toolchain. Keep user
code enabled. The `.ioc` is the source of truth for the ThreadX and USBX pool
sizes; unit tests compare those values with the generated Azure RTOS headers so
regeneration cannot silently shrink, grow, or repartition the pools.
Keep SD card negotiation deferred to the SD worker when regenerating
`MX_SDMMC1_SD_Init`; `tests/test_sd_startup.py` checks this startup constraint.

The top-level CMake project is board-owned and reconnects generated STM32
sources with SEDSNet, LaunchCore, its generated linker scripts, persistence, and
the simulator probes. After generation, run
`python3 build.py test --full --release` before flashing or committing.

### Compile-time acquisition and telemetry rates

Normal network qualification keeps onboard ADCs connected. Network outages
must not stop acquisition or SD logging; the raw-acquisition and SD-write
counters must advance between every post-startup simulator observation.
ADC failure/disconnection injection belongs in separate peripheral-fault tests,
not the normal network-reconnection layout. A nonzero counter at startup alone
is not evidence of continued operation.
The normal layout uses a synthetic 1 GiB SD card so raw logging has room during
the ten-minute high-rate soak. This is test media capacity, not MCU RAM and not
a claim about an installed card. Small/full-card tests are separate from
network-loss qualification.

The acquisition schedule, rates, filters and every data path are documented,
with diagrams, in [docs/data-pipeline.md](docs/data-pipeline.md). In short:
the MCP3564R runs one 1 ms frame per TIM2 tick: KG1000 and the chamber PT
every frame (1 kHz, strictly periodic), then one slot item (KG50 in 8 of 10
frames, the die temperature, one auxiliary channel). Every conversion goes to
SD with a microsecond timestamp; the network gets 20 ms (fast pair) and 50 ms
(KG50) bins of median-filtered values.

Edit `Core/Inc/daq_acq_schedule.h` (frame period, OSR per profile, slot
pattern) or `Core/Inc/daq_rates.h` (thread period, report filters and bins)
and rebuild/reflash. Compile-time checks reject a frame that does not fit.

Edit `Core/Inc/daq_network_config.h` for the aggregate live rate and split:

- `DAQ_NETWORK_RATE_HZ`: **100 sensor packets/s total** (at least 80), independent of ADC and SD rates.
- The fast pair (`DAQ_LOADCELL_CHAMBER`, 50/s) and the selected KG50 (20/s) take a slot whenever one of their bins is waiting, so every bin is sent.
- `DAQ_NETWORK_WEIGHT_TEMPERATURE`, `_SDADC`, `_SAR`, `_CURRENT`, `_POWER` (1, 2, 1, 1, 2) share the remaining slots.

Auxiliary shares are normalized by their total weight. A zero weight disables
only that stream's live network output; at least one auxiliary weight must be
positive. Each stream
keeps one bounded latest sample. Coalescing replaces unsent NETWORK work after
the original SD mirror enqueue; it never removes acquisition or SD records.
The selected 50 kg input remains one stream, including when its input changes.
A single worker interleaves these samples and caps actual SDK submissions using
monotonic time. Stalls do not produce catch-up floods. Heartbeats, commands,
acknowledgements and discovery bypass this sensor-only scheduler.

ADC acquisition and raw SD batches retain their cadence and capture timestamps. `g_daq_network_offered`,
`g_daq_network_coalesced`, `g_daq_network_sent` and `g_daq_network_failed` expose
per-stream counters in the order declared in `daq_network_schedule.h`.
Coalescing is intentional; an SDK refusal is a separate failure counter.

```sh
# Uses the total and split from daq_network_config.h:
python3 build.py build --release
python3 build.py flash --release --method stm32prog-cli
# Optional total-rate override; the header weights still apply:
python3 build.py build --release --network-rate-hz 100
```

A normal build clears a previous CMake rate override and uses the header again.
The optional CLI override accepts 1..1000; actual delivered rate also depends on
available source samples and transport capacity. Empty weighted slots stay empty.

The raw SD byte pool budgets 800 ms at the configured acquisition rate.
Batch capacity scales with the acquisition interval (11 records per batch and
401 full-batch equivalents at the defaults); the pointer queue can hold
smaller batches within that same byte budget. No stale
reports are burst out after a missed deadline. Fresh ADC data, CPU scheduling,
CAN capacity and the Gateway/Pico-Fi link constrain actual received cadence;
100 aggregate live sensor packets/s is a cap, not measured end-to-end throughput.

Report bins are fixed on the microsecond sample clock. A low-voltage
SD flush notification no longer permanently switches acquisition to a 100 ms
sleep; telemetry retains its configured cadence while the processor is running.
`g_daq_loadcell_publish_ok_count` counts accepted router enqueues, not delivery.
For transport diagnosis, compare it with `g_daq_loadcell_wire_tx_count`,
`g_daq_loadcell_wire_fail_count`, and `g_daq_queue_service_error_count`.
Only GroundStation receipt confirms end-to-end delivery.

Locally generated `KG1000` and `KG50` have explicit CAN routes so loss of the discovered
GroundStation endpoint does not suppress its configured stream while other peers
remain discovered. The exception applies only to local load-cell data; other
traffic continues to use discovery routing.
The current per-type wire counters inspect raw packet headers and do not decode
the `SDT` compact transport wrapper. With that profile, their zero values do not
prove a missing load-cell stream. Use total FDCAN counter deltas and receiver
observations until those diagnostics support the transport wrapper.

For live route diagnosis over ST-Link, set `g_telemetry_diag_request` to 1 and
wait for it to return to 0. The telemetry thread exports runtime and topology
JSON into `g_telemetry_diag_runtime` and `g_telemetry_diag_topology`, with result
codes and `g_telemetry_diag_sequence` marking completion. These snapshots are
on-demand only. Read the buffers while the request is idle; do not call router
functions from GDB while firmware is halted. Runtime JSON includes per-type TX
counts, and topology JSON includes each announcer's last-seen time and age.

Each KG1000/KG50 network value is the mean of one fixed bin (20 ms fast,
50 ms KG50) of 3- or 5-sample running medians of the raw conversions, binned
on the microsecond sample clock (`daq_median.h`). SD keeps every unfiltered
conversion with the same microsecond time, so the network stream can be
rebuilt from SD exactly (tests/test_launch_supply_log.py). GroundStation
applies display calibration; SD raw records separately retain calibrated
values and calibration coefficients. See Microchip MCP3561/2/4R datasheet
DS20006391C, conversion-time table, and docs/data-pipeline.md for the
bandwidth and delay of each filter.
# SD initialization limits

The SDMMC kernel runs at 80 MHz; divider 2 limits card transfers to 20 MHz
without requiring UHS negotiation. Keep `SDMMC1.ClockDiv=2` in CubeMX.
Keep SDMMC hardware flow control enabled in both CubeMX and the generated
handle configuration: polling transfers share CPU time with acquisition and
networking. The block adapter waits for card programming to complete between
writes, with a bounded timeout and RTOS yields. Partition boot-sector writes
use the mounted partition offset rather than overwriting the partition table.
The board CMake applies `sd_hal_limits.h` to HAL sources, limiting software
status waits to 2 seconds rather than the vendor's effectively infinite wait.
The FileX block adapter uses polling HAL transfers, not DMA. Its CPU-written
read buffer must not be cache-invalidated before copying to FileX. Host tests
cover multi-chunk read/write integrity and propagation of HAL errors; these
tests do not prove that a physical card mounts or accepts writes.
CSV rows may enter the fixed-size queue after its initialization while the
writer mounts the card. This retains early network rows without blocking
acquisition; a slow or absent card still causes explicit bounded backpressure.
An unavailable card must not prevent network telemetry. Automatic provisioning
can erase a card when the DAQ marker is absent; back up existing files first.

## 50 kg load cell

The MCP3564R scans CH0 (1000 kg) and CH1 (50 kg), each single-ended against
AGND. The schematic maps P7 through AMP1 to CH0 and P8 through AMP2 to CH1;
the onboard amplifiers already convert each bridge's differential signal to
a ground-referenced voltage. See [load-cell wiring and diagnostics](docs/loadcell-inputs.md).
The ADC's 32-bit tagged output identifies the channel; only data-ready readings
are queued. A TIM2 compare starts every 1 ms frame; each scan is a one-shot
SCAN cycle that returns the ADC to standby, and the next scan's configuration
is written by DMA in standby, so no write ever restarts a running conversion.
Falling data-ready edges launch one five-byte SPI DMA transaction (opcode,
STATUS, four tagged data bytes). Only healthy active-low data-ready STATUS
results enter the sample queue. `DAQ_ADC_READ_RATE_HZ` is the exact schedule
rate and sizes the drain/batch budget. Errors and missing completion
callbacks recover in the acquisition thread; no blocking SPI command runs in
an ISR. A DMA owner
that remains busy for 20 ms records `g_mcp3564r_dma_timeout_count`; its buffers
and CS remain owned until HAL abort succeeds. SPI2 uses SYSCLK160 MHz divided
by16, so a healthy five-byte wire transaction takes4 us; this20 ms bound is a
fault deadline, not a sample period.

On this STM32U585, both 32-byte DMA buffers are aligned to 32 bytes and pinned to
`.bss.adc_dma` in internal SRAM, inside startup's zero-fill interval. Both
application linker scripts reject placement outside 0x20000000..0x200C0000 or
outside the zeroed BSS interval. [ST's DCACHE training, page 2](https://www.st.com/resource/en/product_training/stm32u5-system-data-cache.pdf)
explains that DCACHE1 bypasses internal SRAM on this device. The ADC driver
therefore uses memory barriers before DMA launch and before consuming its
completed data, and performs no polling DCACHE maintenance in interrupts.

SD raw records identify CH0 as `kg1000_v` and CH1 as `kg50_v` (P6: `kg50_p6_v`;
P5, the selectable 1000 kg input: `kg1000_p5_v`, see [analog-inputs.md](docs/analog-inputs.md#selectable-p5-1000-kg-input))
and retain the ADC code, ADC-pin volts (the calibration input), calibrated kg,
and acquisition timestamp. KG1000/KG50 telemetry and SD values are
ADC-pin volts; firmware before this change used a historical raw scale (one
raw unit is 16000/921 V) and stored calibrations are converted once at boot
(see [load-cell inputs](docs/loadcell-inputs.md)). Separate slow diagnostic rows `kg1000_window_v`
(CH0) and `kg50_window_v` (CH1) use the nominal internal 2.4 V reference
and the configured ADC gain of 1.
The `KG50` payload is the mean of one 50 ms bin of the 5-sample running
median of the `kg50_v` (or `kg50_p6_v`) records.
Every file header includes the 50 kg polynomial coefficients, input shift, and
tare offset; calibration changes rotate files as for the original channel.

GroundStation has a separate **50kg** load-cell tab and calibration sensor.
With the cell unloaded, capture zero; then capture one or more known masses
in kg, fit the calibration, and save it. Confirm zero and a known mass again.
Until calibrated, the identity defaults are volts, not measured kg.
GroundStation records `KG50` and `LOADCELL_50_WEIGHT_KG` separately, and test-fire
CSV exports include timestamped 50 kg raw/calibrated rows. This channel does
not change the existing 1000 kg fill-control input.

`DAQ_KG50_CALIBRATION` (ID 138) carries seven float32 values
`[c0,c1,c2,c3,c4,x0,tare]`, evaluated as
`c0+c1*x+c2*x^2+c3*x^3+c4*x^4-tare`, where `x=volts-x0`.
GroundStation publishes this managed variable on save and serves it after
reconnect. DAQ persists it alongside the original calibration, migrating older
four-float stored records without changing their coefficients. The existing
ID 137 payload remains four floats. Actual coefficients require unloaded and
known-weight measurements; they cannot be inferred from the 50 kg rating.

ADC format and scan configuration follow the
[Microchip MCP3561/2/4R datasheet](https://www.microchip.com/content/dam/mchp/documents/APID/ProductDocuments/DataSheets/MCP3561_2_4R-Data-Sheet-DS200006391C.pdf),
sections 5.6, 5.15, and 8.8.

## Temperature compensation

ADC temperature telemetry and per-cell thermal offset calibration are described
in [Temperature compensation](docs/temperature-compensation.md). New live
calibration captures retain ADC temperature; learn drift using unloaded captures
at different stabilized temperatures, then capture zero/mass and save.

## Additional analog inputs

All eight SAR inputs, six auxiliary MCP inputs, current sensors and power
monitors are supported at a default 10 Hz. See [the connector and telemetry
map](docs/analog-inputs.md) for pinouts, nominal units, GroundStation testing
configuration, and the additional load on acquisition/network/SD.

## Live input faults

The DAQ checks its inputs while it acquires and reports `DAQ_INPUT_HEALTH`
(28 UInt32 words, version 3, unreliable, priority 0) once a second, and early
(at most every 200 ms) when a new fault episode starts. The checks are:

- DAQ supply (VMAIN) below 12.5 V, recovering at 13.0 V; every dip is counted.
  VMAIN is converted against the measured VDDA (VREFINT), not an assumed 3.3 V.
- +3V3A (STM32 VDDA, MCP3564R AVDD) above 3.45 V or below 3.15 V. A
  saturated analog front end can lift it through its clamp diode.
- MCP3564R over range, per channel: any conversion with |code| > 2^23 - 1
  (beyond +/-VREF/GAIN). It is reported now/latched/counted, kept on SD with
  a flag and never published as a value (+/-INFINITY instead, shown as OVR).
- KG1000 at the ADC full scale (VREF) or the amplifier low rail (0.0434 V).
- The selected KG50 input at its rail: +/-VREF on AMP2, +/-VREF/16 on P6.
- P6 only: the two sense legs (CH2 = P6/3 S+, CH3) more than 50 mV apart,
  or their mean outside 0.6-1.8 V (bridge excitation or both leads lost).
- Chamber transducer below 0.05 V (or half its live zero) for 2 s. The
  installed 0-5 V PX309 reads about 0 V when vented, so for it this runs only
  in the launch burn window, T0 + 1.5 s to T0 + 5 s (T0 from `DAQ_LOG_CLOCK`):
  no warning at rest, during fill, or with no launch scheduled. A transducer
  with a live zero (1-5 V, 0.5-4.5 V; `DAQ_CHAMBER_LIVE_ZERO_V`) is checked
  at all times.

Each fault is debounced, has level and time hysteresis, counts its episodes
since boot, and is latched until the next report, so a dip between two
reports is never lost. No excitation rail is measured on this board, so the P6
leg mean is the only excitation check. The thresholds, with the test-fire
data behind them, are in `Core/Inc/daq_input_fault_config.h` (compile-time);
the word layout is in `Core/Inc/daq_input_faults.h`. GroundStation shows the
faults in a DAQ input-health block and raises warnings. They never block an
operator action and never change acquisition.

## Hardware watchdog

[Board watchdog configuration and validation](docs/watchdog.md). Build with
`./build.py build --release --watchdog`.
Watchdogs are enabled by default and require the matching bootloader.
Use `--no-watchdog` only for a diagnostic build.

## SEDSnet build configuration

Use `python3 build.py build --release --sedsnet-ref dev` to build the current
SEDSnet `dev` commit. The same option is accepted by `test` and `flash`.
Normal builds continue to select `main`. Each branch has its own source cache;
when the network is unavailable the last usable on-disk source is retained.
The selected revision is printed during configure. An explicit CMake source
override remains local and is never fetched or reset.

The firmware needs SEDSnet 11.0.0 or later: configure stops with a message
when the selected source predates it (`cmake/prepare_sedsnet.cmake`), as a
stale 10.x offline cache would. SEDSnet 11's delta batching is off on this
board: the build sets `SEDSNET_BATCH_DELTA`, `SEDSNET_BATCH_ZSTD` and
`SEDSNET_ZSTD_WORKSPACE` off (`cmake/sedsnet_fetch.cmake`) and
`Core/Src/telemetry.c` sets `batch_max_delay_ms = 0` in the runtime tuning,
which it reads from the SDK first so the fields 11.0.0 added keep their
defaults. Frames and link capability bits are those of SEDSnet 10.0.x.

### Default TLSF and compact storage

```sh
python3 build.py build --release
```

This selects the latest compatible SEDSnet `main` commit and initializes a 8192-byte,
64-handle arena before the router starts. It uses the existing allocator
pool and leaves ThreadX scheduling unchanged. Compression stays disabled.
Use `--packet-store heap` to disable the arena, including in a previously enabled build cache.
Startup fails cleanly if the reservation does not fit; router retries reuse
the arena. TLSF and compact stores are the defaults; physical hardware qualification remains separate.

`--allocator tlsf` selects the board-owned TLSF allocator for SEDSnet.
ThreadX scheduling and thread stacks retain their existing ownership. The defaults are `tlsf` and `compact`. Use `--allocator threadx --packet-store heap` for an explicit fallback.
TLSF coalesces adjacent free blocks; packet-arena compaction is a separate option.

### HVAIN1 chamber pressure and analog power

The default chamber sensor is the OMEGA PX309-1KG5V: 0–1000 psig,
0–5 V output, 9–30 V excitation. The checked-in schematic sheet 9 traces
P4 / HVIN HVAIN1 through R27/R31 (10k/1k), U8B and R28 to U7 CH6;
HVAIN2 is CH7. P4 pin 6 supplies +12VA, pin 1 supplies +3V3A, and
pins 2/5 are ground; the PX309 excitation must not use the 3.3 V supply.
Firmware selects CH6 by default, reverses the 11:1 divider,
and converts connector volts to psi at 200 psi/V. Out-of-range measurements
are preserved, not clamped. The chamber PT is a fast channel: converted with
KG1000 in every 1 ms frame, published in the combined KG1000/pressure/
connector-V packet at 50 Hz (20 ms bins), and every conversion is on SD with a
microsecond timestamp.

`DAQ_CHAMBER_ADC_CHANNEL=-1` explicitly disables the chamber channel; KG1000
is then the only fast channel and the scalar `KG1000` packet is used.

The driver owns a 128-entry fresh-conversion FIFO (42 ms at 3000
conversions/s). Acquisition drains up to 11 records every 2 ms into copied SD
batches. A full FIFO increments ADC overruns;
SD admission and storage errors have separate counters. A frame whose SPI is still
busy at the next tick is skipped and counted (`g_mcp3564r_diag`, also in
DAQ_INPUT_HEALTH v3). The host frame-engine simulator (tests/acq_engine_sim.c)
runs the production driver against a modelled ADC, SPI DMA and TIM2; it proves
the schedule and fault handling as coded, not the hardware conversion times.

PC4/+12VA_EN drives U17 TPS7A4501 SHDN directly: HIGH enables the analog rail.
Startup already asserts HIGH once, waits 10 ms, and now reads the GPIO back
before touching the ADC. `g_mcp3564r_12v_enable_readback` is UINT32_MAX before
initialization, then0/1; a low readback stops initialization with status 4. This
is logic-level readback, not a voltage measurement. Setup then requires the
device to answer: the STATUS byte of its ADCDATA read must carry address 01
(`g_mcp3564r_last_status`; 0x00/0xFF means nobody drives MISO), else
initialization stops with status 3 instead of starting a frame engine that
would never convert. A failed bring-up is retried by the acquisition thread
with backoff (0.1 s doubling to 5 s) while the STM32 analog path keeps
running, and a failing device re-initialisation after a fault is retried
every 100 ms (`g_mcp3564r_recovery_failures`). The schematic net is named
+12VA, but R61/R65 (9.1k/820) imply approximately 14.64 V nominal using the
regulator's 1.21 V reference; verify actual excitation on hardware. Firmware does
not change the regulator or cycle other rails.

Sensor and conversion references: [OMEGA PX309](https://assets.omega.com/pdf/test-and-measurement-equipment/pressure/pressure-transducers/PX309-100mv.pdf),
[Microchip MCP3564R](https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP3561_2_4R-Data-Sheet-DS200006391C.pdf),
[TI TPS7A45](https://www.ti.com/lit/ds/symlink/tps7a45.pdf).

### Launch-log receipt diagnostics

`DAQ_LAUNCH_LOG_STATUS` is a low-priority, unreliable seven-word UInt32 companion
report sent every five seconds alongside existing board/SD health. It reports the
**actual storage** session and cutoff UTC milliseconds, plus the last receiver
accepted clock revision, each as low/high UInt32 words. The final word contains
flags: bit 0 services initialized, 1 card ready, 2 deadline anchored, 3 launch
admission cutoff reached, 4 current session raw launch file open, 5 current session
telemetry launch file open, 6 final launch media flush pending.

The revision becomes visible after storage considers the update. An expired or
closed session can refuse a late correction even though the receiver accepted its
revision: compare both the exact stored pair and revision to confirm application.
The snapshot performs no SDK clock reads, I/O, formatting or deadline transitions.
Open-file flags can remain set while pre-cutoff records drain. Cutoff reached with
no open files or pending-flush flag does **not** prove lossless capture or that a
launch file ever opened; use the separate write, flushed and dropped counters.
This status adds visibility only and does not introduce a launch gate.


### SD recording folders

New CSV files are created in `/NO_UTC/` when a valid calendar clock is unavailable,
`/UTC/` for ordinary timestamped recordings, and `/LAUNCH/` for launch-session
recordings regardless of clock availability. Directory names describe the context
at **file creation**. Captured row timestamps, source clocks, sequences, calibration,
raw ADC samples and remote valve pressure are retained unchanged. Valid zeros are
retained. No historical files are moved or removed.

A regular session file goes to `/UTC/` when UTC is known as it is created, or
`/NO_UTC/` otherwise, and stays there for its whole session even after network
time arrives (a boot session therefore usually lives in `/NO_UTC/`; the session
after a launch is in `/UTC/`). Launch-window files always go to `/LAUNCH/`. This
avoids relabelling queued old samples as UTC or adding clock-triggered
filesystem work to an acquisition turn. The launch file stops 20 seconds after
T0. Files keep the existing basenames and 13-column CSV schema. Directory, collision and media errors retain the existing owner/retry
behavior rather than discarding samples. FileX operations remain writer-thread only.

`FirmwareSimulator/scripts/inspect-sd-records.py` reads legacy root CSV files and
new folders recursively, including when inspecting a card image. Supplying a
folder to the updated inspector discovers nested CSV files without moving them.


### OX tank pressure in the main launch recording

`VALVE_PRESSURE_SD_V1` from node `VB` owns the remote `valve_pressure_psi`
channel: the valve-board ADC code and its firmware-calibrated psi are stored
unchanged, including valid zeros. File comments identify the source, type,
units, capture period and source-sequence domain. This is not DAQ chamber PT
and does not use Ground Station pressure recalibration.

When the VB capture UTC is known, each of the four 4ms samples is routed by
its capture time: Launch acceptance inclusive through T+20s exclusive goes into the
`DAQ_LAUNCH` file; earlier samples go into the regular session file before the
launch and later ones into the new session file after it. A crossing batch is
split without duplicating rows. Missing UTC remains explicitly local in the
existing `time_source` column and follows the receive-time route; no
receipt-time UTC is substituted for a remote capture. Raw, psi, both source clocks and sequence
remain available in the same 13-column format. The mask is frozen at atomic
queue admission in existing message padding; pressure queue storage stays64B
per batch and its existing200-batch capacity.

The superseded file at each transition stays open for one second plus until no
queued row still belongs to it, so late VB batches and queued rows reach it; the
writer buffers through every close/open. A packet that arrives after the launch
file was finished is kept in the following regular session file rather than
reopening the launch file or creating a second one. Clock corrections do not
restamp queued rows. Consumers should still read all parts recursively in case
a session reached the 3 GiB split.
