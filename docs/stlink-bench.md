# ST-Link bench link

`tools/daq_bench` operates the DAQ with only an ST-Link plugged in, for example
on the bench with no CAN network. It reads every ADC channel and sets the DAC
(DC levels within the 0.10–2.00 V limit at the P10 connector). The firmware side is
`Core/Src/daq_bench_link.c` (UART glue) and `Core/Src/daq_bench_proto.c`
(framing and request handling, host-tested).

## Connection

The DAQ's USART1 (PA9 TX, PA10 RX) is wired to the STDC14 debug connector J4:
pin 13 is the MCU's RX (`UART1.RX`) and pin 14 its TX (`UART1.TX`). STDC14
reserves those pins for the ST-Link **virtual COM port**, so an ST-Link with
a VCP on its STDC14 cable carries the link and SWD over the same USB cable:

- **STLINK-V3MINIE** (the team's probe), STLINK-V3SET/V3PWR with the STDC14
  cable: supported. The VCP appears as `/dev/ttyACM*` on Linux,
  `/dev/cu.usbmodem*` on macOS and `COMx` on Windows.
- ST-LINK/V2 and V2 clones have no VCP on this connector: not supported. A
  3.3 V USB-UART adapter on J4 pins 13/14 (or ribbon J1 pins 5/7) and GND
  works the same way.

Serial settings: 115200 baud, 8N1, no flow control (the CubeMX USART1
configuration). Drivers: none on Linux/macOS (CDC-ACM); on Windows install
ST's STSW-LINK009 ST-Link driver. On Linux, add yourself to the group owning
the port (`dialout` or `uucp`) or install ST's udev rules. No OpenOCD or
debugger is needed and the CPU is never halted. A debugger may stay attached
over SWD at the same time.

USART1 is also on the ribbon connector J1 (pins 5 and 7). Firmware built with
the default CAN transport never uses the ribbon UART, but a ribbon partner
that drives J1 pin 7 would collide with the ST-Link's TX: unplug the ribbon
(or make sure the far side's TX is idle) when using the bench link. The
firmware pulls PA10 up so an unconnected line reads idle, and pauses
reception for a second whenever it sees more than 200 receive errors in a
second.

## Firmware behaviour

- Compiled in by default (`ENABLE_DAQ_BENCH_LINK`, CMake). Left out when the
  board-link UART telemetry transport owns USART1.
- **Silent until asked.** The board never transmits on USART1 before it has
  received a CRC-valid request. A session lasts while requests keep coming
  (a running stream does not count: the host sends some request, e.g.
  GET_STATUS, at least every 5 s); after 5 s without one the board stops
  streaming, turns off any DAC output the bench started (off reason 1,
  commanded), and goes quiet again. A partial frame that stops arriving for
  50 ms is discarded, so line noise cannot swallow the next request.
- One low-priority ThreadX thread (priority 6, round-robin with the other I/O
  workers, 3 KiB stack) polls every 2 ms during a session and every 20 ms
  otherwise. Reception and transmission are interrupt driven at NVIC
  priority 6, so the priority-0 acquisition interrupts never wait for it.
  The acquisition thread copies its latest conversion of each channel into a
  sequence-locked snapshot only while a session is open.
- Reading channels never affects SEDSnet, SD logging or acquisition rates.

### DAC control: who owns the output

The network (GroundStation over SEDSnet) always has priority:

- The bench may drive the DAC only while the **network is down**: no CAN frame
  of any kind for 3 s (and no station DAC command). Any CAN traffic turns
  every bench output off within one 50 ms service tick (`off_reason` 6,
  "network") and further bench requests are refused with result 8
  (`REFUSED_NETWORK`). Unplug CAN (or power the bus down) to use the bench
  DAC.
- A bench request never touches a channel the station is driving.
- A station command for a channel replaces a bench output on it at once, and
  station "all off" stops bench outputs too.
- If the DAQ has a cached flight state, it must be Startup or Idle; no state
  (the usual bench case) is allowed.
- ABORT, a flight-state change out of Startup/Idle and a hardware fault stop
  bench outputs exactly like station outputs.
- Each bench output has a lease (1–10 s, default 3 s): the host repeats its
  SET_DAC while the output should stay on. A host that crashes or is
  unplugged leaves the output off within the lease.
- The bench sets DC levels (SET_DAC) and, from protocol 2.1, every built-in
  waveform the station can play (SET_WAVE: DC, square, sine, triangle,
  staircase, sawtooth, chirp, noise; an arbitrary table needs the station's
  verified upload and stays the station's). Levels are **P10 connector
  volts**; the board divides by its output gain (`DAQ_DAC_OUTPUT_GAIN`,
  default 1: the unreworked hardware, so pin = connector) for the pin. Every request is range-checked over the whole
  waveform (DC: the level; others: offset − amplitude and offset +
  amplitude): outside 0.10–2.00 V at the connector it is refused with
  result 7 (`OUT_OF_RANGE`) and the output is unchanged. Timing values
  (frequency, steps, dwell, sweep, duty, lease) are clamped exactly as for
  the station and reported in STATUS. The write-level guard in `daq_dac.c` clamps to the same limit
  using the measured VDDA as a last resort.

Builds without telemetry or without the CAN transport report
`dac_control = 0` and answer every SET_DAC with result `0xF0`
(unavailable); reading channels still works.

## Protocol, version 2 (minor 3)

Version 2 made every DAC level connector volts and added the output gain
to INFO; a version-1 host (whose levels were pin volts) gets ERROR 1.

Minor 1 keeps the frame version (2) and extends three replies at their end:
INFO (44 → 88 bytes), STATUS (80 → 224) and SAMPLE (301 → 313), each
extension starting with the minor number; it adds SET_WAVE (0x06) and gives
the reserved byte 3 of every SAMPLE MCP entry a meaning (the invalid
reason). The host tool accepts the 2.0 lengths (older firmware: the new
fields read as absent) and any length from the 2.1 one up, so a later minor
can append again. A 2.0 host refuses the longer replies: update the tool
with the firmware.

Minor 2 appends 16 bytes to STATUS (224 → 240: the KG50 input and who set
it, the DAQ's thread CPU load, the acquisition cycle time and overruns),
uses SAMPLE byte 304 for the KG50 input, adds the invalid reason 6 (not
selected) and the SET_KG50 request (0x07 → KG50_RESULT 0x87).

Minor 3 changes no layout. The DAC channel index c in SET_DAC, SET_WAVE,
DAC_RESULT, STATUS and SAMPLE is now the **board output** OUTc+1:
0 = OUT1 = P10 pin 5 (PA5, DAC1 OUT2), 1 = OUT2 = P10 pin 2 (PA4, DAC1
OUT1), as on the station's wire and in the SD rows
([dac-validation.md](dac-validation.md), `Core/Inc/daq_dac_map.h`). Before
minor 3, c was the MCU channel DAC1 OUTc+1, so channel 0 drove PA4 / P10
pin 2. Minor-3 firmware also selects the ADC4 readback mux per conversion,
so the two readbacks no longer show the same output. The host tool refuses
to drive the DAC of an older board (turning an output off still works);
update the firmware. The minor bytes of the INFO, STATUS and SAMPLE
extensions read 3.

All integers little endian; `f32` is IEEE-754 binary32.

### Frame

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0xA5` |
| 1 | 1 | `0x5A` |
| 2 | 1 | protocol version (2) |
| 3 | 1 | type |
| 4 | 1 | sequence: chosen by the host, echoed in the reply |
| 5 | 2 | payload length `n` (0–320) |
| 7 | n | payload |
| 7 + n | 4 | CRC-32/IEEE (as `zlib.crc32`) of bytes 2 .. 6 + n |

A receiver scans for `A5 5A`, then reads the header. A length above 320 or a
CRC mismatch drops one byte and resumes scanning, so noise or a partial frame
costs only its own bytes.

### Types

| Request | Code | Payload | Reply |
|---|---|---|---|
| HELLO | 0x01 | none | INFO 0x81 |
| GET_STATUS | 0x02 | none | STATUS 0x82 |
| READ | 0x03 | none | SAMPLE 0x83 |
| STREAM | 0x04 | u16 rate_hz (0 stops; at most 20) | STREAM_ACK 0x84 (u16 rate), then SAMPLE frames carrying the STREAM's sequence |
| SET_DAC | 0x05 | 12 bytes, below | DAC_RESULT 0x85 |
| SET_WAVE | 0x06 | 40 bytes, below (minor 1) | DAC_RESULT 0x85 |
| SET_KG50 | 0x07 | 4 bytes, below (minor 2) | KG50_RESULT 0x87 |
| — | 0xFF | ERROR: u8 code, u8 request type, u8 board protocol version | |

Error codes: 1 version mismatch (the frame's version byte is not the board's;
the board's version is in the third byte), 2 unknown type, 3 bad length,
4 bad value (channel, enable flag, non-finite level, request id 0, stream
rate above 20; SET_WAVE: an arbitrary or unknown waveform, unknown flags),
5 busy (a SET_DAC or SET_WAVE is still being applied). The board always
frames its replies with its own version (so a version-1 request gets a
version-2 ERROR 1); a host must check the version byte of every frame it
receives and refuse to continue on a mismatch.

Requests are answered in order. A STREAM stays active until STREAM 0 or the
session ends. SAMPLE frames for a stream are paced by the board; if the link
is busy a sample is skipped, never queued.

### INFO (88 bytes; 44 from a 2.0 board)

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | protocol version |
| 1 | u8 | board kind (1 = DAQ) |
| 2 | u8 | DAC channels (2) |
| 3 | u8 | MCP3564R channels in SAMPLE (9) |
| 4 | f32 | DAC minimum, P10 connector volts (0.10) |
| 8 | f32 | DAC maximum, P10 connector volts (2.00) |
| 12 | f32 | DAC nominal reference (3.3) |
| 16 | u16 | lowest DAC code (125 at gain 1; 63 at gain 2) |
| 18 | u16 | highest DAC code (2481 at gain 1; 1240 at gain 2) |
| 20 | u16 | lease minimum ms (1000) |
| 22 | u16 | lease maximum ms (10000) |
| 24 | u16 | lease default ms (3000) |
| 26 | u16 | maximum stream rate Hz (20) |
| 28 | u8 | flags: bit 0 = this build can drive the DAC from the bench |
| 29 | u8 | analog values in SAMPLE (17) |
| 30 | u16 | maximum payload (320) |
| 32 | f32 | output gain: connector volts per DAC-pin volt (the build's `DAQ_DAC_OUTPUT_GAIN`: 1 for the unreworked hardware) |
| 36 | f32 | DAC minimum, pin volts (connector minimum / gain: 0.10 at gain 1) |
| 40 | f32 | DAC maximum, pin volts (connector maximum / gain: 2.00 at gain 1) |

Minor 1, what SET_WAVE accepts (the waveform engine's own constants; build
wave controls from these, not from host constants):

| Offset | Type | Field |
|---|---|---|
| 44 | u8 | minor (1) |
| 45 | u8 | wave flags accepted: bit 0 ramp down (sawtooth), bit 1 log sweep (chirp) |
| 46 | u16 | waveforms SET_WAVE accepts, bit w = waveform w (0x00FF: DC..noise; 0 without DAC control) |
| 48 | f32 | frequency minimum Hz (0.01): periodic, chirp start/stop |
| 52 | f32 | frequency maximum Hz (10000) |
| 56 | f32 | noise sample rate minimum Hz (1) |
| 60 | f32 | noise sample rate maximum Hz (200000, the DAC update limit) |
| 64 | u16 | staircase steps minimum (2) |
| 66 | u16 | staircase steps maximum (256) |
| 68 | u32 | staircase dwell minimum ms (10) |
| 72 | u32 | staircase dwell maximum ms (20000) |
| 76 | u32 | chirp sweep minimum ms (100) |
| 80 | u32 | chirp sweep maximum ms (600000) |
| 84 | u16 | square duty minimum, x65536 (656 = 1 %) |
| 86 | u16 | square duty maximum, x65536 (64880 = 99 %) |

Waveform numbers (as the station's `DAQ_DAC_COMMAND`): 0 DC, 1 square, 2 sine,
3 triangle, 4 staircase, 5 sawtooth, 6 chirp, 7 noise, 8 arbitrary (station
only).

Hosts take the DAC limits from INFO; they are the board's own constants.
Check the gain against the hardware: the DAQ boards are unreworked and built
with gain 1. A board ever fitted with the x2 U19 rework must be built with
gain 2; built with gain 1 it would put twice the requested level on P10.

### STATUS (240 bytes; 224 from a 2.1 board, 80 from a 2.0 board)

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | uptime ms |
| 4 | u8 | network up (CAN traffic within 3 s) |
| 5 | u8 | flight state known |
| 6 | u8 | flight state (0xFF unknown) |
| 7 | u8 | bench gate: the result a bench SET_DAC would get now (0 = allowed) |
| 8 | f32 | VDDA used by the guard (measured, or 3.3 nominal before the first reading) |
| 12 | u16 | guard lowest code for that VDDA |
| 14 | u16 | guard highest code |
| 16 | u32 | codes the write-level guard has clamped since boot (expected 0) |
| 20 | u32 | frames received with a valid CRC |
| 24 | u32 | frames dropped (CRC or length) |
| 28 | u32 | reserved |
| 32 + 24c | | DAC channel c (0 = OUT1 = P10 pin 5/PA5, 1 = OUT2 = P10 pin 2/PA4): |
| +0 | u8 | active |
| +1 | u8 | owner (0 network, 1 bench) |
| +2 | u8 | off reason (0 none, 1 commanded, 2 flight state, 3 abort, 4 lease, 5 hardware, 6 network) |
| +3 | u8 | result of the last bench request |
| +4 | u32 | request id of the last bench request |
| +8 | f32 | applied level, P10 connector volts (NaN when off) |
| +12 | f32 | DAC data register, pin volts (NaN when off) |
| +16 | f32 | ADC4 readback of the output, volts (NaN when off) |
| +20 | u16 | DC code (0 when off or periodic) |
| +22 | u16 | reserved |

Minor 1, acquisition health. Status bytes are 0xFF before their first
attempt; ages are 0xFFFFFFFF when nothing was ever sampled. Troubleshooting
below explains each code.

| Offset | Type | Field |
|---|---|---|
| 80 | u8 | minor (1) |
| 81 | u8 | parts running: bit 0 STM32 analog path (ADC1/ADC4, DAC readback), bit 1 MCP3564R |
| 82 | u8 | parts attempted at least once (same bits) |
| 83 | u8 | MCP3564R engine: bits 0–3 state (0 stopped), bit 4 SPI DMA busy, bit 5 recovery pending |
| 84 | u8 | `g_daq_board_init_status`: 0 ok, 1 ADC1, 2 ADC4, 3 DAC, 4 MCP3564R |
| 85 | u8 | `g_mcp3564r_init_status`: 0 ok, 2 SPI transfer failed in HAL, 3 no device answer, 4 +12VA_EN read back low |
| 86 | u8 | `g_mcp3564r_12v_enable_readback` (0/1) |
| 87 | u8 | `g_daq_board_sample_status`: 0 ok, 1 ADC1, 2 ADC4, 3 DAC readback, 4 MCP3564R |
| 88 | u16 | STATUS byte of the latest MCP3564R setup (0x13/0x17 healthy; 0x00/0xFF nobody answering; 0xFFFF none yet) |
| 90 | u16 | reserved |
| 92 | u32 | bring-up attempts |
| 96 | u32 | attempts that left a part down |
| 100 | u32 | acquisition cycles sampled |
| 104 | u32 | acquisition cycles that failed (`g_daq_sample_fail_count`) |
| 108 | u32 | ms until the next bring-up retry (0: none pending) |
| 112 | u32 | age of the latest MCP3564R conversion, ms |
| 116 | u32 | age of the latest STM32 analog reading, ms |
| 120 | u32 | MCP3564R frames (1 kHz while the engine runs) |
| 124 | u32 | scans whose DRDY never came (no conversions: device unpowered or IRQ line) |
| 128 | u32 | invalid STATUS bytes during acquisition |
| 132 | u32 | device re-initialisations after a fault |
| 136 | u32 | re-initialisations that failed (retried every 100 ms) |
| 140 | u32 | SPI DMA completions that never came |
| 144 + 40c | | DAC channel c applied waveform (zero while off): |
| +0 | u8 | waveform |
| +1 | u8 | wave flags |
| +2 | u8 | clamp flags: bit 0 offset, 1 amplitude, 2 frequency, 3 steps, 4 dwell, 5 lease, 6 duty, 7 sweep |
| +3 | u8 | reserved |
| +4 | u16 | staircase steps |
| +6 | u16 | start phase, turns x65536 |
| +8 | u16 | square duty, x65536 |
| +10 | u16 | lease ms |
| +12 | f32 | amplitude (peak), connector volts |
| +16 | f32 | offset (DC: the level), connector volts |
| +20 | f32 | requested frequency Hz (chirp start; noise sample rate) |
| +24 | f32 | chirp stop frequency Hz |
| +28 | f32 | actual frequency after timer quantisation, Hz |
| +32 | u32 | staircase dwell ms |
| +36 | u32 | chirp sweep ms |

Minor 2:

| Offset | Type | Field |
|---|---|---|
| 224 | u8 | minor (2) |
| 225 | u8 | KG50 input now scanned: 0 AMP2/P8 (CH1), 1 P6 differential (CH9) |
| 226 | u8 | who set it this boot: bit 0 restored from flash, bit 1 the station, bit 2 the bench (none: firmware default P8) |
| 227 | u8 | reserved |
| 228 | u16 | DAQ thread CPU load, per mille, over the window below (0xFFFF: no window yet) |
| 230 | u16 | that window, ms (about 1 s) |
| 232 | u16 | latest acquisition cycle, ms (the period is 2 ms) |
| 234 | u16 | longest acquisition cycle since boot, ms |
| 236 | u32 | acquisition cycles that overran the period |

The CPU load comes from ThreadX's context-switch hooks
(`TX_ENABLE_EXECUTION_CHANGE_NOTIFY`, `Core/Src/board_cpu_load.c`): each
switch adds the SysTick cycles the thread ran (about 20 instructions per
switch; SysTick keeps counting in the WFI idle wait). Busy means a thread
ran, including interrupts that preempted it; interrupts taken while idle
count as idle. Over SWD: `g_cpu_busy_cycles` (modulo 2^32, take
differences against SysTick time) and `g_cpu_load_permille` (the latest
window).

### SAMPLE (313 bytes; 301 from a 2.0 board)

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | uptime ms |
| 4 | u32 | sample counter |
| 8 | f32 | MCP3564R die temperature, deg C |
| 12 | f32 | VDDA, volts |
| 16 | u8 | MCP entries (9) |
| 17 + 22i | | entry i: |
| +0 | u8 | MCP3564R channel (0..7, 9 = P6 differential) |
| +1 | u8 | flags: bit 0 valid, bit 1 over range high, bit 2 over range low |
| +2 | u8 | unit of `calibrated`: 0 V, 1 kg, 2 psi |
| +3 | u8 | minor 1: why the entry has no current value: 0 ok, 1 acquisition not initialised, 2 MCP3564R bring-up failed (STATUS says why; retrying), 3 MCP3564R recovering from a fault, 4 no conversion of this channel yet, 5 older than 65.5 s, 6 (minor 2) not selected: CH9 while the KG50 input is P8 (0 from a 2.0 board) |
| +4 | u16 | age of the conversion, ms (65535 = older or never) |
| +6 | i32 | ADC code |
| +10 | f32 | ADC-pin volts |
| +14 | f32 | value as the SD raw record stores it (load cells: raw input; others: connector volts) |
| +18 | f32 | calibrated value as the SD raw record stores it |
| 215 | u8 | analog values (17) |
| 216 | 17 x f32 | SAR_IN1..8 (V), ISENSE1/2 (V), ISENSE1/2 (A), VMON pin (V), IMON pin (V), input voltage (V), input current (A), ADC1 aux (V) |
| 284 | u8 | DAC channels (2) |
| 285 | 2 x (f32, f32) | per DAC channel: data register volts, ADC4 readback volts (NaN when off) |
| 301 | u8 | minor (1) |
| 302 | u8 | acquisition parts running (as STATUS byte 81) |
| 303 | u8 | DAC channels on: bit c = channel c |
| 304 | u8 | minor 2: the KG50 input now scanned (0 P8/CH1, 1 P6/CH9; reserved in minor 1) |
| 305 | 2 x f32 | per DAC channel: commanded level (DC level or waveform offset), P10 connector volts; NaN when off |

DAC readback: both outputs have one. DAC1_OUT2 (PA5, board OUT1) and
DAC1_OUT1 (PA4, board OUT2) are routed inside the STM32U5 to ADC4
(`ADC_CHANNEL_DAC1CH2_ADC4` / `ADC_CHANNEL_DAC1CH1_ADC4`,
`DAC_CHIPCONNECT_BOTH`), read in the 100 ms STM32 analog pass while a
channel is on. Both share ADC4 channel 21; the firmware sets the ADC4_OR
selection for each conversion (see
[dac-validation.md](dac-validation.md#internal-readback)). They measure the DAC pin, not P10:
the board has no ADC on the U19 buffer outputs or the P10 nets (only a
loopback cable from P10 to an analog input measures the connector).
Connector volts are pin volts x INFO's gain (1 on the unreworked
hardware); per the schematic review the unreworked U19 may latch to a rail,
so verify P10 with a meter before trusting connector volts. The same two readbacks are in the station's `DAQ_DAC_STATUS`
(`readback_v` of each channel block).

Channel meanings follow [loadcell-inputs.md](loadcell-inputs.md) and
[analog-inputs.md](analog-inputs.md): CH0 is the 1000 kg load cell (P7,
calibrated kg), CH1 the AMP2/P8 input (KG50 when selected, kg), CH2..CH5 the
P6/P5 inputs, CH6/CH7 HVAIN1/2 (x11 divider; the chamber channel is
calibrated to psi), CH9 the P6 differential (PGA x16) KG50 input. MCP values
are the latest single conversion (not the network's median bins); STM32
analog values refresh every 100 ms. An MCP channel the current acquisition
profile does not scan stays invalid. CH9 in particular is converted only
while the P6 differential is the selected KG50 input (reason 6 otherwise);
see "KG50 input" below. For CH0, CH1, CH9 (kg) and the chamber channel (psi)
`value` is the raw volts the calibration started from: load cells at the ADC
pin, the chamber PT at its connector; the tool shows it beside the kg/psi
value and records it (with the code) in its CSV. MCP volts use the configured reference
(nominal 2.4 V; the current board's reference is about 2.2 V until its
repair), exactly like SEDSnet and SD.

Bench CSV exports append `kg50_input` from each SAMPLE, including after an
input change within one file. An absent or unreported input yields an empty
cell. Entries with unrecognized channel IDs are preserved in the final
`unmapped_mcp` column using the reported numeric channel and unit. See the
[bench recorder format](../tools/daq_bench/README.md) for the field meanings.

### SET_DAC (12 bytes) and DAC_RESULT (20 bytes)

SET_DAC:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | channel (0 = OUT1 = P10 pin 5/PA5, 1 = OUT2 = P10 pin 2/PA4) |
| 1 | u8 | enable (1 = drive the level, 0 = off) |
| 2 | u16 | lease ms (0 = default 3000; clamped to 1000..10000) |
| 4 | f32 | level, P10 connector volts |
| 8 | u32 | request id, nonzero, new for each request the host makes |

DAC_RESULT:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | channel |
| 1 | u8 | result |
| 2 | u8 | enable, as requested |
| 3 | u8 | reserved |
| 4 | f32 | requested level, connector volts |
| 8 | f32 | applied level: the code's nominal volts x gain (connector), NaN unless the bench now drives it |
| 12 | u32 | request id |
| 16 | u16 | DC code now played (0 unless the bench drives it) |
| 18 | u16 | reserved |

Results: 0 OK, 1 refused (flight state), 2 refused (unknown state; not used
by the bench gate), 3 bad request, 4 hardware error,
7 out of range (outside 0.10–2.00 V at the connector; nothing changed), 8 refused (network
up, or the station drives that channel), 0xF0 DAC control not built,
0xF1 the DAC service did not answer within 500 ms. Out-of-range requests are
refused by the board before they are queued; the host tool also refuses
them before sending. An off request (enable 0) is never refused, but it only
ever stops an output the bench itself started.

To hold a level, repeat the identical SET_DAC (a fresh request id each time)
well inside the lease, for example every second for the default 3 s lease.
An identical request refreshes the lease without restarting the output.

### SET_WAVE (40 bytes, minor 1)

The station's waveform parameters (DAQ-Board `docs/dac-waveforms.md`,
GroundStation `daq_dac::plan_command`), with levels in connector volts. The
reply is DAC_RESULT (its "requested level" is the offset). The same rules as
SET_DAC: network-down gate, station priority, flight-state and ABORT stops,
lease, and repeating the identical request (fresh request id) renews the
lease without restarting the waveform or its phase.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | channel (0 = OUT1 = P10 pin 5/PA5, 1 = OUT2 = P10 pin 2/PA4) |
| 1 | u8 | enable (1 drive, 0 off: the other fields are ignored) |
| 2 | u8 | waveform 0..7 (INFO bit mask) |
| 3 | u8 | flags: bit 0 ramp down (sawtooth), bit 1 log sweep (chirp) |
| 4 | u16 | lease ms (0 = default 3000; clamped to 1000..10000) |
| 6 | u16 | staircase steps (clamped 2..256) |
| 8 | u16 | start phase, turns x65536 (periodic and chirp) |
| 10 | u16 | square duty, x65536 (clamped 1..99 %) |
| 12 | f32 | amplitude, peak, connector volts (ignored for DC) |
| 16 | f32 | offset, connector volts (DC: the level) |
| 20 | f32 | frequency Hz: periodic, chirp start, noise sample rate |
| 24 | f32 | chirp stop frequency Hz |
| 28 | u32 | staircase dwell ms per step |
| 32 | u32 | chirp sweep ms |
| 36 | u32 | request id, nonzero |

### SET_KG50 (4 bytes) and KG50_RESULT (4 bytes), minor 2

SET_KG50: byte 0 the input (0 AMP2/P8 on CH1, 1 the P6 differential on CH9),
bytes 1–3 reserved. KG50_RESULT: byte 0 result (0 OK, 1 refused: flight
state, 8 refused: network up, 0xF0 not supported), byte 1 the requested
input, byte 2 = 1 when flash now holds it, byte 3 reserved.

## KG50 input (why CH9 can be blank)

The 50 kg load cell is wired to one of two inputs, chosen by the station's
managed variable `DAQ_KG50_INPUT`: AMP2/P8 (MCP CH1, the default) or the P6
bridge read differentially at PGA x16 (scan item CH9). The frame engine
gives the selected input the KG50 slot in every frame; the other input is
only as useful as its wiring:

- CH1 (AMP2/P8) is an ordinary single-ended input, so when P6 is selected it
  stays in the 10 ms auxiliary rotation and is reported in volts.
- CH9 is not a pin but the P6 pair converted differentially at gain 16. It
  is not scanned while P8 is selected: its legs CH2 and CH3 are always
  scanned single-ended (and checked for balance), and adding a gain-16
  differential conversion to the auxiliary rotation would put a second
  "KG50" record with a different meaning into SD and the network for an
  input that is usually not wired. So with the default selection CH9 shows
  reason 6, "not selected".

The bench can switch the input (`kg50-input p6`, or the KG50 box in the
desktop UI) with the DAC's bench rule: only while the network is down (no
CAN traffic for 3 s) and with no cached flight state outside Startup/Idle.
It goes through the station's own selection path and is persisted the same
way, so the board boots on it when no station is connected; as soon as the
station is connected it re-sends its own selection whenever the board
reports another one, so the station's setting wins. STATUS reports who set
the input this boot.

## Troubleshooting: every MCP3564R channel invalid

`status` (protocol 2.1) prints what is not running and why, with a hint;
`read` adds the same lines when an entry is invalid, and every invalid entry
carries its reason. Since 2.1 the acquisition never parks: a part that fails
is retried with backoff (0.1 s doubling to 5 s), the STM32 analog path runs
while the MCP3564R is down (and the reverse), and an MCP3564R that does not
answer its setup is reported (status 3) instead of started.

### Reading the diagnostics over SWD now (any firmware, no halt)

Older firmware (protocol 2.0, e.g. dev `846b041`) parks the acquisition
thread after one failed bring-up and reports nothing over the bench link.
Its globals can be read live through the same ST-Link, without halting or
resetting the board (`mode=HOTPLUG` attaches without a reset; memory reads go
through the debug port while the core runs). Use the ELF of the firmware
that is actually flashed (same commit and build directory):

```sh
ELF=build/Release_Script/DAQ-Board.elf
for s in g_daq_board_init_status g_mcp3564r_init_status g_mcp3564r_12v_enable_readback \
         g_daq_init_fail_count g_daq_sample_fail_count g_daq_sample_ok_count \
         g_daq_board_sample_status g_daq_raw_samples_drained_count g_mcp3564r_dma_timeout_count; do
  addr=$(arm-none-eabi-nm "$ELF" | awk -v s="$s" '$3 == s {print $1}')
  echo "$s @ 0x$addr"
  STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r32 0x$addr 4
done
# The 12-word MCP3564R frame-engine counters, and the bench capture flag (1 byte):
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r32 0x$(arm-none-eabi-nm "$ELF" | awk '$3 == "g_mcp3564r_diag" {print $1}') 48
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r8 0x$(arm-none-eabi-nm "$ELF" | awk '$3 == "g_daq_bench_capture" {print $1}') 1
```

Read twice a few seconds apart: counters that move matter more than values.
On dev `846b041` Release the addresses are, for example,
`g_daq_board_init_status` 0x200000f4, `g_mcp3564r_init_status` 0x2000011c,
`g_mcp3564r_12v_enable_readback` 0x20000118, `g_daq_init_fail_count`
0x200b8804, `g_daq_sample_fail_count` 0x200b8808, `g_daq_sample_ok_count`
0x200b880c, `g_mcp3564r_diag` 0x200b88c4; any rebuild can move them, so take
them from `nm`.

| Symbol | Value | Meaning |
|---|---|---|
| `g_daq_board_init_status` | 0xFFFFFFFF | bring-up never finished (thread not started, or still inside it) |
| | 0 | bring-up succeeded |
| | 1 / 2 | STM32 ADC1 / ADC4 calibration failed: VDDA (+3V3A) missing or the ADC clock; 2.0 firmware then stops all acquisition |
| | 3 | DAC init (cannot fail today) |
| | 4 | MCP3564R bring-up failed: see `g_mcp3564r_init_status` |
| `g_mcp3564r_init_status` | 0xFFFFFFFF | never attempted (an earlier stage failed) |
| | 0 | setup transfers completed. 2.0 firmware does not check that the device answered, so 0 does **not** prove an MCP3564R is there |
| | 2 | a setup SPI transfer failed in HAL (error or timeout) |
| | 3 | (2.1) transfers done but no valid STATUS byte: device absent, unpowered, or MISO stuck |
| | 4 | +12VA_EN (PC4) read back low after being driven high |
| `g_mcp3564r_12v_enable_readback` | 1 / 0 / 0xFFFFFFFF | PC4 logic level after enabling / stuck low / not reached. Not a +12VA voltage measurement |
| `g_daq_init_fail_count` | 0 / 1 | 1 on 2.0 firmware = acquisition parked for good (power-cycle after fixing the cause); 2.1 counts every failed retry |
| `g_daq_sample_ok_count` | rising | the acquisition loop runs (about 500/s) |
| `g_daq_sample_fail_count` | rising | a sample pass fails every cycle: see `g_daq_board_sample_status` (cannot happen today; stays 0) |
| `g_daq_raw_samples_drained_count` | rising | MCP3564R conversions reach the acquisition thread |
| `g_mcp3564r_diag` words 0–6 | frames, frames skipped, slots skipped, scans timed out, STATUS faults, unexpected channels, recoveries | frames rising at 1000/s = engine running; scans timed out rising at about the same rate = DRDY never asserts (no conversions); STATUS faults and recoveries rising together = the device answers garbage and is re-initialised in a loop |
| `g_mcp3564r_dma_timeout_count` | rising | SPI DMA completions lost |
| `g_daq_bench_capture` | 1 while the bench tool is connected | 0 during a session = the bench never sees samples (link problem) |

Reading the picture "every MCP channel invalid, never, code 0":

1. `g_daq_sample_ok_count` stuck at 0 and `g_daq_init_fail_count` = 1:
   bring-up failed and 2.0 firmware parked acquisition (the STM32 analog
   values in `read` stay at 0 too). `g_daq_board_init_status` and
   `g_mcp3564r_init_status` name the stage.
2. `g_daq_sample_ok_count` rising, `g_daq_raw_samples_drained_count` flat,
   `g_mcp3564r_diag` frames and scans timed out both rising: the MCP3564R
   was configured "successfully" (2.0 cannot tell) but never converts. The
   usual cause on the bench is power: with only the ST-Link connected the
   MCP3564R and the analog rails are not supplied. Power the board from its
   main input (VMAIN, 12–16.8 V), then check +12VA and ADC_IRQ (PB10).
3. STATUS faults and recoveries rising: the device answers with invalid
   STATUS bytes (wrong address, a noisy SPI line).
4. Drained count rising and `g_daq_bench_capture` = 1, yet the bench shows
   nothing: a bench-path fault; report it with these numbers.

The MCP3564R reference (about 2.2 V on the current board instead of the
nominal 2.4 V until its repair) only scales MCP volts by about 9 %; nothing
in bring-up or acquisition checks it, so it cannot make channels invalid.

## Host tool

`tools/daq_bench/daq_bench.py` is the host side; `python3
tools/daq_bench/daq_bench.py ui` is all it takes. Every command sets up the
repository's `.venv` from `tools/daq_bench/requirements.txt` on first use
(uv when available, falling back to pip) and re-runs itself there, and finds
the ST-Link VCP by itself (USB VID 0x0483 with an ST-Link PID or name; with
several, the one that answers HELLO as a DAQ — safe because the board is
silent until it gets a valid request); `--port`/`--serial` choose
explicitly. It offers command-line commands, a desktop UI (`ui`: PySide6 +
pyqtgraph, port picker with rescan) and a standard-library browser page
(`ui --web`). The desktop UI charts every MCP3564R channel, the STM32 analog
values, VDDA, the MCP3564R temperature and, for both DAC outputs, the
commanded level and the readback (SAMPLE carries both channels' ADC4
readback, NaN while a channel is off), each with the STATUS set point drawn
on it, over 10 s – 10 min windows with min/max-per-pixel decimation. It
lists every STATUS field, including ones newer firmware adds, and offers
DAC waveform modes only when INFO reports them. It streams at 20 Hz by
default, the maximum above; one SAMPLE frame is 323 bytes on the wire (28 ms
at 115200 8N1), so 20 Hz uses 56 % of the link. See `tools/daq_bench/README.md`.
