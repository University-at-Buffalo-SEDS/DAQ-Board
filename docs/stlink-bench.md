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
- The bench sets DC levels only, in **P10 connector volts**; the board
  divides by its output gain (`DAQ_DAC_OUTPUT_GAIN`, default 2) for the pin.
  Every request is range-checked: outside 0.10–2.00 V at the connector it
  is refused with result 7 (`OUT_OF_RANGE`) and the output is
  unchanged. The write-level guard in `daq_dac.c` clamps to the same limit
  using the measured VDDA as a last resort.

Builds without telemetry or without the CAN transport report
`dac_control = 0` and answer every SET_DAC with result `0xF0`
(unavailable); reading channels still works.

## Protocol, version 2

Version 2 made every DAC level connector volts and added the output gain
to INFO; a version-1 host (whose levels were pin volts) gets ERROR 1.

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
| — | 0xFF | ERROR: u8 code, u8 request type, u8 board protocol version | |

Error codes: 1 version mismatch (the frame's version byte is not the board's;
the board's version is in the third byte), 2 unknown type, 3 bad length,
4 bad value (channel, enable flag, non-finite level, request id 0, stream
rate above 20), 5 busy (a SET_DAC is still being applied). The board always
frames its replies with its own version (so a version-1 request gets a
version-2 ERROR 1); a host must check the version byte of every frame it
receives and refuse to continue on a mismatch.

Requests are answered in order. A STREAM stays active until STREAM 0 or the
session ends. SAMPLE frames for a stream are paced by the board; if the link
is busy a sample is skipped, never queued.

### INFO (44 bytes)

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | protocol version |
| 1 | u8 | board kind (1 = DAQ) |
| 2 | u8 | DAC channels (2) |
| 3 | u8 | MCP3564R channels in SAMPLE (9) |
| 4 | f32 | DAC minimum, P10 connector volts (0.10) |
| 8 | f32 | DAC maximum, P10 connector volts (2.00) |
| 12 | f32 | DAC nominal reference (3.3) |
| 16 | u16 | lowest DAC code (63 at gain 2) |
| 18 | u16 | highest DAC code (1240 at gain 2) |
| 20 | u16 | lease minimum ms (1000) |
| 22 | u16 | lease maximum ms (10000) |
| 24 | u16 | lease default ms (3000) |
| 26 | u16 | maximum stream rate Hz (20) |
| 28 | u8 | flags: bit 0 = this build can drive the DAC from the bench |
| 29 | u8 | analog values in SAMPLE (17) |
| 30 | u16 | maximum payload (320) |
| 32 | f32 | output gain: connector volts per DAC-pin volt (2, the build's `DAQ_DAC_OUTPUT_GAIN`) |
| 36 | f32 | DAC minimum, pin volts (connector minimum / gain: 0.05) |
| 40 | f32 | DAC maximum, pin volts (connector maximum / gain: 1.00) |

Hosts take the DAC limits from INFO; they are the board's own constants.
Check the gain against the hardware: a board built with gain 1 but fitted
with the x2 U19 rework puts twice the requested level on P10.

### STATUS (80 bytes)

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
| 32 + 24c | | DAC channel c (0 = OUT1/PA4, 1 = OUT2/PA5): |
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

### SAMPLE (301 bytes)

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
| +3 | u8 | reserved |
| +4 | u16 | age of the conversion, ms (65535 = older or never) |
| +6 | i32 | ADC code |
| +10 | f32 | ADC-pin volts |
| +14 | f32 | value as the SD raw record stores it (load cells: raw input; others: connector volts) |
| +18 | f32 | calibrated value as the SD raw record stores it |
| 215 | u8 | analog values (17) |
| 216 | 17 x f32 | SAR_IN1..8 (V), ISENSE1/2 (V), ISENSE1/2 (A), VMON pin (V), IMON pin (V), input voltage (V), input current (A), ADC1 aux (V) |
| 284 | u8 | DAC channels (2) |
| 285 | 2 x (f32, f32) | per DAC channel: data register volts, ADC4 readback volts (NaN when off) |

Channel meanings follow [loadcell-inputs.md](loadcell-inputs.md) and
[analog-inputs.md](analog-inputs.md): CH0 is the 1000 kg load cell (P7,
calibrated kg), CH1 the AMP2/P8 input (KG50 when selected, kg), CH2..CH5 the
P6/P5 inputs, CH6/CH7 HVAIN1/2 (x11 divider; the chamber channel is
calibrated to psi), CH9 the P6 differential (PGA x16) KG50 input. MCP values
are the latest single conversion (not the network's median bins); STM32
analog values refresh every 100 ms. An MCP channel the current acquisition
profile does not scan stays invalid. MCP volts use the configured reference
(nominal 2.4 V; the current board's reference is about 2.2 V until its
repair), exactly like SEDSnet and SD.

### SET_DAC (12 bytes) and DAC_RESULT (20 bytes)

SET_DAC:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | channel (0 = OUT1/PA4, 1 = OUT2/PA5) |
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
