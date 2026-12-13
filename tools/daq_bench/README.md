# DAQ bench tool

Operates the DAQ board over the ST-Link virtual COM port (USART1, 115200 8N1)
with no CAN network: reads every MCP3564R channel and the STM32 analog values,
plots them live, and sets DC levels on the two DAC outputs. The protocol is
specified in [docs/stlink-bench.md](../../docs/stlink-bench.md); this tool is
its host side.

## Quick start

```sh
python3 tools/daq_bench/daq_bench.py ui
```

That is all: the first run sets up the Python environment (below), finds
the ST-Link and opens the window. `--simulate ui` runs without hardware.

## Connecting

- Use an **STLINK-V3MINIE** (or V3SET/V3PWR) with the **STDC14** cable on J4.
  That one USB cable carries SWD and the virtual COM port: J4 pin 13 is the
  MCU's RX, pin 14 its TX. ST-LINK/V2 and clones have **no VCP** on this
  connector; a 3.3 V USB-UART on J4 pins 13/14 (or J1 pins 5/7) and GND also works.
- **Unplug the ribbon (J1)** or make sure the far side's TX is idle: J1 pin 7
  shares USART1 RX with the ST-Link.
- No OpenOCD or debugger is needed and the CPU is never halted; a debugger
  may stay attached over SWD.
- The board is silent until the host sends a valid request, so an idle port
  shows nothing.

Port names and drivers:

| OS | Port | Driver |
|---|---|---|
| Linux | `/dev/ttyACM*` | `cdc_acm` (built in). Add yourself to the port's group (`dialout` on Debian/Ubuntu/Fedora, `uucp` on Arch), then log in again, or install ST's udev rules. |
| macOS | `/dev/cu.usbmodem*` | none |
| Windows | `COMx` | ST's STSW-LINK009 ST-Link driver |

## Installing

Requires Python 3.10+. Nothing else to install by hand: every `daq_bench.py`
command first makes sure the repository's `.venv` exists (the same venv the
board's LaunchCore tools use) and has the pinned
[requirements.txt](requirements.txt) (pyserial, PySide6-Essentials,
pyqtgraph, numpy; about 300 MB on disk), then re-runs itself inside it:

- the venv is created with [uv](https://docs.astral.sh/uv/) when it is on
  PATH, else (or when `uv venv` fails) with `python -m venv`;
- packages are installed with `uv pip install`; if that fails (often an
  unwritable uv cache, e.g. `~/.cache/uv` once created with sudo) it retries
  `uv pip install --no-cache`, then `ensurepip` + the venv's pip;
- a hash of the requirements is stored in the venv, so later runs start at
  once until `requirements.txt` changes;
- `DAQ_BENCH_VENV=dir` uses another venv; `--no-venv` or
  `DAQ_BENCH_NO_VENV=1` uses the current Python (the command line, `ui --web`
  and `--simulate` need only the standard library, plus pyserial for a real
  port). If the venv cannot be prepared the tool says why and carries on
  with the current Python.

Per OS:

| OS | Notes |
|---|---|
| Linux | glibc 2.34 or newer (Ubuntu 22.04+, Debian 12+, Fedora 35+) for the PySide6 6.11 wheels. Qt needs the usual desktop libraries (`libxkbcommon-x11-0`, `libxcb-cursor0` on X11; Wayland works too, or force X11 with `QT_QPA_PLATFORM=xcb`). |
| macOS | macOS 13 or newer, Intel or Apple silicon (universal2 wheels). Use the python.org or Homebrew Python 3.10+; the first window may take a few seconds while macOS verifies the Qt libraries. |
| Windows | Windows 10/11, x64 or arm64, Python from python.org or `winget install Python.Python.3.12`. Run `py tools\daq_bench\daq_bench.py ...`; the venv's interpreter is `.venv\Scripts\python.exe`. Ctrl-C in the console closes the window and turns outputs off. |

## Finding the ST-Link

`--port` is optional. Without it the tool looks at the serial ports the OS
reports (pyserial's list_ports; nothing is opened) and recognises ST-Links by
STMicroelectronics' USB vendor id 0x0483 with an ST-Link product id
(0x374B, 0x3752 V2-1; 0x374E, 0x374F, 0x3753, 0x3754 V3; 0x3757 V3PWR) or
"STLINK"/"ST-LINK" in the product name or description:

- exactly one ST-Link: it is used, and the tool prints which;
- several: `--serial SN` (USB serial number or a prefix of it; `--probe` is
  the same option) picks one; otherwise each is asked for INFO (the DAQ
  stays silent until it gets a valid request, so this is harmless) and the
  only one that answers as a DAQ is used; otherwise the port used last
  time; otherwise a numbered list to choose from on a terminal, or an error
  listing them when not interactive;
- none: a message with the usual causes (V2/clone without a VCP, cable,
  STDC14, the Linux `dialout`/`uucp` group, the Windows driver).

The last port used is remembered per user (`~/.config/daq_bench/config.json`
on Linux, `~/Library/Application Support/daq_bench/` on macOS,
`%APPDATA%\daq_bench\` on Windows; `DAQ_BENCH_CONFIG=file` overrides).
`--list-ports` lists every port and marks the ST-Links.

## Command line

```sh
T=tools/daq_bench/daq_bench.py            # Runs from any directory.
python3 $T ui                             # Desktop UI with live charts.
python3 $T ui --web                       # Browser page instead (stdlib only).
python3 $T --list-ports                   # Lists ports, marks ST-Links (opens none).
python3 $T info                           # Protocol version and the board's DAC limits.
python3 $T status                         # Network/gate state, DAC owners, off reasons,
                                          # acquisition health (what runs, why not, retry).
python3 $T read                           # One sample of every channel (invalid ones say why).
python3 $T stream --rate 10 --count 100 --csv run1.csv
python3 $T set-dac --channel 0 --volts 1.0             # Hold until Ctrl-C.
python3 $T set-dac --channel 0 --volts 1.0 --hold 30   # Hold 30 s, then off.
python3 $T set-dac --channel 1 --volts 0.5 --hold 0    # Set once; the lease ends it.
python3 $T set-wave --channel 1 --waveform sine --offset 1.0 --amplitude 0.5 --frequency 10
python3 $T set-wave --channel 0 --waveform chirp --offset 1.0 --amplitude 0.4 \
           --frequency 10 --frequency-stop 1000 --sweep-s 10 --log-sweep --hold 60
python3 $T kg50-input p6                  # KG50 input: p6 (CH9, P6 differential) or p8 (CH1).
python3 $T off                            # Both channels (or --channel N).
python3 $T --port /dev/ttyACM0 info       # A port by name (COM5, /dev/cu.usbmodem1...).
python3 $T --serial 0029001F info         # One of several ST-Links.
python3 $T --simulate <any command>       # No hardware.
```

`--json` prints machine-readable output. Exit codes: 0 ok, 1 link/port error,
2 level refused by the host (nothing sent), 3 refused by the board,
4 protocol version mismatch. Channels are the board's outputs: 0 is OUT1
(P10 pin 5, PA5), 1 is OUT2 (P10 pin 2, PA4). Firmware older than protocol
2.3 numbered them by MCU channel (0 = PA4 = P10 pin 2), so the tool refuses
to drive its DAC; update the firmware. Ctrl-C or SIGTERM turns off every
output the tool is holding.

## Desktop UI

`daq_bench.py ui` (or `--simulate ui`) opens a native window
(PySide6 + pyqtgraph) in the ground station's dark theme and colours. It
streams at `--rate` (default 20 Hz, the firmware's maximum) and keeps
`--history` seconds (default 600). Screenshot description: one top row with
the title, status pills (link, network state, DAQ CPU, board uptime, VDDA,
MCP3564R temperature, frames ok/bad) and, pinned at the right, the port
picker, Rescan, Connect/Disconnect and Record CSV; the Charts tab fills the left with a grid
of dark cards, one per channel, each with a coloured dot and name, the
current value large with its unit, a live line chart (time axis in seconds
before now, auto-scaled Y) and min / max / mean over the window underneath;
the DAC panel on the right shows the bench-gate banner (green when the bench
may drive the DAC, red with the reason when not) and one box per output.

- **Window size**: it opens inside the available area of the screen it
  appears on (below the macOS menu bar, clear of the Dock, in logical
  pixels on HiDPI), centred, and resizes freely down to 720×460: the top
  row never wraps (pills that do not fit move into its "…" menu; the
  action buttons keep their place and size, and Record CSV shows the
  recording time in place), the toolbar row wraps, the charts scroll and pick as many columns as fit, and the DAC
  panel sits in a splitter (drag it, or View → Show DAC panel) with its own
  scroll bar. The last size and position are restored, pulled back onto a
  screen if its monitor is gone. **View → Fit to screen** (Ctrl+0 / ⌘0)
  fills the current screen.
- **Port picker** in the top row: the serial ports (ST-Links first),
  **Rescan** and **Connect**/**Disconnect**. The window opens even with no
  ST-Link; while disconnected it rescans every 2 s and connects by itself
  when exactly one ST-Link appears. Switching or disconnecting turns the
  held outputs off first.
- **Channels**: every MCP3564R channel in engineering units (calibrated kg /
  psi / V from the board); for the kg and psi channels (CH0, CH1, CH9, the
  chamber CH6) also the raw volts behind them as their own charts (shown by
  default; load cells at the ADC pin, the chamber at its connector), the
  raw volts under the value on the kg/psi card, and a **Chart V** toggle on
  that card; every channel's pin volts (hidden by default); the 17 STM32
  analog values (V / A); VDDA and the MCP3564R die temperature; for each DAC
  output (both OUT1 and OUT2) the commanded level and the ADC4 readback in
  P10 connector volts, **each on its own chart, the commanded one right
  before its readback** (linked time axes; the readback's Y menu offers
  *Match commanded*), plus the set point and the pin-volt
  data-register/readback values (hidden by default). Every chart draws one
  series only: nothing is overlaid, except in the explicit **Overlay** view.
- **Time window** 10 s / 30 s / 2 min / 10 min. Each chart is decimated to
  the min and max of every pixel column, so spikes always show and a 10-minute
  window (12 000 samples per channel) costs about the same to draw as 10 s.
  Gaps in the stream and invalid samples break the line.
- **Y axis**: auto-scaled to the window; per card, `Y auto` → *Lock
  current range* or *Fixed range…* (a DAC readback also *Match commanded*). A value outside a
  fixed range is flagged "off scale".
- **Pause** (or Space) freezes the charts while samples keep being buffered;
  **Clear** drops the buffered samples; **Export CSV…** saves exactly the
  rows in the current window (honouring Pause and Clear) in the `--csv` /
  Record format.
- **Channels…** shows/hides (tick) and reorders (drag) channels; ✕ on a card
  hides it. **Overlay** draws all shown channels on one chart with a legend
  table (now / min / max / unit), on a shared Y axis or each normalised to
  0–100 % of its own window range. Colours follow the order of shown channels
  and match between the two views. Order, visibility, fixed ranges, window
  and view are remembered (Qt settings; `DAQ_BENCH_SETTINGS=file.ini`
  overrides the location).
- **Readings** tab: every STATUS field the board reports (fields newer
  firmware adds appear without a tool change), the MCP3564R table (flags, conversion age, code, pin
  volts, value, calibrated) and the STM32 analog values. **Events** tab: the
  link log, refusals in red.
- **DAC** panel per output: owner, active / off reason, set point,
  data-register and readback volts, code, last bench result, keepalive; a
  level box and slider that only accept the board's INFO limits, lease, Set
  and Off. Set is disabled, with the reason shown, while the bench gate is
  closed. When the board's INFO reports bench waveforms, a **Waveform**
  selector (DC plus each shape it reports: sine, square, triangle,
  sawtooth/ramp, staircase, chirp, noise) shows the ground station's
  fields with its names, units and ranges, narrowed by the limits the
  board reports (offset/centre, peak amplitude, frequency, start phase,
  duty, steps/dwell, ramp down, stop frequency/sweep time/log sweep); the
  whole waveform must stay inside the connector window, and the commanded
  waveform is the commanded chart's series while it runs (its readback stays
  on its own chart). Boards that report no
  waveforms show DC only. Fields STATUS adds per channel are listed under
  it. Refusals (host limit check, board result such as "refused: network
  up") appear in red under the output.
- **KG50 input** box (under the DAC outputs): switch the 50 kg load cell
  between P8 (CH1) and the P6 differential (CH9), firmware 2.2+, only while
  the network is down; the station's selection wins once it is connected
  (docs/stlink-bench.md, "KG50 input").
- **CPU**: the toolbar's "Tool CPU" is this computer's bench-tool process;
  the **DAQ CPU** pill is the board's own thread load over the last second
  (firmware 2.2+; its tooltip adds the acquisition cycle time and overruns).
- **Record CSV** writes every sample from then on to
  `daq_bench_YYYYmmdd_HHMMSS.csv` in `--record-dir` (never overwritten),
  including each MCP channel's raw volts (`mcpN_v`) and ADC code
  (`mcpN_code`). The final `kg50_input` column records each SAMPLE's input
  ID (0 for AMP2, 1 for P6). An empty cell means that sample did not report
  an input. Other IDs are preserved as numbers. If a packet contains a
  channel the recorder does not recognize, `unmapped_mcp` contains a JSON
  list of its reported fields. For example, `"unit":73` preserves unit ID
  73 without assigning it an engineering unit. Invalid entries retain their
  channel, unit, flags, age and reason, with null measurement fields.
  Window exports and CLI recordings use these same columns.
- With `--simulate`, a "sim CAN" switch shows the network lock-out.

Serial I/O runs in a worker thread, so the window never waits on the link.
Closing the window, Ctrl-C or SIGTERM turns every held output off; if the
tool is killed, the board's lease turns them off.

Performance, measured with `--simulate` at 20 Hz (the firmware's maximum)
with 10 minutes already buffered (12 000 samples × 47 series), a 1600×1000
window showing the 32 default cards (about 12 on screen), Qt's offscreen
raster platform, Ryzen 9 7900X. Frames are redrawn only when something
changed: at the stream rate for windows up to 30 s, a few times per pixel of
scroll for longer ones (a 10-minute chart moves one pixel every ~2 s).
Off-screen cards are not drawn. "Process" includes the simulator thread.

| View | Window | Frames/s | GUI thread CPU | Process CPU |
|---|---|---|---|---|
| Per-channel cards | 30 s | 19 | 34 % | 55 % |
| Per-channel cards | 10 min | 4 | 11 % | 17 % |
| Overlay, 32 channels | 30 s | 18 | 23 % | 41 % |
| Overlay, 32 channels | 10 min | 6 | 15 % | 23 % |
| Paused | – | 0 | 10 % | 17 % |

Memory is about 250 MB resident. The stream itself is far from the link's
limit: a SAMPLE frame is 323 bytes, so 20 Hz uses 56 % of 115200 baud; the
20 Hz cap is the firmware's (`STREAM_MAX_HZ`), not the UI's.

## Web UI (`ui --web`)

The standard-library alternative: `daq_bench.py ui --web` serves a
single page on `http://127.0.0.1:8765/` (`--http-port 0` picks a free port;
it never listens on other interfaces) and opens a browser unless
`--no-browser`. It shows the same readings, DAC controls and gate banner,
strip charts of any selection of channels over 10–600 s, and Record CSV.

## DAC rules (from the spec)

- The network has priority. The bench may drive the DAC only while no CAN
  frame has been seen for 3 s; any CAN traffic turns bench outputs off
  (off reason 6, "network") and refuses bench requests with result 8. Unplug
  CAN (or power the bus down) to use the bench DAC.
- A bench request never touches a channel the station drives; a station
  command replaces a bench output at once.
- A cached flight state must be Startup or Idle (no state is fine).
- DC levels (SET_DAC) and, with protocol 2.1 firmware, the station's
  built-in waveforms (SET_WAVE: square, sine, triangle, staircase, sawtooth,
  chirp, noise; never an uploaded table), with the station's parameters.
  A waveform must stay inside the window over its whole swing (offset ±
  amplitude); timing values outside INFO's ranges are clamped by the board
  and shown in `status`. Levels are **in P10 connector volts**, 0.10–2.00 V at the connector
  (the limits and the board's output gain are read from INFO; at the default
  gain 1, for the unreworked hardware, the DAC pin sees the same 0.10–2.00 V). Out-of-range levels are refused by
  this tool before sending and by the board with result 7; the output is
  unchanged. The setpoint and the applied level are connector volts; the
  data-register and ADC4 readback values are pin volts (connector = gain x
  pin). Both outputs have a readback: the STM32's internal DAC1 → ADC4 path
  (OUT1 reads DAC1_OUT2/PA5, OUT2 reads DAC1_OUT1/PA4), so it measures the
  DAC pin, not P10 (no ADC on the U19 outputs);
  NaN while the output is off. Levels below 0.20 V at the pin (0.20 V at the connector at gain 1) are outside
  the DAC's specified-accuracy range and may read a few millivolts off.
- Each output has a lease (1–10 s, default 3 s). The tool repeats the
  identical SET_DAC with a fresh request id about every lease/3; if the tool
  dies or the cable is pulled, the output turns off within the lease
  (off reason 4). The board also ends a session after 5 s without requests,
  stopping the stream and bench outputs.

## Simulator

`--simulate` replaces the serial port with a Python model of the firmware
(`bench_sim.py`) that speaks the same frames: silent until asked, range and
network refusals, leases, session timeout, a noisy load cell and the OUT1
output looped back to SAR_IN1 and to the readback.

## Files

| File | Purpose |
|---|---|
| `protocol.py` | Pure codec: framing, CRC, decoder, payloads, limit check |
| `bench_transport.py` | pyserial transport (lazy import) and loopback |
| `bench_sim.py` | Firmware model and simulator transport |
| `bench_client.py` | Requests, retries, streaming, DAC holds with keepalive |
| `bench_app.py` | UI-independent session: polling, history, series, CSV, DAC requests |
| `bench_plot.py` | Plot data (numpy): column buffer, min/max decimation, stats |
| `bench_qt.py` | Desktop UI (PySide6 + pyqtgraph), worker thread, port picker |
| `bench_discover.py` | Finds the ST-Link port; remembers the last one |
| `bench_waveforms.py` | Waveform modes from INFO, the ground station's fields, checks, commanded shape |
| `bench_web.py`, `bench_page.html` | Browser UI (`ui --web`) |
| `venv_bootstrap.py`, `requirements.txt` | The repository venv (created on first run) and pinned packages |
| `daq_bench.py` | Command line entry point |

## Tests

```sh
python3 -m unittest discover -s tests -p 'test_daq_bench_tool.py'   # This tool (~2 s).
python3 -m unittest discover -s tests -p 'test_bench_proto.py'      # Firmware C + codec interop.
.venv/bin/python -m unittest discover -s tests -p 'test_daq_bench_gui.py'
```

All run in the repository's host suite (`python3 -m unittest discover -s
tests -p 'test_*.py'`) and need no hardware. `test_daq_bench_gui.py` covers
the min/max decimation, the plot buffer and a smoke test of the real window
on Qt's offscreen platform (charts drawing, window switching, fixed range,
DAC set/refusal, pause/clear/export, hide/reorder/overlay, outputs off on
close); it skips without numpy/PySide6, so run it with the venv's Python
(`.venv\Scripts\python.exe` on Windows). `DAQ_BENCH_SCREENSHOT_DIR=dir`
saves its screenshots.
