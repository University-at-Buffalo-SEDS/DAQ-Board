# DAQ bench tool

Operates the DAQ board over the ST-Link virtual COM port (USART1, 115200 8N1)
with no CAN network: reads every MCP3564R channel and the STM32 analog values,
and sets DC levels on the two DAC outputs. The protocol is specified in
[docs/stlink-bench.md](../../docs/stlink-bench.md); this tool is its host side.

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

Requires Python 3.10+ and **pyserial** for a real board
(`python3 -m pip install pyserial`). Everything else is the standard library;
`--simulate` and the tests need no pyserial.

## Command line

```sh
T=tools/daq_bench/daq_bench.py            # Runs from any directory.
python3 $T --list-ports                   # Lists ports (does not open them).
python3 $T --port /dev/ttyACM0 info       # Protocol version and the board's DAC limits.
python3 $T --port /dev/ttyACM0 status     # Network/gate state, DAC owners, off reasons.
python3 $T --port /dev/ttyACM0 read       # One sample of every channel.
python3 $T --port /dev/ttyACM0 stream --rate 10 --count 100 --csv run1.csv
python3 $T --port /dev/ttyACM0 set-dac --channel 0 --volts 1.0             # Hold until Ctrl-C.
python3 $T --port /dev/ttyACM0 set-dac --channel 0 --volts 1.0 --hold 30   # Hold 30 s, then off.
python3 $T --port /dev/ttyACM0 set-dac --channel 1 --volts 0.5 --hold 0    # Set once; the lease ends it.
python3 $T --port /dev/ttyACM0 off                  # Both channels (or --channel N).
python3 $T --port /dev/ttyACM0 ui                   # Web UI.
python3 $T --simulate <any command>                 # No hardware.
```

`--json` prints machine-readable output. Exit codes: 0 ok, 1 link/port error,
2 level refused by the host (nothing sent), 3 refused by the board,
4 protocol version mismatch. Channel 0 is OUT1/PA4, channel 1 OUT2/PA5. Ctrl-C
or SIGTERM turns off every output the tool is holding.

## Web UI

`daq_bench.py --port ... ui` serves a single page on
`http://127.0.0.1:8765/` (`--http-port 0` picks a free port; it never listens
on other interfaces) and opens a browser unless `--no-browser`. It shows:

- every MCP3564R channel: pin volts, value, calibrated value with its unit,
  valid / over-range flags and conversion age;
- the 17 STM32 analog values, VDDA and the MCP3564R temperature;
- each DAC channel: owner, active, off reason, setpoint, data-register volts,
  ADC4 readback, code, last bench result and the keepalive;
- a banner with the bench gate: why the DAC is locked (network up, flight
  state, not built);
- strip-chart plots of any selection of channels over 10–600 s;
- DAC controls per channel: number box and slider limited to the board's
  INFO limits, lease, Set and Off. A level outside the limits is refused in
  the page with a message and is re-checked by the server before anything is
  sent;
- **Record CSV**: writes `daq_bench_YYYYmmdd_HHMMSS.csv` in `--record-dir`
  (default: the current directory); an existing file is never overwritten.

With `--simulate` a "simulate CAN traffic" switch shows the network lock-out.

## DAC rules (from the spec)

- The network has priority. The bench may drive the DAC only while no CAN
  frame has been seen for 3 s; any CAN traffic turns bench outputs off
  (off reason 6, "network") and refuses bench requests with result 8. Unplug
  CAN (or power the bus down) to use the bench DAC.
- A bench request never touches a channel the station drives; a station
  command replaces a bench output at once.
- A cached flight state must be Startup or Idle (no state is fine).
- DC levels only, **in P10 connector volts**, 0.10–2.00 V at the connector
  (the limits and the board's output gain are read from INFO; at the default
  gain 2 the DAC pin sees 0.05–1.00 V). Out-of-range levels are refused by
  this tool before sending and by the board with result 7; the output is
  unchanged. The setpoint and the applied level are connector volts; the
  data-register and ADC4 readback values are pin volts (connector = gain x
  pin). Levels below 0.40 V at the connector (0.20 V at the pin) are outside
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
| `bench_web.py`, `bench_page.html` | Web UI server and page |
| `daq_bench.py` | Command line entry point |

## Tests

```sh
python3 -m unittest discover -s tests -p 'test_daq_bench_tool.py'   # This tool (~2 s).
python3 -m unittest discover -s tests -p 'test_bench_proto.py'      # Firmware C + codec interop.
```

Both run in the repository's host suite (`python3 -m unittest discover -s
tests -p 'test_*.py'`) and need no hardware.
