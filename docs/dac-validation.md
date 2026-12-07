# DAC signal generator for ADC validation

GroundStation can drive the STM32U585's DAC1 to generate a known signal. A cable
from the DAC connector to an ADC input then checks that input's whole
measurement path. Output is off at boot and runs only while the station
allows it. GroundStation chooses the channel, waveform, amplitude, offset,
frequency and the ADC input under test.

## Hardware

Schematic rev A (`Schematic PDF_[No Variations] (2).pdf`), sheets 3 and 6.

Every interface names the outputs after the **board**: OUT1 and OUT2 follow
the P10 net names, and channel index c (0-based) on every wire, SD row and
tool is OUTc+1.

| Board output | P10 pin | P10 net | Buffer | MCU pin | MCU channel |
|---|---|---|---|---|---|
| OUT1 | 5 | `DAC1_OUT` | U19B | PA5 | DAC1 OUT2 |
| OUT2 | 2 | `DAC2_OUT` | U19C | PA4 | DAC1 OUT1 |

P10 is a JST-SH 6-pin connector: pins 1, 3, 4 and 6 are GND. The U19 buffers
are an OPA2994 on +12VA; the schematic nets before them are `DAC2` (PA5) and
`DAC1` (PA4). The output net names are crossed relative to the MCU channels:
`DAC1_OUT` carries PA5 (DAC1 OUT2). Commanding OUT1 from any interface moves
**P10 pin 5**.

The mapping lives in one place, `Core/Inc/daq_dac_map.h`; only `daq_dac.c`
translates a board output into the MCU channel, its trigger timer, GPDMA
channel and ADC4 readback. Until firmware 2026-12 (bench protocol minor 2)
channel index c meant MCU channel DAC1 OUTc+1, so "OUT1" drove PA4 / P10
pin 2.

- The LQFP64 STM32U585RIT6 has no VREF+ pin, so VREF+ is VDDA (+3V3A). Each
  step is 0.81 mV.
- **Output limit: 0.10 to 2.00 V at the P10 connector**
  (`DAQ_DAC_CONNECTOR_MIN_V`/`DAQ_DAC_CONNECTOR_MAX_V`), to protect the
  analog inputs the output can be looped into (the MCP3564R inputs and their
  reference, currently about 2.2 V). Requests are in connector volts and are
  refused outside it (result 7), never clamped; a write-level guard using the
  measured VDDA backs this up.
- **Output gain** `DAQ_DAC_OUTPUT_GAIN` (connector V = gain x pin V), a CMake
  option, **default 1**: the DAQ hardware is unreworked (the x2 U19 rework
  below has not been done), so connector V = pin V and the 0.10-2.00 V
  limit applies at the pin and the connector alike (codes 125-2481). If a
  board is ever reworked to x2, build it with gain 2 (pin 0.05-1.00 V,
  codes 63-1240): **building gain 1 for a reworked board would let P10
  reach 4.00 V**; see the README's "DAC output limit".
- The output buffer is on, and the datasheet specifies its accuracy from
  0.2 V at the pin, so at gain 1 settings of 0.10-0.20 V may read a few
  millivolts off.
- Each pin has a 1 kOhm series resistor into the op-amp, a 1 MOhm pulldown,
  and a 10k/10k divider from the op-amp output.
- **As drawn, the buffer may not work** (per the schematic review; verify
  with a meter on P10). The DAC drives the inverting input
  (U19B pin 2, U19C pin 6), and the divider tap feeds the non-inverting input
  (pins 3 and 5). That is positive feedback, so the output latches to a rail.
  The divider then holds the + input at 0 or about 6 V, which the DAC can never
  cross. **Minimal rework:** swap each half's input nets, so the DAC/R93 node
  goes to pin 3 (pin 5) and DAC1_FB (DAC2_FB) goes to pin 2 (pin 6). For
  example, lift the two pins and cross-wire them, or use a board spin. Each half
  then becomes a non-inverting x2 buffer: P10 = 2 x DAC, 0.4 to 6.2 V (a
  reworked board must then be built with `DAQ_DAC_OUTPUT_GAIN=2`).
- Until P10 has been measured with a meter and seen to follow the DAC pin,
  use the internal readback only. Do not loop an unverified P10 to an input.

The CubeMX `.ioc` still declares DAC1 as internal-only and leaves PA4/PA5
unassigned, so they keep their reset analog mode. `daq_dac.c` reconfigures each
channel at run time: external pin plus on-chip connection, buffer on, and a
timer trigger. Regenerating CubeMX code therefore does not change this
behaviour.

## Reachable ADC inputs (V_in = gain x V_dac x external attenuation)

| Input | Path | Reported value | Usable V_in |
|---|---|---|---|
| ADC4 internal `DAC1CH1/2_ADC4` (see [Internal readback](#internal-readback)) | none (no cable) | `readback_v` in `DAQ_DAC_STATUS` (pin volts) | 0.10-2.00 V at the pin (gain 1) |
| SAR_IN1-8 (P9, P3, P2, P1 pins 3/4) | unity buffer to STM32 ADC4/ADC1 | V_in | 0-3.3 V |
| MCP CH2-CH5 (P6, P5 pins 3/4) | 47R + 47R, 10 nF, diode clamps | V_in | 0-2.4 V |
| HVAIN1/2 (P4 pins 3/4) | 10k:1k divider, unity buffer, MCP CH6/7; firmware x11 | V_in | 0-26.4 V (P10 is limited to 2.00 V) |
| P6 differential (pin 3 - pin 4) | PGA x16, KG50 input = P6 | V_in | 0-0.15 V |
| P7 load cell (AMP1, CH0) | 0.218 V + 100.9 x (S- minus S+) | ADC-pin volts | -2.2 to +21.6 mV: needs about 1:100 |
| P8 load cell (AMP2, CH1) | 0.600 V + 100.9 x (S- minus S+) | ADC-pin volts | -5.9 to +17.8 mV: needs about 1:100 |

To loop into a load cell, drive S- (pin 4) through an external divider and
ground S+ (pin 3); driving S+ instead gives a gain of -100.9. The
instrumentation amplifier's common-mode range near 0 V must still be checked
against the TLV2888 datasheet. Without an attenuator, one DAC step is about
81 mV at the load-cell ADC at gain 1 (163 mV at gain 2).

GroundStation receives about 40 packets/s for load cells and about 4/s for the
auxiliary streams, so periodic waves must be slow; GroundStation warns about
this. The SD card keeps the full-rate raw ADC data for offline comparison.

## Firmware

- `daq_dac_control.c` is HAL-free. It decodes the command, range-checks and clamps the request,
  builds the waveform table, plans the timer and runs the safety state machine.
  `daq_dac.c` drives the hardware.
- Waveforms: DC, square (with duty), sine, triangle, sawtooth/ramp (up or
  down), staircase, chirp, noise and arbitrary tables uploaded by the station
  (normalized shapes, for example equation-defined or from a WAV file, scaled
  by amplitude, offset, phase and frequency).
  [dac-waveforms.md](dac-waveforms.md) is the normative specification: sample
  formulas, rate and table-length selection, CRC, wire layouts and limits.
  - Periodic waves run at 0.01 Hz-10 kHz with 16-256 samples per period, up to
    200 kS/s.
  - Per MCU channel, TIM7 (DAC1 OUT1/PA4, board OUT2) and TIM15 (DAC1
    OUT2/PA5, board OUT1) TRGO trigger the DAC. GPDMA1 channels 10 and 11
    (the same order) reload a self-linked list item, so a table repeats with
    no interrupts or CPU time, and load-cell acquisition is untouched.
  - DC needs no timer or DMA.
  - RAM cost:
    - per-channel play tables: 2 KiB;
    - uploaded normalized shape: 1 KiB;
    - state: about 0.4 KiB.
- A request whose levels leave 0.10-2.00 V at the connector is refused with result 7
  (`OUT_OF_RANGE`) and the output stays as it was. Timing parameters are
  still clamped, and the applied values and clamp flags appear in status. The timer quantises frequency and dwell, and status
  reports the actual values.
- Safety:
  - Output is off at boot, and nothing is persisted.
  - Enable is accepted only in Startup or Idle with a known FLIGHT_STATE.
  - Received FLIGHT_STATE values outside Startup/Idle stop the hardware
    immediately, through the `flight_state_cache_apply_network_update` hook, and
    a 50 ms poll backs this up.
  - ABORT (delivered to SD_CARD) stops both outputs immediately and discards
    any queued request.
  - The station must refresh each channel's lease, 3 s by default. Without that,
    for example on GS link loss, the channel turns off.
  - "Off" disables the DAC channel, its DMA and its timer. The pin goes
    high-impedance and the 1 MOhm pulldown takes it to 0 V. Off is the boot,
    reset and idle state rather than a 0.10 V level: 0 V (ground through
    1 MOhm) cannot overdrive any input, and an undriven connector is safer
    than a live one. (Per the schematic review the unreworked U19 buffer
    may latch to a rail regardless of the DAC; verify with a meter on P10
    before looping it into an input.)
  - The ST-Link bench link may also drive DC levels and the built-in
    waveforms (never an uploaded table), only while the network is down;
    see [stlink-bench.md](stlink-bench.md).
- `DAQ_DAC_STATUS` is sent at 1 Hz while off, 5 Hz while active, and promptly on
  any change. It carries the gate, active state, applied configuration, last
  result, why the output last went off, the DAC output register, and an ADC4
  conversion of the DAC output. The ADC4 conversion runs in the existing 100 ms
  internal-ADC pass, and only while a channel is active.
- SD: N is the board output (`dac_ch1_*` = OUT1, P10 pin 5). Each change writes `dac_chN_active`, `_waveform`, `_amplitude_v`,
  `_offset_v` (both DAC-pin volts; connector = gain x), `_frequency_hz` (actual), `_steps`, `_dwell_ms`, `_sequence`,
  `_result`, `_off_reason`, `_update_hz`, `_samples` and `_duty` rows. While active, `dac_chN_output_v` and
  `dac_chN_readback_v` are written at 10 Hz. The existing `analog_out_N_v`
  snapshot rows now report the DAC output, or NaN when off.

The wire layouts are in `config/sedsnet.json`:
- `DAQ_DAC_COMMAND`: 48 bytes, GS to SD_CARD, unreliable;
- `DAQ_DAC_TABLE`: 76 bytes, GS to SD_CARD;
- `DAQ_DAC_STATUS`: 136 bytes, to GROUND_STATION.

The byte tables are in [dac-waveforms.md](dac-waveforms.md) and
`Core/Inc/daq_dac_control.h`.

## Internal readback

On STM32U575/585 silicon after rev A, both DAC1 outputs reach ADC4 on the
same channel 21, and ADC4_OR bit 0 (`ADC_OR_CHN0SEL`) selects DAC1 OUT2 when
set and DAC1 OUT1 when clear. The vendored `HAL_ADC_ConfigChannel` only ever
sets the bit (for `ADC_CHANNEL_DAC1CH2_ADC4`, only when `HAL_GetREVID()` is
exactly rev B, and only while the ADC4 VREFINT path is off) and never clears
it. Before the fix, the first OUT2-side conversion latched it, and both
readbacks then converted the same output. On a revision the HAL skips, both
read DAC1 OUT1. Bench, DAQ-Board 54cca9c: a triangle commanded on one output
showed a flat 1.27 V readback.

`daq_adc4_read_raw` now sets or clears the bit for each DAC conversion, after
`HAL_ADC_ConfigChannel` and before the start. ADC4 has no other place that
configures a channel. The external SAR inputs (`daq_adc4_sample`, channels
1-4) do not depend on the bit and leave it alone. Rev A silicon
(`REV_ID_A`) is left unchanged, as the HAL leaves it: there the outputs are
on separate channels 20/21 (the HAL remaps them), and the same bit selects
VCORE. `tests/test_analog_inputs.py` runs the production driver against a
model of the HAL's OR handling on revs A, B, X and C, with the VREFINT path
on and off.

The firmware simulator does not model the ADC4 internal readback (its plant
reads the DAC registers only), so only the bench can check this.

## Hardware-in-the-loop check (output mapping and readback)

Run this after any change to `daq_dac_map.h`, `daq_dac.c` or `daq_adc4.c`.
The network must be down, so the ST-Link bench link owns the DAC; see
[stlink-bench.md](stlink-bench.md).

1. In the bench UI (`daq_bench.py ui`, protocol 2.3 or later in INFO), set
   OUT1 to DC 1.00 V and OUT2 to DC 2.00 V (P10 volts).
2. The OUT1 readback reads about 1.00 V and the OUT2 readback about 2.00 V
   (pin volts; at gain 1 the same as the P10-volt charts). **They must
   differ.** Swap the levels (OUT1 2.00 V, OUT2 1.00 V): the readbacks must
   swap too. Then run a triangle on OUT2 with OUT1 at DC 0.50 V: only the
   OUT2 readback follows the triangle, and OUT1's stays flat at its level.
   (On 54cca9c, a triangle on OUT2 gave a flat 1.27 V on the OUT2 readback.)
3. With a meter or scope on P10, pin 5 should follow OUT1 and pin 2 OUT2
   (if U19 latches to a rail instead, see the buffer note above). Also check
   PA5 (OUT1) and PA4 (OUT2) at the MCU side of the 1 kOhm series resistors.
4. Turn OUT2 off and leave OUT1 on. The OUT2 readback goes blank, and OUT1's
   stays at its level.
5. With the network up, drive OUT1 from GroundStation's DAQ DAC panel
   (channel "OUT1 ... P10 pin 5"): P10 pin 5 (or PA5) moves, and the station's
   OUT1 readback follows it.

## Not yet verified

Host tests cover the waveform maths, clamping, gating and every auto-off
trigger. They also run the production glue against register mocks. They cannot
verify:
- GPDMA linked-list circular operation on silicon;
- the DAC high-impedance level when disabled;
- the U19 buffer behaviour at P10 (unreworked; see above);
- real loopback accuracy.

Bench-check with a meter or scope on P10 before trusting a validation report.
