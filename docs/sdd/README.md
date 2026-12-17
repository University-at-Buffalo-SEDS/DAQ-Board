# DAQ Board firmware design

This Software Design Document describes the firmware at `7acd864bfaf7`. Timing values come from the source and build defaults. They have not been measured on hardware.

[Read the PDF](../DAQ-Board-SDD.pdf) · [Download the Overleaf project](../DAQ-Board-SDD-Overleaf.zip)

Edit `sections/` for the write-up and `figures/` for TikZ diagrams. Update the firmware revision in `sections/guide.tex` and this file when refreshing the design. To use Overleaf, upload the ZIP as a new project and select XeLaTeX and `main.tex`.

## Rebuild both deliverables

From this directory with TeX Live and zip installed, run

```sh
latexmk -xelatex -interaction=nonstopmode -halt-on-error -outdir=build main.tex
cp build/main.pdf ../DAQ-Board-SDD.pdf
zip -FS ../DAQ-Board-SDD-Overleaf.zip main.tex metadata.tex layout.tex ubseds-brand.sty README.md assets/README.md assets/ubseds-logo.png sections/*.tex figures/*.tex
```

## Host checks

From the firmware repository root, run

```sh
cd tests
python3 -B -m unittest test_acq_schedule test_daq_rates test_network_rate test_analog_backpressure test_pressure_sd_wire test_sd_log_lifecycle test_pressure_sd_receipt test_kg50_input_default
```

38 selected host checks passed. Recheck the configuration and timing on the target before treating these values as measured performance.
