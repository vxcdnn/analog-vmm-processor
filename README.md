# Analog VMM Processor

Hardware-in-the-loop framework for a prototype **vector-matrix multiplication processor**
built on a transistor crossbar, aimed at two-dimensional MoS2 devices.

The multiply-accumulate happens in the analog domain: the input vector drives the drains,
weights are held on the gates, and each column sums its device currents into a
transimpedance amplifier. One column read is one dot product.

The board is populated with 2N7002 CMOS transistors operating in the same subthreshold
regime as the target 2D devices, so the full chain — biasing, current setting, readout,
calibration, MAC, inference — is validated on available hardware, and 2D devices drop into
a characterised system.

## Status

Validated on hardware:

- Analog MAC with positive weights, linear in the dot product (R^2 = 0.89 to 0.92).
- Threshold map of the nine active devices: mean 1.621 V, std 47 mV.
- Subthreshold slope factor measured, N = 3.19, SS ~ 190 mV/decade.
- Current setting to ~1 % over 50-400 nA; readout from 3.3 pA to 0.667 uA.
- Edge detection with signed kernels, via digital column subtraction.

Not validated: analog signed weights (the on-board current mirror is unusable as built, so
signed weights are done digitally — see [HARDWARE.md](HARDWARE.md)), and any 2D device.

## Setup

Create and activate a virtual environment first, then install dependencies into it:

```bash
python -m venv .venv
```

```powershell
.venv\Scripts\Activate.ps1   # Windows PowerShell
```

```bash
source .venv/bin/activate    # Linux / macOS / Git Bash
```

```bash
pip install -r requirements.txt
```

Open a notebook in `notebooks/` in VS Code (with the Jupyter extension) and pick this
Python environment as the kernel. `jupyter lab` works too, if you prefer the browser UI:

```bash
jupyter lab
```

Flash the Arduino once. Easiest in VS Code: open `analog-vmm-processor.code-workspace`
rather than the plain folder — PlatformIO only activates when a workspace root contains
`platformio.ini`, and here it lives in `firmware_mega/`. Then use the PlatformIO **Upload**
button. From a terminal instead:

```bash
cd firmware_mega
pio run -t upload
```

If `pio` is not on PATH (normal when PlatformIO came from the VS Code extension) it is at
`~/.platformio/penv/Scripts/pio.exe` on Windows, `~/.platformio/penv/bin/pio` elsewhere.

Power up the supplies and the Arduino in any order, then run
`notebooks/00_arduino_dry_run.ipynb` end to end. It passes when all three columns read ADC
code ~204, meaning every TIA output sits at V_BIAS. Nothing else is meaningful until it does.

Optional precision readout: a Keithley 2450 over USB gives a 3.3 pA floor instead of the
Arduino ADC's 9.8 nA. `python -m hw_core.instruments` checks the connection.

## Notebooks

| | |
|---|---|
| `00_arduino_dry_run` | connection, DAC transparent mode, safe idle state. **Run first.** |
| `01_vth_profiling` | per-device threshold extraction and heatmap |
| `02_matrix_currents` | MAC linearity, current calibration, noise floor |
| `03_min_max_bounds` | usable gate window between the noise floor and the 0 V rail |
| `04_cnn_inference` | edge detection with signed kernels, vertical/cross kernels, VMM and sum-linearity demos |
| `05_device_under_test` | characterise one device in place. Set two numbers, Run All. |
| `06_fefet_inference` | inference on one replaced device, Keithley readout, using 05's saved calibration |

`hw_core/` holds the interfaces (`RealArduino`, and a `VirtualPCB` digital twin that runs
every notebook without hardware), the instrument layer, and the single-device helpers.

## Results

| | |
|---|---|
| ![Threshold heatmap](data/vth_heatmap_3x3.png) | Threshold spread of the nine active devices: std 47 mV over a 156 mV range, compensated per device when encoding weights. |
| ![Dot product](data/mac_dot_product_allcols.png) | Analog MAC: column output against the dot product, all three columns. |
| ![Calibration](data/i0_calibration.png) | One-device log-linear calibration fixing N and the current scale for the whole batch. |
| ![Dynamic range](data/dynamic_range.png) | Usable gate window, from the noise floor to the 0 V clip. |
| ![Current staircase](data/current_staircase.png) | Set and read from 10 pA to 2 nA on the precision path, against the 3.3 pA floor. |
| ![Edge detection](data/edge_detection_digsub.png) | Edge detection with a signed kernel, via digital column subtraction. |
| ![Vertical and cross kernels](data/kernels_vertical_cross.png) | Vertical-edge and cross kernels on the same crossbar. |
| ![Kernel sum linearity](data/kernel_sum_linearity.png) | Column-sum output against the arithmetic sum, linearity check. |
| ![Single-device VMM](data/fefet_r2c2_vmm_single.png) | Single-device VMM on a replaced device (notebook 06), Keithley readout against the noise floor. |
| ![Mixed column sum](data/fefet_r2c2_mixed_column.png) | Mixed replaced-device + CMOS column sum, one Keithley channel. |

## Hardware

2N7002L crossbar, 3x4. Weights and inputs from 2x AD5328 (12 bit, SPI, V_REF = 4.096 V).
Readout by AD8608 transimpedance amplifiers, R_FB = 1.5 MOhm, virtual ground V_BIAS = 1.0 V.
Arduino Mega 2560 as a pure I/O slave. Supplies: 2x RIGOL DP832.

Wiring map, serial protocol, readout budget and the board-specific gotchas are in
[HARDWARE.md](HARDWARE.md). Read it before writing code against the board.
