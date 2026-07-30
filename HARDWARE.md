# Hardware reference

Board-specific facts. Code that ignores them addresses the wrong device and reads the wrong
column, quietly.

## Operating principle

The source of every device sits at `V_BIAS` = 1.0 V, the TIA virtual ground. So
`V_GS = V_gate - V_BIAS` and `V_DS = V_in - V_BIAS`. The TIA inverts, with the sign
confirmed on hardware:

```
V_out = V_BIAS - I_column * R_FB
```

Column current pulls `V_out` **down**. A negative slope against the input is correct, not a
wiring error. At 0.667 uA the output reaches 0 V and clips, which is a free analog ReLU.

## Signal chain

```mermaid
flowchart LR
    PC["Host<br/>Python + Jupyter"] -- USB serial --> MEGA["Arduino Mega 2560<br/>I/O slave, no computation"]
    MEGA -- software SPI --> DAC["2x AD5328<br/>12 bit, 16 channels"]
    DAC -- "12 gates (weights)" --> XBAR
    DAC -- "3 drains (input vector)" --> XBAR["3x4 crossbar<br/>9 active + 3 reference"]
    XBAR -- column currents --> TIA["3x AD8608 TIA<br/>R_FB = 1.5 MOhm<br/>V_BIAS = 1.0 V"]
    TIA --> ADC["Arduino ADC<br/>10 bit, 3.26 nA/code"]
    TIA --> SMA["SMA taps J4/J5/J6<br/>Keithley 2450, 3.3 pA"]
    ADC --> PC
    SMA --> PC
    PSU["2x RIGOL DP832<br/>+/-12 V, +5 V, 4.096 V, 1.000 V"] -.-> XBAR
```

## Wiring map

**Arduino pins.** The PCB digital header is shifted by one position, so the pin number is
not the netlist IO label. Software SPI, not hardware SPI:

| Arduino pin | Signal |
|---|---|
| 50 | DIN |
| 53 | SCLK |
| 52 | CS, weights DAC (U1) |
| 49 | CS, inputs DAC (U2) |
| 48 | LDAC |
| A0, A1, A2 | TIA column outputs |

**ADC swap.** Physical A0 and A2 are crossed on the PCB. `read_adcs()` undoes it and always
returns logical `[col0, col1, col2]`. SMA taps, confirmed against a Fluke 87V:
col0 = A0 = J4, col1 = A1 = J5, col2 = A2 = J6.

**Gate column shift.** Row 0 is wired differently from rows 1 and 2:

| Row | Active hardware gate columns | Reference |
|---|---|---|
| 0 | 3, 2, 1 feed logical columns 0, 1, 2 | 0 |
| 1, 2 | 0, 1, 2 feed logical columns 0, 1, 2 | 3 |

Use `active_hw_col(row, col)` and `ref_hw_col(row)` from `hw_core.interfaces`; do not index
by hand. Site (row, col) is the part labelled `Q{row+1}{col+1}` on the board.

**Power-up order in software.** The DACs come up at 0 V, which puts `V_DS` = -1.0 V across
every device and forward-biases the parasitic body diode of the CMOS parts, dragging the TIA
to the rail. Always set the drains to `V_BIAS` **first**, then zero the gates.
`fefet.all_off()` does this in the right order.

## Readout budget

| | Arduino ADC | Keithley 2450 on SMA |
|---|---|---|
| Resolution | 3.26 nA per code | 1.1 pA (1 sigma) |
| Minimum resolvable | ~9.8 nA (3 codes) | 3.3 pA (3 sigma) |
| Columns at once | 3 | 1 |
| Extra wiring | none | FORCE HI on the SMA centre, FORCE LO on the V_BIAS net |

Upper limit for both: 0.667 uA, where `V_out` reaches 0 V and the TIA clips.

`hw_core.instruments.open_reader(..., mode='auto')` uses the SMU if one answers on VISA and
falls back to the ADC otherwise, so a notebook does not branch on the instrument. Currents
below a few nA are invisible to the ADC; an off-state read as "zero" there is a statement
about the instrument, not the device.

### Connecting the Keithley 2450 over USB

1. On the instrument: **MENU > System > Settings > Command Set = SCPI**. The 2450 also
   offers TSP and a 2400-emulation set, and neither will answer the commands this code
   sends. This is the single most common reason a correctly cabled instrument appears dead.
2. Plug the USB-B device port on the rear into the PC. The 2450 is a USB-TMC device and
   needs a VISA runtime with USB-TMC support: NI-VISA, Keysight IO Libraries, or Keithley's
   own. `pyvisa-py` from `requirements.txt` also works without a vendor runtime.
3. Check it from the repository root:

   ```bash
   python -m hw_core.instruments
   ```

   It lists every VISA resource, identifies the 2450, and takes a test reading. A working
   instrument shows up as `USB0::0x05E6::0x2450::<serial>::INSTR` (0x05E6 is Keithley).
4. Wire it to the **rear panel** FORCE HI/LO binding posts, not the front ones — the code
   selects rear terminals in software (`:ROUT:TERM REAR`) on every connection and verifies
   the relay actually switched, so it always measures from the rear regardless of what the
   front-panel TERMINALS button was last left on. FORCE HI to the SMA centre pin of the
   column being measured, FORCE LO to the V_BIAS net — not to ground. The source sits at
   1.0 V, and the SMU must reference the same node for the pedestal to subtract in hardware.
5. In a notebook, leave `READOUT = 'auto'`. Set `SMU_RESOURCE` only to pin a specific
   instrument when more than one is on the bus.

The SMU is configured as a high-impedance differential voltmeter: source 0 A, measure V.
It does not load the op-amp output, and the 1.0 V pedestal is removed in hardware rather
than in software.

## Programming reach

For a non-volatile device the weight is a stored conductance, written by a gate pulse and
read at a fixed gate bias. Two limits apply.

**Voltage.** The gate DAC spans 0 to 4.096 V and the source sits at 1.0 V, so `V_GS` is
confined to **-1.00 V to +3.10 V**. A device characterised over a +/-7 V window cannot be
fully programmed from this DAC and effectively cannot be erased. A null result from the
on-board pulse path is evidence about the reach of the DAC, not about the device. Wider
windows need an external source on the gate lead; a Keithley 2450 sources +/-20 V.

**Time.** Two paths, both available:

| Path | Floor | Jitter | Set by |
|---|---|---|---|
| Firmware `P` command | ~250 us | a few us | one software-SPI write (~200 us) plus AD5328 settling (10 us max) |
| Host-driven, two writes | milliseconds | same order as the value | serial round trip and USB frame latency |

The firmware command times the pulse on the Arduino itself and returns the width it actually
applied. The host path is a fallback for older firmware. Notebook 05 measures the real round
trip on your machine and prints both floors before you choose a pulse width;
`fefet.pulse_budget()` returns the same numbers on its own.

## Signed weights

The board carries a TL074 active current mirror intended to subtract a reference column and
give signed weights and a hardware ReLU. **It is not used, and the code for it has been
removed rather than left to mislead.**

As built, the mirror has no usable linear region. `Col_ref` has no DC bias path, so at low
reference current it floats and the TL074 sits railed; the loop only engages once the
reference current already exceeds the TIA range, at which point the active columns rail too.
There is no operating point with the loop engaged and a small balanceable current.
Simulation had hidden this behind a forced operating point.

Signed weights therefore ship as **digital column subtraction**: a kernel is split into
positive and negative parts, each mapped to its own column, and the two column readings are
subtracted on the host. This is what notebook 04 does. A correct analog signed-weight
circuit is a board revision item.

## Serial protocol

115200 8N1, one ASCII line per command. The Arduino performs no computation.

| Command | Reply | Meaning |
|---|---|---|
| `W <dac> <ch> <code>` | `OK` / `ERR` | write one DAC channel, 12-bit code |
| `R` | `a,b,c` | read ADC A0, A1, A2, raw physical order |
| `L` | `OK` | set transparent mode (0xA000) and pulse LDAC |
| `P <dac> <ch> <code_pulse> <code_idle> <us>` | `OK <us>` | timed gate pulse, returns applied width |
| `?` | identity string | capability probe; older firmware answers `ERR` |

## Supplies

| Unit | Channel | Setting | Limit |
|---|---|---|---|
| 1 | CH1 (isolated) | -12 V | 60 mA |
| 1 | CH2 | +12 V | 60 mA |
| 1 | CH3 | +5 V | 60 mA |
| 2 | CH2 | 4.094 V (reads ~4.098 V at the DAC pins) | 20 mA |
| 2 | CH3 | 1.000 V, OVP 1.5 V | 20 mA |

Negative rails come from an isolated channel: **+ terminal to ground, - terminal to the
rail.** The grounds of both units are tied together. Idle draw is roughly 12 mA on -12 V and
8 mA on +12 V. The 1.000 V channel can trip its OVP on the inrush into the decoupling
capacitors at switch-on; that is expected behaviour, not a fault.
