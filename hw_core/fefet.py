"""
Helpers for testing a single device in place in the crossbar.

Written for the case where one crossbar site holds a device under test (a FeFET on a
carrier, wired to the vacated pads) while the remaining sites still hold 2N7002 CMOS.
Everything here works just as well on an unmodified CMOS site, which is how the code
is meant to be checked before any hardware is touched.

Two facts drive the whole module:

1. The source of every device sits at V_BIAS (the TIA virtual ground), not at ground.
   So V_GS = V_gate - V_BIAS. Reading a FeFET at V_GS = 0 means driving its gate DAC to
   V_BIAS = 1.0 V, NOT to 0 V. Driving 0 V gives V_GS = -1.0 V, which is the off bias
   used for the neighbours.

2. The gate DAC spans 0 to V_REF only, so V_GS is limited to
   [-V_BIAS, V_REF - V_BIAS] = [-1.0 V, +3.10 V].
   A MoS2 FeFET characterised over a +/-7 V window cannot be fully programmed, and
   effectively cannot be erased, from this DAC. See programming_window() for the
   numbers and the README for the ways around it.
"""

from __future__ import annotations

import time

import numpy as np

from .interfaces import (DAC_MAX, N_ACTIVE_COLS, N_ROWS, R_FB, V_BIAS, V_REF,
                         active_hw_col, ref_hw_col)

V_T = 0.02585          # V, thermal voltage at 300 K

# Gate level that puts a device with its source at V_BIAS into V_GS = 0.
V_GATE_VGS0 = V_BIAS
# Gate level for a device that must stay off (V_GS = -V_BIAS).
V_GATE_OFF = 0.0

# Targets from the device requirements, used by check_requirements().
I_ON_TARGET_A = 10e-9
I_OFF_MAX_A = 1e-9
ON_OFF_MIN = 10.0


# Pulse timing ------------------------------------------------------------------

# One 16-bit software-SPI write, digitalWrite bit-banged at 16 MHz: 48 pin writes at
# roughly 4 us each.
SPI_WRITE_US = 200.0
# AD5328 output settling, 1/4 to 3/4 scale: 8 us typ, 10 us max. Slew 0.7 V/us, so a
# full 4 V step needs 5.9 us of slewing on top.
DAC_SETTLE_US = 10.0
# Floor for a firmware-timed pulse: the trailing write plus settling.
PULSE_FLOOR_FIRMWARE_US = SPI_WRITE_US + DAC_SETTLE_US


def host_pulse_floor_us(round_trip_us: float) -> float:
    """
    Shortest pulse a host-driven two-command sequence can produce.

    One DAC write costs a full serial round trip: 11 characters out and 4 back at
    115200 8N1 is 1.3 ms of line time alone, plus firmware execution, plus USB frame
    latency through the ATmega16U2 bridge and the host driver. Measure the real value
    with RealArduino.round_trip_us() rather than trusting an estimate; jitter is of the
    same order as the mean, so this path is only usable for pulses far longer than it.
    """
    return round_trip_us


def pulse_budget(pcb, n_probe: int = 50) -> dict:
    """
    Measure what pulse widths this setup can actually apply, and report both paths.

    Returns a dict with the measured serial round trip, the floor for each path, and
    which path is in use. Print it before choosing PROG_PULSE_MS.
    """
    rt = pcb.round_trip_us(n_probe)
    firmware = bool(getattr(pcb, "supports_pulse", False))
    return {
        "round_trip_us": rt,
        "host_floor_us": host_pulse_floor_us(rt),
        "firmware_floor_us": PULSE_FLOOR_FIRMWARE_US,
        "path": "firmware" if firmware else "host",
        "floor_us": PULSE_FLOOR_FIRMWARE_US if firmware else host_pulse_floor_us(rt),
        "firmware_id": pcb.firmware_id() if hasattr(pcb, "firmware_id") else "n/a",
    }


def format_pulse_budget(b: dict) -> str:
    lines = [
        f"firmware            : {b['firmware_id']}",
        f"serial round trip   : {b['round_trip_us']:.0f} us per DAC write (measured)",
        f"host-driven floor   : {b['host_floor_us']:.0f} us, jitter of the same order",
        f"firmware-timed floor: {b['firmware_floor_us']:.0f} us, jitter a few us",
        f"active path         : {b['path']}  ->  usable floor {b['floor_us']:.0f} us",
    ]
    if b["path"] == "host":
        lines.append(
            "  Flash the firmware in firmware_mega/ to get the 'P' command and the "
            "sub-millisecond floor."
        )
    return "\n".join(lines)


def programming_window() -> dict:
    """
    V_GS range reachable with the on-board gate DAC, given the source sits at V_BIAS.
    """
    return {
        "v_gate_min": 0.0,
        "v_gate_max": V_REF,
        "vgs_min": -V_BIAS,
        "vgs_max": V_REF - V_BIAS,
        "dac_lsb_V": V_REF / DAC_MAX,
    }


# Device addressing and safe states ---------------------------------------------

def all_off(pcb, v_in: float = V_BIAS) -> None:
    """
    Put the array in its safe idle state.

    Order matters. The DACs power up at 0 V, which puts V_DS = -1.0 V across every
    device and forward-biases the parasitic body diode of the 2N7002 parts, dragging
    the TIA output to the rail. Set the drains to V_BIAS FIRST, then zero the gates.
    """
    for row in range(N_ROWS):
        pcb.set_input_voltage(row, v_in)
    for row in range(N_ROWS):
        for col in range(pcb.n_cols):
            pcb.set_weight(row, col, V_GATE_OFF)


def isolate(pcb, row: int, col: int, v_gate: float, v_in: float) -> None:
    """
    Bias exactly one device and hold every other device off.

    The neighbours sit at V_GS = -V_BIAS, deep in cutoff, so the target column carries
    only the current of the device under test plus board leakage.
    """
    for r in range(N_ROWS):
        for c in range(N_ACTIVE_COLS):
            pcb.set_weight(r, active_hw_col(r, c), V_GATE_OFF)
        pcb.set_weight(r, ref_hw_col(r), V_GATE_OFF)
        pcb.set_input_voltage(r, v_in)
    pcb.set_weight(row, active_hw_col(row, col), v_gate)


def baseline_current(pcb, reader, col: int, v_in: float, n_avg: int = 32) -> float:
    """Column current with every device off: board pedestal plus leakage."""
    all_off(pcb, v_in=v_in)
    return reader.read_current(col, n_avg=n_avg)


# Measurements -------------------------------------------------------------------

def gate_sweep(pcb, reader, row: int, col: int, v_gate: np.ndarray,
               v_in: float, n_avg: int = 16, settle_s: float = 0.0) -> tuple:
    """
    Sweep the gate of one device and measure its current.

    Returns (i_device, baseline_A). i_device already has the all-off pedestal removed,
    so it can be negative at the bottom of the sweep, where it is pure noise.
    """
    base = baseline_current(pcb, reader, col, v_in, n_avg=max(n_avg, 32))
    i_dev = np.zeros(len(v_gate))
    for k, vg in enumerate(v_gate):
        isolate(pcb, row, col, vg, v_in)
        if settle_s:
            time.sleep(settle_s)
        i_dev[k] = reader.read_current(col, n_avg=n_avg) - base
    isolate(pcb, row, col, V_GATE_OFF, v_in)
    return i_dev, base


def drain_sweep(pcb, reader, row: int, col: int, v_gate: float,
                v_in: np.ndarray, n_avg: int = 16) -> np.ndarray:
    """
    Sweep the drain (input) voltage at a fixed gate: the output characteristic.

    A device that is wired correctly saturates: I rises steeply over the first ~100 mV
    of V_DS and is then almost flat. A straight line through the origin instead means
    a resistive path, and a current that falls with V_DS means drain and source are
    swapped.
    """
    i_dev = np.zeros(len(v_in))
    for k, v in enumerate(v_in):
        all_off(pcb, v_in=v)
        base = reader.read_current(col, n_avg=n_avg)
        isolate(pcb, row, col, v_gate, v)
        i_dev[k] = reader.read_current(col, n_avg=n_avg) - base
    isolate(pcb, row, col, V_GATE_OFF, V_BIAS)
    return i_dev


def read_state(pcb, reader, row: int, col: int, v_in: float,
               v_gate_read: float = V_GATE_VGS0, n_avg: int = 32) -> float:
    """
    Read the stored state: device current at the fixed read bias.

    For a FeFET the read gate is V_GS = 0, which is v_gate = V_BIAS. The gate is never
    swept during a state read, because sweeping it is what writes the device.
    """
    base = baseline_current(pcb, reader, col, v_in, n_avg=n_avg)
    isolate(pcb, row, col, v_gate_read, v_in)
    return reader.read_current(col, n_avg=n_avg) - base


def program(pcb, row: int, col: int, v_gate_pulse: float, width_us: float,
            v_gate_idle: float = V_GATE_OFF, v_in: float = V_BIAS) -> tuple[float, str]:
    """
    Apply one gate programming pulse to the device under test.

    The drains are parked at V_BIAS first, so V_DS = 0 during the pulse and the write
    is a pure gate-field event with no channel current. Returns the applied width in
    microseconds and the timing path used ('firmware' or 'host').
    """
    for r in range(N_ROWS):
        pcb.set_input_voltage(r, v_in)
    for r in range(N_ROWS):
        for c in range(N_ACTIVE_COLS):
            pcb.set_weight(r, active_hw_col(r, c), V_GATE_OFF)
        pcb.set_weight(r, ref_hw_col(r), V_GATE_OFF)

    if not hasattr(pcb, "pulse_gate"):
        raise RuntimeError(
            "This interface has no pulse_gate(); programming needs the real hardware. "
            "The digital twin models conduction only, not polarisation."
        )
    return pcb.pulse_gate(row, active_hw_col(row, col),
                          v_gate_pulse, v_gate_idle, width_us)


# Analysis -----------------------------------------------------------------------

def fit_subthreshold(v_gate: np.ndarray, i_dev: np.ndarray, i_lo: float, i_hi: float,
                     i_ref: float = 100e-9) -> dict:
    """
    Log-linear fit of ln(I) against gate voltage over the window [i_lo, i_hi].

    Returns the slope factor N (I ~ exp(V_GS / (N * V_T))), the subthreshold swing in
    mV/decade, the gate voltage at i_ref, and the fit coefficients. n_points tells you
    how much of the sweep was actually usable; below about 4 the fit is meaningless and
    the returned values are nan.
    """
    mask = np.isfinite(i_dev) & (i_dev > i_lo) & (i_dev < i_hi)
    out = {"n_points": int(mask.sum()), "i_lo": i_lo, "i_hi": i_hi}
    if mask.sum() < 4:
        out.update(N=np.nan, ss_mV_dec=np.nan, v_gate_at_iref=np.nan,
                   m=np.nan, b=np.nan, i_ref=i_ref)
        return out

    m, b = np.polyfit(v_gate[mask], np.log(i_dev[mask]), 1)
    n = 1.0 / (m * V_T)
    out.update(
        N=float(n),
        ss_mV_dec=float(n * V_T * np.log(10) * 1e3),
        v_gate_at_iref=float((np.log(i_ref) - b) / m),
        m=float(m), b=float(b), i_ref=i_ref,
    )
    return out


def fmt_A(i: float) -> str:
    """Format a current with a unit that keeps it readable (pA, nA or uA)."""
    a = abs(i)
    if not np.isfinite(i):
        return "   nan   "
    if a < 1e-9:
        return f"{i * 1e12:8.2f} pA"
    if a < 1e-6:
        return f"{i * 1e9:8.3f} nA"
    return f"{i * 1e6:8.3f} uA"


def readable_window(reader, col: int) -> tuple[float, float]:
    """
    Current range this readout path can actually resolve on this column.

    Lower bound is three times the resolution, upper bound is 80 percent of the current
    that drives V_out to 0 V, where the TIA clips and the reading stops being linear.
    """
    return 3.0 * reader.resolution_A(col), 0.8 * (V_BIAS / R_FB)


def check_requirements(i_on: float, i_off: float) -> dict:
    """
    Compare a measured on/off pair against the device requirements.

    on >= 10 nA per device so that three summed devices clear the Arduino ADC,
    off <= 1 nA, ratio >= 10 for a 1-bit margin.
    """
    ratio = float(i_on / i_off) if i_off > 0 else float("inf")
    return {
        "i_on": i_on, "i_off": i_off, "ratio": ratio,
        "on_pass": bool(i_on >= I_ON_TARGET_A),
        "off_pass": bool(i_off <= I_OFF_MAX_A),
        "ratio_pass": bool(ratio >= ON_OFF_MIN),
        "all_pass": bool(i_on >= I_ON_TARGET_A and i_off <= I_OFF_MAX_A
                         and ratio >= ON_OFF_MIN),
    }


def format_requirements(chk: dict) -> str:
    def mark(ok: bool) -> str:
        return "PASS" if ok else "FAIL"
    return "\n".join([
        f"on-state  {chk['i_on'] * 1e9:9.3f} nA   target >= {I_ON_TARGET_A * 1e9:.0f} nA"
        f"    {mark(chk['on_pass'])}",
        f"off-state {chk['i_off'] * 1e9:9.3f} nA   target <= {I_OFF_MAX_A * 1e9:.0f} nA"
        f"     {mark(chk['off_pass'])}",
        f"on/off    {chk['ratio']:9.1f}      target >= {ON_OFF_MIN:.0f}"
        f"       {mark(chk['ratio_pass'])}",
    ])
