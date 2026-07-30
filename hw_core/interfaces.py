from __future__ import annotations

import time
from abc import ABC, abstractmethod

import numpy as np

V_REF  = 4.096   # V   — AD5328 reference (bench supply set here; measured 4.098 at the
                 #       DAC pins, i.e. 0.5 LSB of offset at 12 bit — below every other error)
V_CC   = 5.0     # V   — Arduino ADC supply / rail
V_BIAS = 1.0     # V   — TIA virtual ground (source pin of all transistors)
R_FB   = 1.5e6   # Ohm — TIA feedback resistor (R3=R4=R5 = 1.5 MΩ, measured on PCB)
DAC_BITS = 12
ADC_BITS = 10
DAC_MAX  = (1 << DAC_BITS) - 1   # 4095
ADC_MAX  = (1 << ADC_BITS) - 1   # 1023

N_ROWS        = 3   # fixed by hardware
N_COLS        = 4   # 3 active output columns + 1 reference column
N_ACTIVE_COLS = 3

# Derived readout limits (see README "Readout budget").
I_LSB      = (V_CC / ADC_MAX) / R_FB   # 3.26 nA per ADC code
I_FS_CLIP  = V_BIAS / R_FB             # 0.667 uA — column current that drives V_out to 0
I_TIA_MAX  = (V_CC - V_BIAS) / R_FB    # 2.67 uA — TIA linear limit


# Gate DAC channel mapping. The reference column sits at a different hardware column
# index on row 0 than on rows 1-2, so the logical column index cannot be used directly.
#   row 0: hw cols {1,2,3} are active (logical 0,1,2 -> hw 3,2,1), hw col 0 is reference
#   rows 1-2: hw cols {0,1,2} are active (logical == hw), hw col 3 is reference
_ROW0_ACTIVE_HW = {0: 3, 1: 2, 2: 1}


def active_hw_col(row: int, logical_col: int) -> int:
    """Hardware gate column for the active device at (row, logical_col)."""
    return _ROW0_ACTIVE_HW[logical_col] if row == 0 else logical_col


def ref_hw_col(row: int) -> int:
    """Hardware gate column of the reference device in this row."""
    return 0 if row == 0 else 3


def _quantize_dac(voltage: float) -> float:
    code = int(round(float(np.clip(voltage / V_REF, 0.0, 1.0)) * DAC_MAX))
    return code / DAC_MAX * V_REF


# Weight / current encoders. vth_eff is the per-device effective threshold
# (V_Gate_transition - V_BIAS) from notebook 01. At w=1 the gate sits at V_Gate_transition,
# where a single device sources I_FS = V_BIAS / R_FB (~0.667 uA, the V_out=0 point).
# NOTE: absolute current targeting is rough until I_0 is calibrated per device (hardware
# measured ~10x over target). Relative ordering is reliable.
_N_IDEAL_DEFAULT = 3.19   # measured (2N7002, notebook 02 Part A5 cal; SS ~190 mV/dec)
_V_T_DEFAULT     = 0.02585

def encode_weight(w: float, vth_eff: float,
                  n_ideal: float = _N_IDEAL_DEFAULT, v_t: float = _V_T_DEFAULT) -> float:
    """Gate voltage for relative weight w (current = w * I_FS at V_DS >> V_T)."""
    if w <= 1e-12:
        return 0.0
    return float(vth_eff + V_BIAS + n_ideal * v_t * np.log(w))

def encode_current(i_target: float, vth_eff: float,
                   n_ideal: float = _N_IDEAL_DEFAULT, v_t: float = _V_T_DEFAULT) -> float:
    """Gate voltage for an absolute per-device target current (rough; needs I_0 cal)."""
    i_fs = V_BIAS / R_FB
    if i_target <= 0:
        return 0.0
    return float(vth_eff + V_BIAS + n_ideal * v_t * np.log(i_target / i_fs))


class HardwareInterface(ABC):
    @abstractmethod
    def set_dac_voltage(self, dac_id: int, channel: int, voltage: float) -> None:
        """Write voltage to one DAC channel (12-bit quantized, V_REF = 4.096 V)."""

    @abstractmethod
    def read_adcs(self) -> list[int]:
        """Return 10-bit ADC codes in logical column order [col0, col1, col2]."""

    @abstractmethod
    def pulse_ldac(self) -> None:
        """Latch all pending DAC registers to outputs simultaneously."""


class RealArduino(HardwareInterface):
    """Serial bridge to the Arduino Mega firmware (firmware_mega/src/main.cpp)."""

    def __init__(self, port: str = "COM3", baudrate: int = 115200,
                 timeout: float = 1.0) -> None:
        import serial
        self._ser = serial.Serial(port, baudrate, timeout=timeout)
        self._fw_id: str | None = None
        time.sleep(2.0)

    def set_dac_voltage(self, dac_id: int, channel: int, voltage: float) -> None:
        code = int(round(float(np.clip(voltage / V_REF, 0.0, 1.0)) * DAC_MAX))
        self._ser.write(f"W {dac_id} {channel} {code}\n".encode())
        resp = self._ser.readline().decode().strip()
        if resp != "OK":
            raise IOError(f"firmware error on DAC write: {resp!r}")

    def read_adcs(self) -> list[int]:
        """Read physical ADC, compensate for A0/A2 PCB swap, return logical order."""
        self._ser.write(b"R\n")
        line = self._ser.readline().decode().strip()
        raw = [int(x) for x in line.split(",")]
        # Physical A0 → col2, A1 → col1, A2 → col0 (PCB layout error).
        # Logical [col0, col1, col2] = [A2, A1, A0].
        return [raw[2], raw[1], raw[0]]

    def pulse_ldac(self) -> None:
        self._ser.write(b"L\n")
        resp = self._ser.readline().decode().strip()
        if resp != "OK":
            raise IOError(f"firmware error on LDAC: {resp!r}")

    # Timed gate pulses (FeFET programming).

    def firmware_id(self) -> str:
        """Firmware identity string. Firmware without the '?' command answers 'ERR'."""
        if self._fw_id is None:
            self._ser.reset_input_buffer()
            self._ser.write(b"?\n")
            self._fw_id = self._ser.readline().decode().strip()
        return self._fw_id

    @property
    def supports_pulse(self) -> bool:
        """True when the firmware implements the atomic 'P' pulse command."""
        fw = self.firmware_id()
        return "CMD:" in fw and "P" in fw.split("CMD:")[-1]

    def pulse_dac(self, dac_id: int, channel: int, v_pulse: float,
                  v_idle: float = 0.0, width_us: float = 1000.0) -> tuple[float, str]:
        """
        Drive one DAC channel to v_pulse for width_us, then back to v_idle.

        Returns (measured_width_us, method).

        method 'firmware': the whole sequence runs on the Arduino, timed by its own
            timer. Floor ~250 us (one software-SPI write plus AD5328 settling), jitter
            of a few us. This is the accurate path.
        method 'host': fallback for firmware without the 'P' command. Each edge costs a
            full serial round trip, so the floor is milliseconds with millisecond jitter.
            Usable only for pulses much longer than that.

        In both cases the RETURNED width is what was actually applied; the requested
        width is only a lower bound.
        """
        code_p = int(round(float(np.clip(v_pulse / V_REF, 0.0, 1.0)) * DAC_MAX))
        code_i = int(round(float(np.clip(v_idle  / V_REF, 0.0, 1.0)) * DAC_MAX))

        if self.supports_pulse:
            prev_timeout = self._ser.timeout
            self._ser.timeout = max(prev_timeout or 1.0, width_us / 1e6 + 2.0)
            try:
                self._ser.write(
                    f"P {dac_id} {channel} {code_p} {code_i} {int(round(width_us))}\n".encode()
                )
                resp = self._ser.readline().decode().strip()
            finally:
                self._ser.timeout = prev_timeout
            if not resp.startswith("OK"):
                raise IOError(f"firmware error on pulse: {resp!r}")
            return float(resp.split()[1]), "firmware"

        # Host-driven fallback: two ordinary writes with a sleep between them.
        t0 = time.perf_counter()
        self.set_dac_voltage(dac_id, channel, v_pulse)
        t_edge = time.perf_counter()
        remaining = width_us / 1e6 - (t_edge - t0)
        if remaining > 0:
            time.sleep(remaining)
        self.set_dac_voltage(dac_id, channel, v_idle)
        return (time.perf_counter() - t_edge) * 1e6, "host"

    def pulse_gate(self, row: int, col: int, v_pulse: float,
                   v_idle: float = 0.0, width_us: float = 1000.0) -> tuple[float, str]:
        """pulse_dac() addressed by crossbar site, using the same map as set_weight()."""
        if row < 2:
            return self.pulse_dac(1, row * N_COLS + col, v_pulse, v_idle, width_us)
        return self.pulse_dac(2, col, v_pulse, v_idle, width_us)

    def round_trip_us(self, n: int = 50) -> float:
        """Mean serial round-trip time for one DAC write, measured on this PC."""
        t0 = time.perf_counter()
        for _ in range(n):
            self.set_dac_voltage(1, 0, 0.0)
        return (time.perf_counter() - t0) / n * 1e6

    # Convenience methods matching VirtualPCB interface so notebooks run on either.

    I_0     = 1e-6    # A   — assumed reference current for extract_vth noise floor
    N_IDEAL = 1.5     # subthreshold slope factor (update after profiling)
    V_T     = 0.02585 # V   — thermal voltage at 300 K

    @property
    def n_cols(self) -> int:
        return N_COLS

    def set_weight(self, row: int, col: int, voltage: float) -> None:
        """Set gate voltage for transistor (row, col) using the hardware DAC mapping."""
        if row < 2:
            self.set_dac_voltage(1, row * N_COLS + col, voltage)
        else:
            self.set_dac_voltage(2, col, voltage)

    def set_input_voltage(self, row: int, voltage: float) -> None:
        """Set drain voltage for row i (V_DS = voltage - V_BIAS)."""
        self.set_dac_voltage(2, 5 + row, voltage)

    def adc_to_voltage(self, code: int) -> float:
        return code / ADC_MAX * V_CC

    def voltage_to_current(self, v_out: float) -> float:
        """Invert TIA: I = (V_out - V_BIAS) / R_FB (signed)."""
        return (v_out - V_BIAS) / R_FB

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()

    def __enter__(self) -> RealArduino:
        return self

    def __exit__(self, *_) -> None:
        self.close()


class VirtualPCB(HardwareInterface):
    """
    Digital twin of the 3x4 2N7002 crossbar with AD8608 TIA and TL074 current mirror.

    Physical topology:
        Rows 0-2: pixel inputs applied to transistor drains (V_in[i] from DAC_INPUTS).
        Cols 0-2: active columns, each summed into an AD8608 TIA. ADC reads V_out[j].
        Col    3: reference column, summed into a TL074 active current mirror.

    The mirror is DISABLED by default (mirror_enabled=False), matching the validated
    hardware configuration: on the built board the mirror has no usable linear region,
    so signed weights are done by digital column subtraction instead (notebook 04).
    mirror_enabled=True keeps the differential model available for design work, but it
    describes an intended circuit, not the measured one.

    Transistor model (subthreshold triode region):
        I_D[i,j] = I_0 * exp((V_GS[i,j] - V_th[i,j]) / (N_IDEAL * V_T))
                       * (1 - exp(-V_DS[i] / V_T))
        V_DS[i] = max(V_in[i] - V_BIAS, 0)
        V_in = 1.0 V (black pixel) → V_DS = 0 → I_D = 0
        V_in = 1.1 V (white pixel) → V_DS = 0.1 V → drain factor ≈ 0.979

    DAC channel mapping (hardware netlist):
        DAC 1 ch 0..3 → V_GS for row 0, cols 0..3
        DAC 1 ch 4..7 → V_GS for row 1, cols 0..3
        DAC 2 ch 0..3 → V_GS for row 2, cols 0..3
        DAC 2 ch 5..7 (F,G,H) → V_in for rows 0, 1, 2

    Column current:
        mirror off (default): I_net[j] = -I_active[j]
        mirror on:            I_net[j] = I_ref_total * mirror_mismatch[j] - I_active[j]
        I_ref_total = sum_i I_D[i, 3]
        mirror_mismatch ~ N(1.0, 0.05^2), shape (3,), one per active column mirror leg.

    TIA (sign confirmed on hardware):
        V_out[j] = clip(V_BIAS + I_net[j] * R_FB, 0, V_CC)
        Matrix (active) current LOWERS V_out; reference current RAISES it.
        Large matrix current → V_out clipped to 0 V (the analog ReLU floor).

    Gate column shift:
        Indices into _vgs are HARDWARE gate columns, the same ones set_weight() takes.
        Row 0 is wired differently from rows 1-2: its hardware columns 3,2,1 feed
        logical output columns 0,1,2 and hardware column 0 is its reference device,
        while on rows 1-2 hardware column j feeds logical column j and column 3 is the
        reference. The twin reproduces that shift, so notebook code addressing devices
        through active_hw_col()/ref_hw_col() behaves the same here as on the board.

    ADC swap:
        Physical A0 and A2 are swapped on the PCB. read_adcs() always returns
        logical [col0, col1, col2] after compensation (mirrors RealArduino behaviour).
    """

    I_0      = 1e-6    # A   — drain current at V_GS = V_th, V_DS >> V_T
    N_IDEAL  = 1.5     # subthreshold slope factor
    V_T      = 0.02585 # V   — thermal voltage at 300 K
    VTH_MEAN = 1.75    # V
    VTH_STD  = 0.25    # V   — ~3σ covers the [1.0, 2.5] V spec range

    def __init__(self, seed: int | None = 42, mirror_enabled: bool = False) -> None:
        self.mirror_enabled = mirror_enabled
        rng = np.random.default_rng(seed)
        self.vth_matrix: np.ndarray = np.clip(
            rng.normal(self.VTH_MEAN, self.VTH_STD, (N_ROWS, N_COLS)), 1.0, 2.5
        )
        # One mirror gain per active output column, D2D variation ~5%
        self.mirror_mismatch: np.ndarray = np.clip(
            rng.normal(1.0, 0.05, N_ACTIVE_COLS), 0.0, None
        )
        self._vgs: np.ndarray = np.zeros((N_ROWS, N_COLS))      # gate voltages, V
        self._v_in: np.ndarray = np.full(N_ROWS, V_BIAS)         # drain voltages, V

    @property
    def n_rows(self) -> int:
        return N_ROWS

    @property
    def n_cols(self) -> int:
        return N_COLS

    def set_dac_voltage(self, dac_id: int, channel: int, voltage: float) -> None:
        v_q = _quantize_dac(voltage)
        if dac_id == 1:
            row, col = divmod(channel, N_COLS)
            if row <= 1:
                self._vgs[row, col] = v_q
        elif dac_id == 2:
            if 0 <= channel <= 3:
                self._vgs[2, channel] = v_q
            elif 5 <= channel <= 7:
                self._v_in[channel - 5] = v_q

    def pulse_ldac(self) -> None:
        pass

    def set_weight(self, row: int, col: int, voltage: float) -> None:
        """Set gate voltage for transistor (row, col) using the hardware DAC mapping."""
        if row < 2:
            self.set_dac_voltage(1, row * N_COLS + col, voltage)
        else:
            self.set_dac_voltage(2, col, voltage)

    def set_input_voltage(self, row: int, voltage: float) -> None:
        """Set drain voltage for row i (V_DS = voltage - V_BIAS)."""
        self.set_dac_voltage(2, 5 + row, voltage)

    def _compute_currents(self) -> np.ndarray:
        """Return I_D matrix, shape (N_ROWS, N_COLS), using the triode model."""
        vds = np.maximum(self._v_in - V_BIAS, 0.0)            # (3,)
        drain_factor = 1.0 - np.exp(-vds / self.V_T)          # (3,)
        exp_arg = np.clip(
            (self._vgs - self.vth_matrix) / (self.N_IDEAL * self.V_T),
            -500.0, 500.0,
        )
        return self.I_0 * np.exp(exp_arg) * drain_factor[:, np.newaxis]

    def read_adcs(self) -> list[int]:
        """Compute TIA outputs and return 10-bit codes in logical [col0,col1,col2] order."""
        i_mat = self._compute_currents()                       # (3, 4), hardware columns

        # Route each hardware gate column to the output column it actually feeds.
        i_active    = np.zeros(N_ACTIVE_COLS)
        i_ref_total = 0.0
        for row in range(N_ROWS):
            for logical in range(N_ACTIVE_COLS):
                i_active[logical] += i_mat[row, active_hw_col(row, logical)]
            i_ref_total += i_mat[row, ref_hw_col(row)]

        # Hardware-confirmed sign: matrix (active) current LOWERS V_out, mirror
        # (reference) current RAISES it. V_out = V_BIAS + (I_ref - I_col)*R_FB.
        # More matrix current -> lower V_out -> clips at 0V (the analog ReLU floor).
        if self.mirror_enabled:
            i_net = i_ref_total * self.mirror_mismatch - i_active   # (3,)
        else:
            i_net = -i_active                                       # (3,)
        v_out = np.clip(V_BIAS + i_net * R_FB, 0.0, V_CC)     # (3,)
        codes = np.clip(
            np.round(v_out / V_CC * ADC_MAX).astype(int), 0, ADC_MAX
        )
        return codes.tolist()

    def adc_to_voltage(self, code: int) -> float:
        return code / ADC_MAX * V_CC

    def voltage_to_current(self, v_out: float) -> float:
        """Invert TIA: I = (V_out - V_BIAS) / R_FB (signed; negative means ReLU clipped)."""
        return (v_out - V_BIAS) / R_FB
