"""
Column readout paths.

Two instruments can read a TIA output, differing by ~1000x in resolution:

  Arduino ADC   10 bit, 4.888 mV/code over R_FB = 1.5 MOhm -> 3.26 nA per code.
                Always available, reads all three columns at once, no extra wiring.
                Blind below ~3 nA, so it cannot see a FeFET off-state.

  Keithley 2450 Source I = 0 A / Measure V on one SMA tap (J4/J5/J6), LO on the
                V_BIAS net. Measured noise 1.6 uV std -> 1.1 pA (1 sigma), 3.3 pA
                minimum resolvable (3 sigma). One column at a time, needs a cable.

ColumnReader picks whichever is present and exposes the same call for both, so a
notebook does not branch on the instrument. Requires pyvisa only if a SMU is used.
"""

from __future__ import annotations

import time

import numpy as np

from .interfaces import ADC_MAX, R_FB, V_BIAS, V_CC

# SMA tap for each logical column, confirmed against a Fluke 87V.
SMA_LABEL = {0: "J4 (A0)", 1: "J5 (A1)", 2: "J6 (A2)"}


class Keithley2450:
    """
    Keithley 2450 wired as a voltmeter across (V_out - V_BIAS).

    FORCE HI on the SMA centre of one column, FORCE LO on the V_BIAS net. Sourcing
    0 A and measuring V makes the SMU a high-impedance differential voltmeter, so it
    does not load the op-amp output and the 1.0 V pedestal is subtracted in hardware
    rather than in software.

    Front and rear terminals are two physically separate connector pairs, switched by
    an internal relay. Unlike some SMUs this relay is remote-controllable, so the
    correct pair is selected here in software (default 'rear') instead of depending on
    whichever the front-panel TERMINALS button was last left on.
    """

    def __init__(self, resource: str, nplc: float = 1.0, timeout_ms: int = 10000,
                 terminals: str = "rear") -> None:
        import pyvisa

        if terminals not in ("front", "rear"):
            raise ValueError(f"terminals must be 'front' or 'rear', got {terminals!r}")

        self._rm = pyvisa.ResourceManager()
        self.inst = self._rm.open_resource(resource)
        self.inst.timeout = timeout_ms
        self.resource = resource
        self.idn = self.inst.query("*IDN?").strip()

        self.inst.write("*RST")
        self.inst.write(f":ROUT:TERM {'REAR' if terminals == 'rear' else 'FRONT'}")
        # Confirm the relay actually switched, rather than trust the write silently.
        actual = self.inst.query(":ROUT:TERM?").strip().upper()
        self.terminals = "rear" if actual.startswith("REAR") else "front"
        if self.terminals != terminals:
            raise IOError(
                f"asked for {terminals!r} terminals, instrument still reports {actual!r} "
                "after :ROUT:TERM. Check the front-panel TERMINALS indicator and firmware "
                "version (System > Info)."
            )

        self.inst.write(":SOUR:FUNC CURR")
        self.inst.write(":SOUR:CURR 0")
        self.inst.write(":SOUR:CURR:VLIM 20")     # compliance well clear of the ~1 V signal
        self.inst.write(":SENS:FUNC 'VOLT'")
        self.inst.write(":SENS:VOLT:RANG:AUTO ON")
        self.inst.write(":SENS:VOLT:RSEN OFF")    # 2-wire: FORCE HI/LO only, no sense leads
        self.inst.write(f":SENS:VOLT:NPLC {nplc}")
        self.inst.write(":OUTP ON")

    def read_voltage(self, n_avg: int = 1) -> float:
        """Mean of n_avg readings of (V_out - V_BIAS), in volts."""
        vals = [float(self.inst.query(":READ?")) for _ in range(n_avg)]
        return float(np.mean(vals))

    def close(self) -> None:
        try:
            self.inst.write(":OUTP OFF")
            self.inst.close()
        finally:
            self._rm.close()

    @staticmethod
    def find(model: str = "2450") -> str | None:
        """First VISA resource whose *IDN? mentions the model. None if not found."""
        try:
            import pyvisa
        except ImportError:
            return None
        try:
            rm = pyvisa.ResourceManager()
        except Exception:
            return None            # no VISA runtime installed
        try:
            for res in rm.list_resources():
                try:
                    inst = rm.open_resource(res)
                    inst.timeout = 2000
                    idn = inst.query("*IDN?")
                    inst.close()
                    if model in idn:
                        return res
                except Exception:
                    continue       # not a SCPI instrument, or busy
        finally:
            rm.close()
        return None


class ColumnReader:
    """
    Reads one crossbar column as a current, through whichever instrument is available.

    smu_col is the logical column the SMU cable is attached to. Every other column
    falls back to the Arduino ADC regardless of the SMU, since the SMU reads one tap.

    All currents are returned as POSITIVE device current. The TIA inverts:
    V_out = V_BIAS - I_col * R_FB, so I_col = (V_BIAS - V_out) / R_FB.
    """

    def __init__(self, pcb, smu: Keithley2450 | None = None, smu_col: int | None = None):
        self.pcb = pcb
        self.smu = smu
        self.smu_col = smu_col if smu is not None else None

    def uses_smu(self, col: int) -> bool:
        return self.smu is not None and col == self.smu_col

    def resolution_A(self, col: int) -> float:
        """Smallest resolvable current change on this column, in amperes."""
        if self.uses_smu(col):
            return 3.3e-12          # measured 3 sigma floor, Keithley 2450
        return (V_CC / ADC_MAX) / R_FB   # 3.26 nA, one ADC code

    def read_current(self, col: int, n_avg: int = 16) -> float:
        """
        Absolute column current. Includes the board pedestal; subtract a baseline
        measured with all devices off to get device current (see read_delta).
        """
        if self.uses_smu(col):
            return -self.smu.read_voltage(n_avg) / R_FB
        acc = 0.0
        for _ in range(n_avg):
            acc += self.pcb.read_adcs()[col]
        v_out = self.pcb.adc_to_voltage(acc / n_avg)
        return (V_BIAS - v_out) / R_FB

    def read_delta(self, col: int, baseline_A: float, n_avg: int = 16) -> float:
        """Column current with the all-devices-off pedestal removed."""
        return self.read_current(col, n_avg) - baseline_A

    def noise_A(self, col: int, n: int = 64) -> float:
        """Standard deviation of repeated reads, in amperes. Run with devices off."""
        vals = [self.read_current(col, n_avg=1) for _ in range(n)]
        return float(np.std(vals))

    def describe(self, col: int) -> str:
        if self.uses_smu(col):
            return (f"Keithley 2450 on {SMA_LABEL[col]}, resolution "
                    f"{self.resolution_A(col) * 1e12:.1f} pA")
        return (f"Arduino ADC col{col}, resolution "
                f"{self.resolution_A(col) * 1e9:.2f} nA")


def open_reader(pcb, mode: str = "auto", smu_col: int | None = None,
                resource: str | None = None, nplc: float = 1.0,
                terminals: str = "rear") -> ColumnReader:
    """
    Build a ColumnReader.

    mode 'auto' : use the SMU if one is found on VISA, otherwise the Arduino ADC.
    mode 'on'   : require the SMU; raise if it cannot be opened.
    mode 'off'  : Arduino ADC only, do not touch VISA.

    terminals selects the 2450's front or rear connector pair by relay, in software.
    Default 'rear' matches the SMA cabling this project uses; the front-panel
    TERMINALS button and its indicator are not consulted or relied on.
    """
    if mode == "off" or smu_col is None:
        return ColumnReader(pcb)

    res = resource or Keithley2450.find()
    if res is None:
        if mode == "on":
            raise RuntimeError(
                "No Keithley 2450 found on VISA. Check the USB/LAN cable and that the "
                "VISA runtime is installed, or set mode='off' to use the Arduino ADC."
            )
        return ColumnReader(pcb)

    try:
        smu = Keithley2450(res, nplc=nplc, terminals=terminals)
    except Exception as exc:
        if mode == "on":
            raise
        print(f"SMU at {res} could not be opened ({exc}); falling back to Arduino ADC.")
        return ColumnReader(pcb)

    time.sleep(0.2)
    return ColumnReader(pcb, smu=smu, smu_col=smu_col)


def self_check() -> int:
    """
    Connection check for the precision readout path. Run as:

        python -m hw_core.instruments

    Lists every VISA resource, identifies a Keithley 2450, and takes a test reading.
    Returns a process exit code.
    """
    print("VISA backend")
    try:
        import pyvisa
    except ImportError:
        print("  pyvisa is not installed.   pip install pyvisa pyvisa-py")
        return 1
    try:
        rm = pyvisa.ResourceManager()
    except Exception as exc:
        print(f"  no VISA runtime available: {exc}")
        print("  Install NI-VISA or Keysight IO Libraries, or use the pure-Python")
        print("  backend:   pip install pyvisa-py")
        return 1
    print(f"  {rm}")

    print("\nResources")
    try:
        resources = rm.list_resources()
    except Exception as exc:
        print(f"  enumeration failed: {exc}")
        rm.close()
        return 1
    if not resources:
        print("  none found.")
        print("  Check the USB cable, and that the instrument is powered on.")
        rm.close()
        return 1
    for res in resources:
        idn = ""
        try:
            inst = rm.open_resource(res)
            inst.timeout = 2000
            idn = inst.query("*IDN?").strip()
            inst.close()
        except Exception as exc:
            idn = f"<no response: {type(exc).__name__}>"
        print(f"  {res}\n      {idn}")
    rm.close()

    print("\nKeithley 2450")
    found = Keithley2450.find()
    if found is None:
        print("  not found among the resources above.")
        print("  If the instrument is listed but did not answer *IDN?, its command set is")
        print("  probably wrong. On the front panel set:")
        print("      MENU > System > Settings > Command Set = SCPI")
        print("  TSP and the 2400-emulation set do not answer these commands.")
        return 1

    print(f"  {found}")
    try:
        smu = Keithley2450(found)   # terminals='rear' by default, verified inside __init__
        print(f"  {smu.idn}")
        print(f"  terminals: {smu.terminals} (selected by :ROUT:TERM, not the front-panel button)")
        v = smu.read_voltage(n_avg=4)
        print(f"  test reading: {v * 1e3:+.4f} mV")
        smu.close()
    except Exception as exc:
        print(f"  opened but failed to read: {exc}")
        return 1

    print("\nReady. Wire FORCE HI/LO to the REAR panel: HI to the SMA centre of the")
    print("column you are measuring, LO to the V_BIAS net (not to ground).")
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(self_check())
