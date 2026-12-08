# Replaces can_stepper/canstepper/tmc2209.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""TMC5160 current-scale and unit helpers for the NEMA 23 board (host side).

The TMC5160 drives external MOSFETs, so its current formula uses the sense
resistor alone (no internal +20 mΩ term as on the TMC2209)::

    I_RMS = GLOBALSCALER/256 × (CS + 1)/32 × V_FS / R_SENSE / √2

``CS_ACTUAL`` (0–31, reported in ``Tel.DRIVER``) is the driver's live
current-regulation scale, not an ADC measurement of phase current.

Unit helpers convert between degrees and the TMC5160 ramp-generator
registers (VMAX, AMAX), which run on the driver clock ``fCLK``.
"""

from __future__ import annotations

import math

# Sense resistors R506/R513 = 75 mΩ.
NEMA23_RSENSE_OHM = 0.075
TMC5160_VFS_V = 0.325
TMC5160_FCLK_HZ = 12_000_000  # internal oscillator (CLK grounded), nominal value
USTEPS_PER_REV_256 = 200 * 256

VMAX_MAX = 8_388_096   # 2^23 - 512
AMAX_MAX = 65_535      # 16-bit


def full_scale_rms_amps(
    rsense_ohm: float = NEMA23_RSENSE_OHM,
    vfs_v: float = TMC5160_VFS_V,
    globalscaler: int = 256,
) -> float:
    """RMS current at ``CS=31`` for the given sense network (3.06 A at defaults)."""
    if rsense_ohm <= 0:
        raise ValueError("rsense_ohm must be positive")
    if not 1 <= int(globalscaler) <= 256:
        raise ValueError(f"globalscaler must be 1..256, got {globalscaler}")
    return (int(globalscaler) / 256.0) * vfs_v / rsense_ohm / math.sqrt(2.0)


def commanded_rms_amps(
    cs_actual: int,
    *,
    rsense_ohm: float = NEMA23_RSENSE_OHM,
    vfs_v: float = TMC5160_VFS_V,
    globalscaler: int = 256,
) -> float:
    """Convert TMC5160 ``CS_ACTUAL`` (0–31) to commanded/regulated I_RMS in amperes.

    This is the regulation target scale, not supply current and not
    instantaneous coil current.
    """
    cs = int(cs_actual)
    if not 0 <= cs <= 31:
        raise ValueError(f"cs_actual must be 0..31, got {cs}")
    return ((cs + 1) / 32.0) * full_scale_rms_amps(rsense_ohm, vfs_v, globalscaler)


def percent_to_irun(percent: float) -> int:
    """RUN_CURRENT / HOLD_CURRENT percent -> TMC5160 IRUN/IHOLD (0..31)."""
    pct = float(percent)
    if not 0.0 <= pct <= 100.0:
        raise ValueError(f"percent must be 0..100, got {percent}")
    return max(0, min(31, round(pct * 32.0 / 100.0) - 1))


def irun_to_percent(irun: int) -> float:
    """TMC5160 IRUN/IHOLD (0..31) -> percent of full scale."""
    i = int(irun)
    if not 0 <= i <= 31:
        raise ValueError(f"irun must be 0..31, got {irun}")
    return (i + 1) * 100.0 / 32.0


def _usteps_per_deg(steps_per_rev: int, microsteps: int) -> float:
    return steps_per_rev * microsteps / 360.0


def deg_s_to_vmax(
    deg_s: float,
    *,
    steps_per_rev: int = 200,
    microsteps: int = 256,
    fclk_hz: float = TMC5160_FCLK_HZ,
) -> int:
    """Speed in deg/s -> TMC5160 VMAX register value (rounded)."""
    v_usteps = abs(float(deg_s)) * _usteps_per_deg(steps_per_rev, microsteps)
    return round(v_usteps * 2 ** 24 / fclk_hz)


def vmax_to_deg_s(
    vmax: int,
    *,
    steps_per_rev: int = 200,
    microsteps: int = 256,
    fclk_hz: float = TMC5160_FCLK_HZ,
) -> float:
    """TMC5160 VMAX register value -> speed in deg/s."""
    v_usteps = float(vmax) * fclk_hz / 2 ** 24
    return v_usteps / _usteps_per_deg(steps_per_rev, microsteps)


def deg_s2_to_amax(
    deg_s2: float,
    *,
    steps_per_rev: int = 200,
    microsteps: int = 256,
    fclk_hz: float = TMC5160_FCLK_HZ,
) -> int:
    """Acceleration in deg/s^2 -> TMC5160 AMAX register value (rounded)."""
    a_usteps = abs(float(deg_s2)) * _usteps_per_deg(steps_per_rev, microsteps)
    return round(a_usteps * (512 * 256) * 2 ** 24 / fclk_hz ** 2)


def amax_to_deg_s2(
    amax: int,
    *,
    steps_per_rev: int = 200,
    microsteps: int = 256,
    fclk_hz: float = TMC5160_FCLK_HZ,
) -> float:
    """TMC5160 AMAX register value -> acceleration in deg/s^2."""
    a_usteps = float(amax) * fclk_hz ** 2 / (512 * 256) / 2 ** 24
    return a_usteps / _usteps_per_deg(steps_per_rev, microsteps)
