import struct

import pytest

from canstepper23 import PARAMS, Param
from canstepper23.telemetry import DriverStatus
from canstepper23.tmc5160 import (
    AMAX_MAX,
    NEMA23_RSENSE_OHM,
    VMAX_MAX,
    amax_to_deg_s2,
    commanded_rms_amps,
    deg_s2_to_amax,
    deg_s_to_vmax,
    full_scale_rms_amps,
    irun_to_percent,
    percent_to_irun,
    vmax_to_deg_s,
)


def test_full_scale_is_3_06_a_at_75_mohm():
    assert NEMA23_RSENSE_OHM == 0.075
    assert full_scale_rms_amps() == pytest.approx(0.325 / 0.075 / 2 ** 0.5)
    assert full_scale_rms_amps() == pytest.approx(3.064, abs=1e-3)


def test_commanded_current_has_no_internal_resistance_term():
    # ANALYSIS.md finding 1: IRUN 16 on 75 mOhm is ~1.63 A, not 1.29 A.
    assert commanded_rms_amps(16) == pytest.approx(1.628, abs=1e-3)
    assert commanded_rms_amps(20) == pytest.approx(2.011, abs=1e-3)
    assert commanded_rms_amps(31) == pytest.approx(full_scale_rms_amps())
    with pytest.raises(ValueError):
        commanded_rms_amps(32)


def test_globalscaler_scales_linearly():
    assert full_scale_rms_amps(globalscaler=128) == pytest.approx(full_scale_rms_amps() / 2)


def test_percent_irun_mapping():
    assert percent_to_irun(100) == 31
    assert percent_to_irun(35) == 10
    assert percent_to_irun(0) == 0
    assert irun_to_percent(31) == pytest.approx(100.0)
    assert irun_to_percent(percent_to_irun(50)) == pytest.approx(50.0)


def test_vmax_roundtrip_and_bench_values():
    # 800 rpm = 4800 deg/s at 256 usteps, 12 MHz
    v = deg_s_to_vmax(4800.0)
    assert vmax_to_deg_s(v) == pytest.approx(4800.0, rel=1e-5)
    assert v < VMAX_MAX
    # hardware cap covers the parameter range
    assert vmax_to_deg_s(VMAX_MAX) >= PARAMS[Param.MAX_SPEED].maxv


def test_amax_roundtrip_and_bench_values():
    # bring-up AMAX 5000 ~= 2300 deg/s^2
    assert amax_to_deg_s2(5000) == pytest.approx(2302, abs=1)
    assert deg_s2_to_amax(amax_to_deg_s2(5000)) == 5000
    assert amax_to_deg_s2(AMAX_MAX) >= PARAMS[Param.ACCELERATION].maxv
    # one AMAX unit is ~0.46 deg/s^2, so the 0.5 minimum is representable
    assert deg_s2_to_amax(PARAMS[Param.ACCELERATION].minv) >= 1


def _driver(flags_a=0x01, flags_b=0x00, gstat=0, cs=10):
    return DriverStatus.decode(struct.pack("<HBBBBH", 123, flags_a, flags_b, gstat, cs, 7))


def test_thermal_flags_come_from_otpw_and_ot_only():
    ok = _driver(0x01)
    assert not ok.thermal_warning and not ok.thermal_fault

    warn = _driver(0x01 | 0x02)            # otpw
    assert warn.otpw and warn.thermal_warning and not warn.thermal_fault

    fault = _driver(0x01 | 0x04)           # ot
    assert fault.over_temp_shutdown and fault.thermal_fault and not fault.thermal_warning

    for st in (ok, warn, fault):
        assert not (st.temp_120c or st.temp_143c or st.temp_150c or st.temp_157c)


def test_driver_status_tmc5160_fields():
    st = _driver(0x01, 0x40 | 0x80, gstat=0x04, cs=16)
    assert st.spi_ok and st.uart_ok
    assert st.standstill and st.stallguard_flag
    assert st.uv_cp
    assert st.cs_actual == 16
    assert st.commanded_rms_amps() == pytest.approx(commanded_rms_amps(16))


def test_sim_driver_payload_is_tmc5160_style(bus):
    st = bus.node(1).get_driver_status()
    assert st.spi_ok and st.standstill
    assert not (st.temp_120c or st.temp_143c or st.temp_150c or st.temp_157c)
    assert not st.thermal_warning and not st.thermal_fault
    assert st.cs_actual == percent_to_irun(PARAMS[Param.HOLD_CURRENT].default)
