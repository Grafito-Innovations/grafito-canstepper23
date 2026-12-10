# Changelog

All notable changes to `grafito-canstepper23` are recorded here.
For the differences from the NEMA 17 library, see the
[README](README.md#differences-from-canstepper).

## 0.2.1 — 2026-12-10

For CANStepper NEMA 23 firmware 1.1 (GCSP v1, unchanged). The API is the same as 0.2.0.

- **Firmware 1.1** fixes the encoder reading at one shaft angle per turn: firmware 1.0 took the
  encoder's zero reading for a missing encoder, so a closed-loop axis holding there could fault
  `ENCODER`. Tested on hardware: no encoder read lost in hold, closed loop or open loop; 46 min of
  closed-loop moves at 1200 rpm and 5 min at 3000 rpm without a fault. Boards on firmware 1.0
  work with this release; update them if they run closed loop.
- **Simulator** reports firmware 1.1.
- **Docs** updated for firmware 1.1, with a troubleshooting entry for the 1.0 encoder fault.

## 0.2.0 — 2026-12-08

First release, for CANStepper NEMA 23 firmware 1.0 (GCSP v1). Tested on hardware: 73 checks
passed, 0 failed, including CAN to a second board and STEP/DIR from an external controller.
Full results: https://docs.grafito.in/docs/nema23/bring-up

### Highlights
- **Same API as the NEMA 17 library** (`grafito-canstepper`): `CANStepperBus`, `StepperNode`,
  `NodeGroup`, `Axis`, `IndependentDualAxis`. `discover()` also checks that every node is a
  NEMA 23 board (`BOARD_TYPE` = 23).
- **Host links:** USB-C serial bridge (`CANStepperBus.serial`), which also reaches the other
  boards on the CAN bus, and USB-CAN adapters through python-can (`[can]` extra).
- **Closed loop to 3000 rpm** at the default 50 % run current: `set_closed_loop()`, `set_pid()`,
  `configure_closed_loop_speed()`, `set_cl_max_speed()` / `set_cl_max_accel()`,
  `get_pid_status()`. 200-turn moves land within 0.003°.
- **Encoder LUT:** `calibrate_encoder_lut()`, `set_lut_enabled()`, `clear_encoder_lut()`,
  `get_lut_status()`. Open-loop moves land within about 0.4°, closed-loop moves within 0.13°.
- **Limit switches and homing:** `configure_endstop()` with REPORT, STOP or STOP_AND_ZERO;
  ENDSTOP_HIT / ENDSTOP_RELEASED events; blocking moves stopped by a limit raise `EndstopHit`;
  `home("endstop")` with back-off and timeout, and `home("set_zero")`.
- **STEP/DIR (Mode A):** `set_enable_on_boot(True)` turns the driver on at power-on, so the board
  runs from a STEP/DIR controller without a host. `get_status().stepdir_mode` reports the SDMODE
  switch; moves over USB or CAN raise `NotSupported` in that mode.
- **Faults:** `Fault` covers the NEMA 23 board's codes, including DRIVER_UV, DRIVER_SPI,
  SUPPLY_V, STEP_DIR and HOMING_SWITCH_ACTIVE; a blocking move raises `NodeFault` with the code.
- **Defaults:** run current 50 % (1.5 A rms, up to 65 %), `MAX_SPEED` and `CL_MAX_SPEED` 18000
  deg/s (3000 rpm), acceleration 1440 deg/s², and a per-node host-side speed limit of 18000
  deg/s (`set_speed_limits()`).
- **TMC5160 helpers** (`canstepper23.tmc5160`): current and VMAX/AMAX unit conversions.
- **Simulator** (`canstepper23.sim.SimNetwork`): the whole protocol in software, including
  closed loop, LUT, limit switches, homing and the SDMODE switch. The tests and every example
  (`--sim`) run without hardware.
- **Docs:** [docs/quickstart.md](docs/quickstart.md) and [docs/protocol.md](docs/protocol.md).
