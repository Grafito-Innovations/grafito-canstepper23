# Grafito CANStepper NEMA 23

![CANStepper NEMA 23 board](https://docs.grafito.in/model-assets/nema23-board-render.webp)

Closed-loop NEMA 23 stepper control over CAN. Each board mounts on the back of the motor and
carries an STM32H503, a TMC5160 driver with external MOSFETs (up to 3.1 A RMS from a 24–48 V
supply), an MT6701 magnetic encoder and a CAN transceiver. Boards daisy-chain on one 1 Mbit/s
bus and are driven from Python through the USB-C port of any board on the chain, or run from
a STEP/DIR controller on their own.

`grafito-canstepper23` (import `canstepper23`) is the Python host library. It speaks **GCSP v1**,
the same protocol as the NEMA 17 boards, and keeps the **same class names and method
signatures** as [`grafito-canstepper`](https://pypi.org/project/grafito-canstepper/), so scripts
port by changing the import. It is self-contained and does not depend on `grafito-canstepper`.

## Product links

- **Docs:** https://docs.grafito.in/docs/nema23
- **Test results:** https://docs.grafito.in/docs/nema23/bring-up
- **Hardware & wiring:** https://docs.grafito.in/docs/nema23/hardware
- **Specifications:** https://docs.grafito.in/docs/nema23/specifications
- **Mechanical CAD & drawings:** https://docs.grafito.in/docs/nema23/mechanical-cad
- **Python library guide:** https://docs.grafito.in/docs/nema23/python-library
- **Source:** https://github.com/Grafito-Innovations/grafito-canstepper23
- **PyPI:** [grafito-canstepper23](https://pypi.org/project/grafito-canstepper23/)

![CANStepper NEMA 23 system block diagram](https://docs.grafito.in/model-assets/nema23-block-diagram.svg)

## Highlights

- **3000 rpm closed loop** at the default 50 % current: 200-turn moves land within 0.003°.
- **Encoder-checked motion** — every board's encoder calibration table (LUT) is measured before
  shipping; open-loop moves land within about 0.4°, closed-loop moves within 0.13° and hold
  within ±0.03°.
- **Stall and lost-step detection** — the board compares the encoder with the commanded
  position and turns the driver off on a stall.
- **Two ways to run** — commanded over USB-C / CAN from this library (Mode B), or STEP/DIR pulses
  from any 3.3 V controller (Mode A), with the driver turning on by itself at power-on.
- **Limit switches and homing** — two limit inputs (3.3 V sensor and NPN), stop or stop-and-zero,
  endstop homing with back-off and timeout.
- **Safety scopes** — `node.estop()`, `group.estop()`, `bus.estop_all()`; e-stop is latched
  until re-enabled. Boards boot with the driver off.
- **Same API as NEMA 17** — `StepperNode`, `NodeGroup`, `Axis`, `IndependentDualAxis` and
  friends, with a per-node speed limit checked on the host.
- **Simulator included** — `canstepper23.sim.SimNetwork` implements the protocol in software;
  the tests and examples run without hardware.

## Install & first spin

```bash
pip install grafito-canstepper23
```

```python
from canstepper23 import CANStepperBus

with CANStepperBus.serial("/dev/ttyACM0") as bus:      # COM5 etc. on Windows
    print(bus.discover())                               # {1: '1.1'}; checks it's a NEMA 23 board
    node = bus.node(1)
    node.set_run_current(50).enable()
    node.move_to(360.0, blocking=True)
    bus.estop_all()
```

NEMA 23 boards never share a bus with NEMA 17 boards.

**Version 0.2.1, for NEMA 23 firmware 1.1** (firmware 1.0 boards work too). Guides in the repo:
[docs/](https://github.com/Grafito-Innovations/grafito-canstepper23/tree/main/docs) ·
changes: [CHANGELOG.md](https://github.com/Grafito-Innovations/grafito-canstepper23/blob/main/CHANGELOG.md)

## Install options

| Extra | Adds | Use it for |
|---|---|---|
| *(none)* | pyserial | USB-C serial link (`CANStepperBus.serial`) |
| `[can]` | python-can | USB-CAN adapters (`PythonCanTransport`) |
| `[dev]` | pytest, ruff, mypy | working on the library: `pip install -e ".[dev]"` from a clone of this repo |

Python 3.9 or newer. Check the installed version with `canstepper23.__version__`.

## Quick start

> **For NEMA 23 firmware 1.1**, which boards ship with (1.0 works too; update it for the
> encoder fix below).

1. **The board comes mounted on the motor.** Grafito fits the encoder magnet and the board before
   shipping. Don't remove the board from the motor: the encoder's alignment to the shaft magnet would
   be lost.
2. **Wire it.** Supply **24–48 V** on CN1/CN6
   (pin 1 +, pin 2 GND). USB-C does not power the board. Connect or disconnect the motor only with
   the supply off.
3. **Connect the host.** USB-C to the PC: the board appears as a USB serial port ("USB Serial Device
   (COMx)" on Windows, `/dev/ttyACM*` on Linux; no driver needed).
4. **Install the library** (`pip install grafito-canstepper23`).
5. **Run it:**

   ```python
   from canstepper23 import CANStepperBus

   with CANStepperBus.serial("COM5") as bus:          # your port
       print(bus.discover())                          # {1: '1.1'}
       node = bus.node(1)
       node.set_run_current(50).set_max_speed(360).set_acceleration(1440)
       node.enable()                                  # boards always boot disabled
       node.set_zero()
       node.move_to(90.0, blocking=True)              # quarter turn
       node.move_to(0.0, blocking=True)
       print(node.get_position(), node.get_status())
       node.disable()
   ```

Safety: keep the supply's switch within reach the first time; `bus.estop_all()` stops every node
(driver off, latched until `enable()`).

Try it without hardware, on the built-in simulator:

```python
from canstepper23 import CANStepperBus
from canstepper23.sim import SimNetwork

bus = CANStepperBus(SimNetwork([1]))
bus.enable_all()                            # NEMA 23 nodes boot disabled
bus.node(1).move_to(90.0, blocking=True)
```

More: [docs/quickstart.md](https://github.com/Grafito-Innovations/grafito-canstepper23/blob/main/docs/quickstart.md)
(step by step, finding the port, troubleshooting),
[examples/](https://github.com/Grafito-Innovations/grafito-canstepper23/tree/main/examples) (every example also runs on the simulator with `--sim`).

## Board setup

- **STEP/DIR (Mode A)** is the other supported mode: SDMODE on, and an external controller steps the
  motor through CN5. **CN5 is 3.3 V logic only**, not 5 V tolerant: use a level shifter with a 5 V
  controller, and never connect 24 V PLC outputs. In Mode A this library can't move the motor:
  the board refuses move commands (a blocking move raises `NodeFault` code 9, `Fault.STEP_DIR`), and
  `get_status().stepdir_mode` reads True. The driver must be on for pulses to move the motor:
  set it up once from the PC, then the board needs no host:

  ```python
  node.set_run_current(50)          # current, as for any mode
  node.set_enable_on_boot(True)     # driver on by itself at power-on
  node.save_config()
  ```

  In Mode A the driver stays on when a USB host disconnects (in Mode B it stops and turns off).
  E-stop and driver faults still turn it off; `enable()` turns it back on. At 256 microsteps one
  turn is 51 200 pulses.
- **SDMODE switch in Mode B** (the STM32 commands the TMC5160 over SPI). The firmware and this
  library use the TMC5160's internal ramp generator, not STEP/DIR.
- Supply 24–48 V. USB does not power the board.
- CAN: 1 Mbit/s classic CAN. Termination is the CANTER slide switch (120 Ω). Turn it on at the two
  end nodes only.

## Host link

| Transport | How | Status |
|---|---|---|
| `SerialBridgeTransport` (`CANStepperBus.serial(port)`) | The board speaks the GCSP text-line format over its USB-C port and bridges to the CAN bus | Tested on hardware with firmware 1.0 and 1.1, including a second board reached over CAN |
| `PythonCanTransport` | Any USB-CAN adapter supported by python-can | Needs the `[can]` extra |

```python
from canstepper23 import CANStepperBus
from canstepper23.transport import PythonCanTransport

bus = CANStepperBus(PythonCanTransport(interface="pcan", channel="PCAN_USBBUS1"))
```

Wire format: [docs/protocol.md](https://github.com/Grafito-Innovations/grafito-canstepper23/blob/main/docs/protocol.md).

## Test results

**Firmware 1.0 on hardware** (board mounted on its motor, 31 V, no load, over USB-C):

- USB link, STATUS and discovery, the parameter table, settings saved to flash (`save_config()`,
  survive resets), button-free firmware update over USB-C.
- Enable / disable / e-stop; moves (position, `run()`, stop, zero, direction, e-stop in motion).
- Speed: 3000 rpm closed loop at the default 50 % current (200-turn moves land within 0.003°);
  up to 3200 rpm at 65 %, 1800 rpm at 35 %.
- Lost-step and closed-loop stall detection (forced stalls fault `NO_PROGRESS`, driver off).
- Encoder LUT (peak correction about 1.5°), closed loop (moves settle within 0.13°, hold
  within ±0.03°).
- Limit switches and homing (see [Limit switches and homing](#limit-switches-and-homing)): a real
  switch on PB5 (NPN): STOP, STOP_AND_ZERO, `EndstopHit` on a blocking move, homing refused while
  the switch is held, endstop homing in both directions, homing timeout, `stop()` cancels homing.
  PB4 uses the same firmware path (tested with its polarity flipped to act as the switch).
- CAN between two boards through the USB bridge: 1 Mbit/s, 50/50 pings, no errors.
- STEP/DIR (Mode A) with 3.3 V pulses on CN5 at 30 and 120 rpm, both directions, within 0.4° of
  the pulse count; `ENABLE_ON_BOOT = 1` turns the driver on at power-on, and it stays on with USB
  unplugged.
- Full board test before shipping: 73 checks passed, 0 failed.

**Firmware 1.1 on hardware** (same setup): firmware 1.0 plus the encoder fix below.

- Encoder reads in hold, closed loop and open loop at 1200 rpm, and with the driver off: no
  read lost (firmware 1.0: 1.5–2.1 % lost in closed loop, with `ENCODER` faults).
- Closed-loop endurance at 50 % current: 46 min of 20-turn moves at 1200 rpm (1105 moves, all
  within 0.076°) and 5 min of 200-turn moves at 3000 rpm (42 moves, all within 0.053°), no fault
  and no driver over-temperature warning.
- Board test: every check passed (CAN tested separately).

Full results: https://docs.grafito.in/docs/nema23/bring-up

## Limit switches and homing

Two limit inputs, as on the NEMA 17 board's HOME input:

| Input | Connector | Polarity |
|---|---|---|
| PB4 | LS3V3 (3.3 V sensor) | `active_high` setting (default active low) |
| PB5 | NPN (sensor supplied with 12 V) | Always active low: an NPN output can only pull the line down |

Either input counts as the limit. Both have pull-ups, so an unconnected input reads high
(inactive in the default active-low setting).

```python
from canstepper23 import EndstopAction, EndstopHit, HomingFailed

node.configure_endstop(enabled=True, active_high=False, action=EndstopAction.STOP)
try:
    node.move_to(720.0, blocking=True)
except EndstopHit as e:            # the limit stopped the move
    print("limit at", e.position_deg)

node.configure_homing(current_percent=30, backoff_deg=2.0, timeout_ms=30000)
node.home(method="endstop", direction=-1, speed_deg_s=30.0)     # seek, zero, back off
node.home(method="set_zero")                                     # here is 0
```

- **`configure_endstop()`**: `action` REPORT (events only), STOP, or STOP_AND_ZERO (stop, then
  position 0 once the rotor has settled). Events ENDSTOP_HIT / ENDSTOP_RELEASED; the hit event's
  detail says what the board did (0 reported only, 1 stopped, 2 stopped and zeroed);
  `get_status().endstop_active` shows the state.
- **Blocking moves** (`move_to`, `move_by`, broadcast and coordinated moves) raise `EndstopHit`
  when the limit stops them. With REPORT they carry on.
- **`home("endstop")`** runs open loop at `speed_deg_s` in `direction` until a limit is active,
  sets 0 there, then backs off `HOMING_BACKOFF` degrees at the run current. It is refused
  (`HomingFailed`, `Fault.HOMING_SWITCH_ACTIVE`) if the limit already reads active: the axis is
  on the switch, or the polarity is wrong.
- **Failures:** a timeout (`HOMING_TIMEOUT_MS`) raises `HomingFailed` with
  `Fault.HOMING_TIMEOUT`; `stop()`, a new move or the driver going off cancel homing.
  `enable()` clears a homing fault.
- **Stopping distance:** a limit stop uses the TMC5160's fastest ramp, which still needs about
  0.6 s from 3000 rpm (about 15 turns). Approach limits slowly.

## Firmware details

The library and simulator match **firmware 1.1**:

- **Firmware 1.1 encoder fix.** At one shaft angle per turn the encoder reads exactly 0;
  firmware 1.0 took that reading for a missing encoder, so a closed-loop axis holding at that
  angle could fault `ENCODER` after 100 ms. Firmware 1.1 reads it as angle 0. Update boards on
  1.0 that run closed loop ([flashing](https://docs.grafito.in/docs/nema23/flashing)).
- **Encoder LUT and closed loop.** The API is the NEMA 17
  one: `calibrate_encoder_lut()` (one revolution each way, about 45 s, shaft free),
  `set_lut_enabled()`, `clear_encoder_lut()`, `get_lut_status()`; `set_closed_loop()`,
  `set_pid()`, `configure_closed_loop_speed()`, `set_cl_max_speed()` / `set_cl_max_accel()`,
  `get_pid_status()`, and `IndependentDualAxis.configure_closed_loop()`. The parameter IDs
  (8, 11–16, 29–31) and defaults are the NEMA 17 ones, except `CLOSED_LOOP`, which defaults to 0.
  Closed loop needs a calibrated LUT. The first move after power-on runs open loop: the firmware
  learns the motor's wiring direction from it. Until then, and whenever the LUT is off, the
  encoder is not OK or a velocity run is active, moves run open loop. After a closed-loop move
  the board holds the target on the encoder; a following error over 20° for 100 ms faults
  `NO_PROGRESS` and switches the driver off. `run()` is always open loop.
- **Encoder LUT.** Each board's table is calibrated before shipping and saved with
  `LUT_ENABLE = 1`. It removes the magnet's once-per-turn error.
- **Driver temperature.** Warnings come from `otpw` (pre-warning) and `ot` (shutdown) only.
  `temp_120c` … `temp_157c` always read False, because the TMC5160 has no such flags. Use
  `DriverStatus.thermal_warning` (= otpw) and `DriverStatus.thermal_fault` (= ot).
- **Motor current** uses the board's 75 mΩ sense resistors and the TMC5160 formula: full scale
  3.06 A rms. The `RUN_CURRENT` default is 50 % (1.5 A rms), up to 65 % (2.0 A rms).
- **Default speed limit: 18000 deg/s (3000 rpm) per node**, checked against the encoder:
  closed-loop moves at 3000 rpm (50 % run current, 31 V, no load) land within 0.003°. It caps
  both `run()` velocities and the
  `MAX_SPEED` cruise speed of position moves, set through `set_max_speed()`,
  `set_param(MAX_SPEED, …)` (by enum, number or name), `Axis.move_to(speed=…)` or
  `NodeGroup.set_param`. A value over the cap raises `LimitViolation` and nothing is sent.
  Change it with `node.set_speed_limits(min_speed, max_speed)`; call `node.set_speed_limits()`
  with no arguments to remove the cap. A `min_speed` you set applies to `MAX_SPEED` too. The
  host can't see a `MAX_SPEED` already saved in the board's flash; read it with
  `get_param(Param.MAX_SPEED)` if unsure.
- **Chopper and microsteps:** SpreadCycle (`STEALTHCHOP = 0`) at 256 microsteps; the firmware
  answers other values with `ParamRejected`. `ENABLE_ON_BOOT` defaults to 0 (boots disabled).
- **Moves on a disabled or e-stopped node** raise `NotSupported` / `EStopActive` on the
  host instead of timing out.
- **Limit inputs** raw levels: `get_status().home_raw_high` (PB4) and `limit_b_raw_high` (PB5).
- **Simulator.** Moves complete instantly, `run()` advances only when the test calls
  `SimNetwork.tick()`, there is no periodic telemetry, ENV and CAN_HEALTH are fixed values.
  Limits trigger only when a test sets `SimNode.endstop_active`; endstop homing "finds" home at
  once and ends `HOMING_BACKOFF` away from it.

## Differences from `canstepper`

| Area | canstepper (NEMA 17) | canstepper23 (NEMA 23) |
|---|---|---|
| Parameter table | ESP32/TMC2209 table | NEMA 23 table: MICROSTEPS 256, ENABLE_ON_BOOT 0, STEALTHCHOP 0, CLOSED_LOOP 0. Closed-loop, PID and LUT IDs (11–16, 29–31) as on NEMA 17. NEMA 17-only IDs 6 and 21 are reserved and answer UNKNOWN. New: `BOARD_TYPE` (64, read-only), `SGT` (65, signed), `TCOOLTHRS` (66) |
| `discover()` | PING only | Also checks `BOARD_TYPE == 23` (`verify_board=False` to skip) |
| Motion guard | Refuses only when the cache says e-stopped | Also refuses when the driver is disabled. Re-reads STATUS before refusing |
| STATUS byte 7 | ESP32 IO8 diagnostics, fw ≥ 1.5 only | Always decoded: PB4 / PB5 raw, endstop enabled, polarity |
| DRIVER telemetry | TMC2209 | Same layout; TMC5160 meaning (see firmware details); new `stallguard_flag` |
| Speed policy | `SpeedLimits` empty by default; checked in `run()` only | Each node starts with `max_speed = 18000` deg/s (3000 rpm, encoder-verified); checked in `run()` and for `MAX_SPEED` |
| Current helpers | `tmc2209` module (100 mΩ + 20 mΩ). `commanded_rms_amps` / `full_scale_rms_amps` take `vfsense_v`, `r_internal_ohm` | `tmc5160` module (75 mΩ), plus VMAX/AMAX unit conversions. Same function names, but they take `vfs_v`, `globalscaler`. Code passing `vfsense_v=` / `r_internal_ohm=` needs updating |

### Constructor differences

Method signatures match `canstepper` 0.2.1, and the current 0.2.3, except `CANStepperBus.discover()`, which adds
`verify_board=True` as its last keyword. The only module-level functions that differ are the
current helpers (see the table above). The four constructors that differ (or used to) are:

| Class | Difference | Positional compatibility |
|---|---|---|
| `SpeedLimits` | None: `(min_speed=None, max_speed=None)`, as in canstepper. The 18000 deg/s default is applied by `StepperNode.__init__` (`SpeedLimits(max_speed=18000.0)`), not by the dataclass. Behaviour differs: limits now also apply to `MAX_SPEED` | Identical |
| `NodeStatus` | Adds `limit_b_raw_high` (PB5 limit input) as the **last** field | Identical for every existing field |
| `DriverStatus` | Adds `stallguard_flag` (DRV_STATUS bit 24) as the **last** field | Identical for every existing field |
| `NodeState` | Removes `follow` (and `ota`, which 0.2.1 had) | Fields up to `pid` keep their positions; from `can_health` to `lut` they shift by one place. Use keywords, as the library itself does (`NodeState(node_id)`) |

## Repository layout

| Path | What |
|---|---|
| `canstepper23/` | The library (the only folder in the pip package) |
| `tests/` | Unit tests; run against the simulator, no hardware needed |
| `examples/` | Example scripts; each runs on a board or, with `--sim`, on the simulator |
| `docs/` | Quick start and protocol reference |

## Tests

```bash
pip install -e ".[dev]"
python -m pytest
```

The tests run against the simulator and need no hardware.

## License

Apache-2.0. See [LICENSE](https://github.com/Grafito-Innovations/grafito-canstepper23/blob/main/LICENSE).
