# Quick start: NEMA 23 CANStepper from Python

From unboxing to a first move, then the usual problems. The library is `grafito-canstepper23`;
you import it as `canstepper23`.

> **For NEMA 23 GCSP firmware 1.1**, which boards ship with. `bus.discover()` shows the
> version (`{1: '1.1'}`). Boards on 1.0 work too; update them if they run closed loop (see
> troubleshooting).

## 1. Before you start

- **The board comes mounted on the motor.** The encoder magnet and the board are fitted before
  shipping. Don't remove the board from the motor: the encoder's alignment to the shaft magnet
  would be lost.
- **Supply 24–48 V** on CN1/CN6, pin 1 +, pin 2 GND. USB-C does not power the board. Connect or disconnect the motor only with the supply off.
- **SDMODE switch in Mode B** (the STM32 commands the TMC5160 over SPI).
- **Shaft free** for the first run: no load, nothing that can jam. Keep the supply's switch within
  reach.

## 2. Install

Python 3.9 or newer.

```bash
pip install grafito-canstepper23
```

Check it:

```bash
python -c "import canstepper23; print(canstepper23.__version__)"
```

Already installed? Update to the latest release with `pip install -U grafito-canstepper23`.

## 3. Find the port

Power the board first, then connect USB-C. It appears as a USB serial port; no driver is needed.

- **Windows:** Device Manager → Ports (COM & LPT) → "USB Serial Device (COMx)".
- **Linux:** `/dev/ttyACM0` (or the next number). If you get "permission denied", add yourself
  to the `dialout` group (`sudo usermod -aG dialout $USER`) and log in again.
- **Any system:** `python -m serial.tools.list_ports -v` lists every serial port. The board's
  USB ID is `0483:5740`.

## 4. First move

```python
from canstepper23 import CANStepperBus

with CANStepperBus.serial("COM5") as bus:          # your port
    print(bus.discover())                          # {1: '1.1'}; also checks it's a NEMA 23 board
    node = bus.node(1)
    node.set_run_current(30).set_max_speed(360).set_acceleration(1440)
    node.enable()                                  # boards boot disabled (ENABLE_ON_BOOT 0)
    node.set_zero()
    node.move_to(90.0, blocking=True)              # quarter turn
    node.move_to(0.0, blocking=True)
    print(node.get_position(), node.get_status())
    node.disable()
```

`bus.estop_all()` stops every node at once: the driver turns off and stays off until `enable()`.

Positions are in degrees of the motor shaft, speeds in deg/s (360 deg/s = 60 rpm), accelerations
in deg/s². `get_position()` reads the encoder.

## 5. Without hardware

The simulator behaves like a board (moves complete instantly):

```python
from canstepper23 import CANStepperBus
from canstepper23.sim import SimNetwork

bus = CANStepperBus(SimNetwork([1]))
bus.enable_all()
bus.node(1).move_to(90.0, blocking=True)
print(bus.node(1).get_position())                  # 90.0
```

Every script in [examples/](../examples/) runs on the simulator with `--sim`, for example
`python examples/spin_one_motor.py --sim`.

## 6. Settings

Parameters are set with the `set_*` methods (or `set_param(Param.X, value)`) and take effect at
once, in RAM. `node.save_config()` stores them in the board's flash so they survive a power cycle;
`node.load_defaults()` restores the factory values (the node keeps its ID). The motor must be
stopped while saving.

The library also caps speed on the host: each node starts with a limit of **18000 deg/s
(3000 rpm)**, the speed checked against the encoder at the default 50 % run current. A higher
`run()` speed or `MAX_SPEED`
raises `LimitViolation` and nothing is sent. Change it with `node.set_speed_limits(min_speed,
max_speed)`, or remove it with `node.set_speed_limits()`.

## 7. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| No COM port appears | The board has no supply: USB-C alone doesn't power it. Supply on, then replug USB-C. Try another cable (some are charge-only) |
| `could not open port` / access denied | Another program has the port open (a serial monitor, another script). Close it. On Linux, see the `dialout` note above |
| `discover()` returns `{}` | Wrong port, or the board is still starting: wait a second and retry |
| `BoardMismatch` | The node isn't a NEMA 23 board (or its firmware doesn't report `BOARD_TYPE`). NEMA 17 boards use `grafito-canstepper` |
| `NotSupported` on a move | The driver is disabled: call `node.enable()` first (boards boot disabled unless `ENABLE_ON_BOOT` is 1). Or the SDMODE switch is on (Mode A, STEP/DIR): the board takes its steps from CN5 and refuses moves over USB or CAN; `node.get_status().stepdir_mode` is True. Turn the switch off (Mode B) with the supply off |
| `EStopActive` on a move | The node is e-stopped: `node.enable()` clears the latch |
| `ParamRejected` | The firmware refused the value: out of range (run current goes up to 65 %; `MICROSTEPS` is 256 and `STEALTHCHOP` 0) |
| `LimitViolation` | The host's speed limit (18000 deg/s by default) refused the speed. Nothing was sent |
| `NodeFault` with fault `ENCODER` in closed loop, board on firmware 1.0 | Firmware 1.0 can lose the encoder when the shaft holds at its zero angle. Update the board to firmware 1.1 |
| `NodeFault` during a move | The board reported a fault (the exception's `fault_code`). Check `node.get_status()` and `node.get_driver_status()`: shorts or open load point at the motor cable |
| The motor hums but doesn't turn | Run current too low for the load, or acceleration too high. Raise the current a little, lower the acceleration |
| A move ends a few degrees off | The encoder calibration table (LUT) is off or missing. Check `node.get_lut_status()`; to measure it again (shaft free, about 50 s), run `node.calibrate_encoder_lut()` then `node.save_config()` |

## Next

- [README](../README.md): test results, firmware details, differences from the NEMA 17
  library.
- [protocol.md](protocol.md): the GCSP v1 wire format, for writing your own host.
- Board documentation: https://docs.grafito.in/docs/nema23
