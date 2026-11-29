# ADXL345 Probe: tap-detection X/Y homing for current Klipper

This is a fork of [LynxCrew/adxl345-probe](https://github.com/LynxCrew/adxl345-probe),
which added X/Y homing to the original
[ADXL345 Probe by jniebuhr](https://github.com/jniebuhr/adxl345-probe). Full
credit goes to both projects, and the original license still applies.

[![CC BY-NC-SA 4.0][cc-by-nc-sa-shield]][cc-by-nc-sa]

**This project is in a beta state. Use it at your own risk.** A wrong
threshold or a broken trigger path drives the gantry into the frame at full
motor current. Follow [TESTING.md](TESTING.md) before relying on it.

The ADXL345 has a tap-detection feature. With the right tuning, the bump of
the toolhead reaching the end of an axis is a "tap", and the chip's
interrupt pin can act as a Klipper endstop. That gives sensorless X/Y
homing that doesn't depend on TMC StallGuard. Optionally, the same chip can
work as a nozzle-contact Z probe.

## Why this fork

The LynxCrew plugin no longer works on current Klipper. Its last
single-file version (`8b5cbf5`) fails `G28 X` with `KeyError: 'x'`, and
master is an unfinished refactor that doesn't load. This fork starts from
`8b5cbf5` and fixes it for Klipper v0.14.0 and newer. See
[CHANGELOG.md](CHANGELOG.md) for each fix. In short:

- Each axis has its own endstop object, so only the axis being homed reacts,
  with its own `tap_thresh_*` and `tap_dur_*`.
- `enable_probe: False` is a clean X/Y-only setup. No Z steppers are put on
  the trigger pin and `z_offset` isn't required, so it runs alongside an
  eddy-current Z probe (Cartographer, Beacon, BTT Eddy and others).
- Z probing (`enable_probe: True`) uses Klipper's current probe API.
- `SET_ACCEL_PROBE AXIS=X|Y|Z` tunes a single axis live.
- `ADXL_TAP_TEST` checks the wiring and thresholds without moving anything.
- `ADXL_TAP_CALIBRATE` measures travel vibration and the end-stop hit from
  several start points along the axis, and recommends `tap_axes`,
  `tap_thresh` and `tap_dur`.
- `ADXL_MEASURE_TRAVEL` homes an axis, drives to its far end with tap
  detection armed, and reports how far the axis really travels.
- The installer fails loudly when something goes wrong, keeps Klipper's git
  status clean for Moonraker, and won't restart Klipper during a print.
- A batch-mode test suite runs the plugin against a real Klipper checkout,
  with no printer attached.

Tested against Klipper `7558e8c2` (v0.14.0-1) and Moonraker v0.11.0.

## Installation

```bash
cd ~
git clone https://github.com/Aleblazer/adxl345-probe.git
cd adxl345-probe
git checkout klipper-mainline
./install.sh
```

The installer:

1. links `adxl345_probe.py` into `~/klipper/klippy/extras/`,
2. removes leftover links from LynxCrew's master installer,
3. adds the link to Klipper's `.git/info/exclude`, so Moonraker doesn't flag
   Klipper as dirty,
4. restarts Klipper, unless Moonraker reports a print in progress.

Options: `-k DIR` (Klipper checkout), `-s NAME` (service name, for
multi-instance hosts), `--no-restart`, and `--uninstall`.

Klipper itself still adds `-dirty` to its version and lists
`klippy/extras/adxl345_probe.py` under "Untracked files" in `klippy.log`.
That is deliberate: Klipper flags every third-party module this way, even
ones excluded from git, so support logs show them. It doesn't affect
Moonraker updates. The exclude entry is what Moonraker checks.

### Moonraker updates

Add this to `moonraker.conf` (the installer prints it too):

```ini
[update_manager adxl345_probe]
type: git_repo
path: ~/adxl345-probe
origin: https://github.com/Aleblazer/adxl345-probe.git
primary_branch: klipper-mainline
is_system_service: False
managed_services: klipper
```

`is_system_service: False` matters. Without it, Moonraker looks for an
`adxl345_probe` systemd service and shows a warning.

### After updating the code

New plugin code only loads when the Klipper *service* restarts:
`sudo systemctl restart klipper`, or Mainsail's service restart for
Klipper. The `RESTART` and `FIRMWARE_RESTART` commands re-read
`printer.cfg` but keep the already-loaded Python module, so after a
`git pull` they keep running the old code. Moonraker's update manager
restarts the service for you (`managed_services: klipper`). For config
changes alone, `RESTART` is enough.

## Wiring

The ADXL345's INT1 or INT2 pin must be wired to an MCU pin. On a toolboard
the manufacturer usually does this for you:

| Board | int_pin | probe_pin |
| --- | --- | --- |
| LDO Nitehawk36 (V1.2) | int1 | gpio21 |
| Mellow Fly SB2040 (v1/v2) | int1 | gpio21 |
| Mellow Fly SHT36 v2 | int1 | PA10 |
| BTT EBB36 | int1/int2 | needs soldering |

`probe_pin` is the MCU pin and `int_pin` is the ADXL pin it is connected
to. If they don't match, the chip detects taps but the endstop never
triggers. `ADXL_TAP_TEST` catches this before anything moves.

The trigger pin can be on a different MCU from the X/Y steppers, for
example on a USB or CAN toolboard while the motors are on the mainboard.
Klipper handles this with multi-MCU homing, at the cost of a few
milliseconds of extra stopping latency.

## Configuration

`[adxl345_probe]` needs an `[adxl345]` section, which can come before or
after it.

```ini
[adxl345_probe]
probe_pin: nitehawk:gpio21
#   MCU pin wired to the ADXL345 interrupt pin. Required.
int_pin: int1
#   Which ADXL345 pin that is: int1 or int2. Prefix with ! to make the
#   interrupt active-low. Required.
#chip: adxl345
#   The accelerometer section to use.
#enable_x_homing: False
#enable_y_homing: False
#   Register adxl_probe_x:virtual_endstop / adxl_probe_y:virtual_endstop.
#enable_probe: True
#   Register as the printer's Z probe (probe:z_virtual_endstop, PROBE,
#   bed meshing, ...). Set to False when another probe owns Z.
#tap_thresh: 5000
#   Default tap threshold in mm/s^2, 612.9 to 100000. Converted to the
#   chip's 62.5 mg steps.
#tap_dur: 0.01
#   Default tap duration in seconds, up to 0.1. A tap must stay above
#   the threshold for less than this.
#tap_thresh_x:
#tap_thresh_y:
#tap_thresh_z:
#tap_dur_x:
#tap_dur_y:
#tap_dur_z:
#   Per-axis values. They default to tap_thresh / tap_dur.
#tap_axes: auto
#tap_axes_x:
#tap_axes_y:
#tap_axes_z:
#   Which of the ADXL345's own axes (x, y, z as printed on the chip, not
#   the printer's axes, and independent of axes_map) take part in tap
#   detection, e.g. "y,z". The chip compares each axis's raw reading,
#   gravity included, with tap_thresh, so the axis pointing up already
#   reads about 9800 mm/s^2 at rest. "auto" (the default) finds that
#   axis at startup and leaves it out for X and Y homing; Z probing uses
#   all three. The per-axis options default to tap_axes.
#activate_gcode:
#deactivate_gcode:
#   G-code run once before and once after every homing or probing move,
#   e.g. to lower acceleration or motor current while homing.
#activate_gcode_x:
#deactivate_gcode_x:
#   (and _y, _z) Per-axis overrides of the two templates above.
#stepper_enable_dwell_time: 0.1
#   Seconds to wait after enabling the motors before arming, so the jolt
#   of enabling them isn't detected as a tap. Only used when a motor was
#   actually off.
#disable_fans:
#   Comma-separated [heater_fan]/[controller_fan] names to stop during
#   homing and probing, e.g. "heater_fan hotend_fan". They react within
#   about a second.
#log_homing_data: False
#   Write the accelerometer data of each homing move to
#   /tmp/adxl_homing-<axis>-<time>.csv.
#debug: False
#   Echo the values written to the chip on every move to the console.
#   They are always written to klippy.log.
```

These options apply only with `enable_probe: True`. They are Klipper's
standard probe options:

```ini
z_offset: 0
#   Required for Z probing.
#speed: 5
#lift_speed:
#samples: 1
#sample_retract_dist: 2
#samples_result: average
#samples_tolerance: 0.1
#samples_tolerance_retries: 0
#x_offset: 0
#y_offset: 0
```

### Stepper sections

```ini
[stepper_x]
endstop_pin: adxl_probe_x:virtual_endstop
position_endstop: 0        # still required for X and Y
homing_retract_dist: 0     # one tap per G28 (see below)

[stepper_y]
endstop_pin: adxl_probe_y:virtual_endstop
position_endstop: 300
homing_retract_dist: 0
```

Unlike the old README said, X and Y still need `position_endstop`. Only
`probe:z_virtual_endstop` takes its position from the probe.

With `homing_retract_dist` above 0, Klipper homes twice: one move at
`homing_speed`, then a second at `second_homing_speed`. Each move is a
separate tap, so both speeds must trigger reliably. Start with 0.

## Example: Nitehawk36 V1.2, CoreXY, Cartographer for Z

This is the setup the fork was made for: a ZeroG Mercury 1.1 (CoreXY), an
LDO Nitehawk36 V1.2 USB toolboard with its onboard ADXL345 (software SPI,
INT1 wired to gpio21), and a Cartographer V3 as the Z probe.

```ini
[adxl345]
cs_pin: nitehawk:gpio27
spi_software_sclk_pin: nitehawk:gpio18
spi_software_mosi_pin: nitehawk:gpio20
spi_software_miso_pin: nitehawk:gpio19

[adxl345_probe]
probe_pin: nitehawk:gpio21
int_pin: int1
enable_probe: False          # the Cartographer owns Z
enable_x_homing: True
enable_y_homing: True
tap_thresh_x: 12000          # tune per axis, see TESTING.md
tap_thresh_y: 12000
tap_dur: 0.01
activate_gcode: _ADXL_HOME_START
deactivate_gcode: _ADXL_HOME_END

[gcode_macro _ADXL_HOME_START]
gcode:
    SET_VELOCITY_LIMIT ACCEL=1500

[gcode_macro _ADXL_HOME_END]
gcode:
    SET_VELOCITY_LIMIT ACCEL={printer.configfile.settings.printer.max_accel}

[stepper_x]
endstop_pin: adxl_probe_x:virtual_endstop
homing_retract_dist: 0
# position_endstop, position_max, homing_speed as for your machine

[stepper_y]
endstop_pin: adxl_probe_y:virtual_endstop
homing_retract_dist: 0

[stepper_z]
endstop_pin: probe:z_virtual_endstop   # provided by [cartographer]
```

On a Nitehawk36 INT2 isn't connected, so `int_pin` must be `int1`. Back off
after each axis in your `[homing_override]` (for example 10 mm away from the
end stop) so the next axis doesn't start against the frame.

## Commands

`SET_ACCEL_PROBE [AXIS=X|Y|Z] [TAP_THRESH=<mm/s^2>] [TAP_DUR=<s>]
[TAP_AXES=auto|x,y,z]` changes the tap settings live, without a restart. With `AXIS`, it changes that axis
only. Without `AXIS`, it changes every enabled axis and the defaults. With
no values, it prints the current settings. Changes take effect from the
next homing or probing move and are lost on restart, so copy them into
`printer.cfg`.

`ADXL_TAP_TEST AXIS=X|Y|Z [DURATION=10]` arms tap detection with that
axis's settings and reports each tap for `DURATION` seconds. It also
prints the chip's resting reading on each axis and which axis gravity is
on. Nothing moves.
Tap the toolhead by hand to check the threshold, and to confirm that the
probe pin sees what the chip detects.

`ADXL_TAP_CALIBRATE AXIS=X|Y [SPEED=] [TRAVEL=] [DISTANCE=]
[OVERSHOOT=1] [COUNT=]` finds tap settings for X or Y homing by measuring.
**It moves the printer.**

1. It turns the motors off and asks you to push the toolhead by hand
   against the end that axis homes to. It lists the moves it will make.
2. Run `ACCEPT` (or `ABORT`). It then drives the toolhead out and back
   into the end at `SPEED`, once from each start point, recording the
   accelerometer. The homing acceleration from `activate_gcode` is used,
   as in a real homing move. Each run pushes `OVERSHOOT` mm past where you
   left the toolhead, so it's sure to touch.
3. It finds, for each choice of `tap_axes` and `tap_dur`, the range of
   `tap_thresh` that ignores the travel and catches every hit, in every
   run. It recommends the widest, applies it until the next restart, and
   prints the lines to copy into `printer.cfg`, plus each run's travel
   peak and hit. The motors are turned off again at the end, so home
   before printing.

Everything is sized from your printer's config, so the defaults suit any
machine:

| Parameter | Default | Notes |
| --- | --- | --- |
| `SPEED` | the axis's `homing_speed` | Up to `max_velocity`. Calibrate at the speed you home at. |
| `TRAVEL` | the distance from `position_endstop` to the far limit (`position_min`/`position_max`) | Lower it if the toolhead can't really go that far. |
| `DISTANCE` | runs start at 10, 30, 50, 70 and 90% of `TRAVEL` | Give a single distance to test only that start point. |
| `OVERSHOOT` | 1 mm | 0.2 to 3. |
| `COUNT` | 1 pass over the start points (3 with `DISTANCE`) | |

Several start points matter. The biggest travel vibration is usually the
jolt as the toolhead reaches full speed, and its size depends on where on
the axis that happens. One start point can under-read it by half.

Start points too close to reach `SPEED` at the homing acceleration move
out to the closest one that does. The recording is saved to
`/tmp/adxl_calibrate-<axis>-<time>.csv`, which `scripts/simulate_tap.py`
can replay.

The toolhead's resting position is only known to within about 0.4 mm:
turning the motors on lets each one snap to its nearest full step. The
analysis allows 0.5 mm either side of the end. To push less hard on a
miss, lower the motor current in `activate_gcode` (with
`SET_TMC_CURRENT`); homing then uses it too.

`ADXL_MEASURE_TRAVEL AXIS=X|Y [SPEED=] [COUNT=1]` measures how far an
axis really travels. **It moves the printer.** It runs `G28` for the axis
(so your `homing_override`, if any, is used), then drives toward the
opposite end at `SPEED` (default: the axis's `homing_speed`) with tap
detection armed, the same way a homing move is, and stops at the hit. It
backs 10 mm away and reports where the far end is, how much less than
`position_min`/`position_max` allows that is, and a limit to set 2 mm
inside the hit. The trigger lands a few milliseconds after first contact,
and the same happens when homing, so at typical homing speeds the
measured travel can read up to about 1 mm long; the 2 mm covers that.
`COUNT` (up to 5) repeats the measurement and reports how closely the
runs agree.

The far move never goes past the configured limit. If nothing is hit
before it, the axis is reported as travelling at least that far; to
measure further, raise the limit for the test. If the far end is a softer
stop than the homing end and the hit doesn't reach `tap_thresh`, the
toolhead pushes into it until the configured limit, as a missed home
would, so keep a hand on the emergency stop the first time.

`printer["adxl345_probe"]` reports `tap_thresh`, `tap_dur` and
`gravity_axis`, plus `x`/`y`/`z` sub-objects for the enabled axes (with
`tap_thresh`, `tap_dur` and the `tap_axes` in use), e.g.
`printer.adxl345_probe.x.tap_thresh`.

## Troubleshooting

| Message | Meaning |
| --- | --- |
| `ADXL345 tap triggered before move, it may be set too sensitive.` | The chip kept reporting taps while armed and still. Raise that axis's threshold. Nothing moved, and `deactivate_gcode` has run. |
| The axis stops partway, with no error | A false trigger. Klipper now thinks the axis is homed where it stopped, so run `M84` before any other move. Then raise that axis's threshold, and check that `adxl345_probe: arming` in `klippy.log` doesn't list the gravity axis in `tap_axes`. |
| `WARNING: X homing uses chip axis x, which reads ... at rest` | `tap_axes_x` includes the axis gravity is on, so vibration on top of gravity can trigger it during travel. Use `tap_axes_x: auto`. |
| `No trigger on stepper_x after full movement` | The tap wasn't detected and the axis hit the end of travel. Lower the threshold, or raise `tap_dur`. |
| `ADXL345 tap triggered after move` | Taps kept arriving after the move ended. Usually ringing from a hard hit, so lower `homing_speed`. |
| `ADXL_TAP_CALIBRATE`: `No end-stop hit stood out from the travel vibration` | The toolhead never clearly hit the end. Push it firmly against the end before `ACCEPT`, or raise `OVERSHOOT`. Nothing was changed. |
| `ADXL_TAP_CALIBRATE`: `No threshold catches the hit without also firing during travel` | At this speed the travel vibration is as strong as the hit. Try a lower `SPEED` or homing acceleration, or stiffen the toolboard mount. |
| `invalid ADXL345 id` at startup | SPI wiring or `[adxl345]` pins are wrong. |
| `adxl345_probe needs Klipper v0.14.0 or newer` | Update Klipper. |

The values written on every move are in `klippy.log`. Search for
`adxl345_probe: arming`.

## Development

The tests run the plugin inside a real Klipper `klippy/` in batch mode,
against two simulated MCUs and a fake ADXL345 register file. They need
Klipper's Python requirements and `gcc` (to build the host-simulator MCU
dictionary once):

```bash
~/klippy-env/bin/python tests/run_tests.py --klipper ~/klipper --python ~/klippy-env/bin/python
```

The runner works on a temporary copy of `klippy/`, so the Klipper checkout
isn't modified.

## License

This work is licensed under a
[Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License][cc-by-nc-sa].
That suits a personal printer. Check the NonCommercial terms before using
it on machines used for commercial work.

[![CC BY-NC-SA 4.0][cc-by-nc-sa-image]][cc-by-nc-sa]

[cc-by-nc-sa]: http://creativecommons.org/licenses/by-nc-sa/4.0/
[cc-by-nc-sa-image]: https://licensebuttons.net/l/by-nc-sa/4.0/88x31.png
[cc-by-nc-sa-shield]: https://img.shields.io/badge/License-CC%20BY--NC--SA%204.0-lightgrey.svg?style=for-the-badge
