# ADXL345 Probe: tap-detection X/Y homing for current Klipper

> **⚠️ BETA: this plugin is still in beta and may cause damage to your
> printer if not used carefully. It has only been tested on the LDO
> Nitehawk36 toolhead.**

What can go wrong, and why it matters:

- **A missed hit** (threshold too high, or a broken trigger path) drives the
  gantry into the frame at full motor current until Klipper gives up.
- **A false trigger** (threshold too low) stops the axis early, and Klipper
  treats that spot as home, **without any error**. Every later move is then
  offset, and can drive the toolhead into the frame or the bed.
- Thresholds depend on speed, acceleration, the toolboard and how it's
  mounted. Values from another printer, or from this README, are not safe
  to copy. Measure your own with `ADXL_TAP_CALIBRATE` and work through
  [TESTING.md](TESTING.md) before relying on it, with a hand on the
  emergency stop.

[![CC BY-NC-SA 4.0][cc-by-nc-sa-shield]][cc-by-nc-sa]

## Contents

- [How it works](#how-it-works)
- [Tested hardware](#tested-hardware)
- [Why this fork](#why-this-fork)
- [Installation](#installation)
- [Wiring](#wiring)
- [Configuration](#configuration)
- [Homing override](#homing-override)
- [Setting it up](#setting-it-up)
- [Commands](#commands)
- [Example: Nitehawk36, CoreXY, Cartographer for Z](#example-nitehawk36-corexy-cartographer-for-z)
- [Known limitations](#known-limitations)
- [Troubleshooting](#troubleshooting)
- [Helper scripts](#helper-scripts)
- [Development](#development)
- [Credits and license](#credits-and-license)

## How it works

The ADXL345 accelerometer has a built-in tap detector. When the toolhead
reaches the end of an axis and hits the frame, the jolt is a "tap". The
chip raises its interrupt pin, and this plugin turns that pin into a
Klipper endstop. That gives sensorless X/Y homing that doesn't depend on
TMC StallGuard. Optionally, the same chip can act as a nozzle-contact Z
probe.

The chip counts a tap when one of its axes rises above `tap_thresh` and
falls back below it within `tap_dur`. It compares raw readings, gravity
included, so the axis pointing up already reads about 9800 mm/s² at rest.
The plugin finds that axis at startup and leaves it out of X/Y homing.

A good threshold sits between two numbers: the vibration of the toolhead
travelling at homing speed, and the hit at the end. The biggest travel
vibration is usually the jolt as the toolhead reaches full speed.
`ADXL_TAP_CALIBRATE` measures both and picks the threshold.

## Tested hardware

| | |
| --- | --- |
| Toolboard | LDO Nitehawk36 V1.2 (onboard ADXL345, software SPI, INT1 on gpio21) |
| Printer | ZeroG Mercury 1.1, CoreXY |
| Z probe | Cartographer (`enable_probe: False`; this plugin does X/Y only) |
| Klipper | `7558e8c2` (v0.14.0-1) |
| Homing speeds tried | 100, 150 and 250 mm/s, at a homing acceleration of 1500 mm/s² |

**Not tested on hardware:**

- any other toolboard, including those in the [wiring](#wiring) table;
- Z probing (`enable_probe: True`);
- a second, slower homing touch (`homing_retract_dist` above 0);
- kinematics other than CoreXY.

These are covered by the batch-mode test suite only. If you try one, keep
a hand on the emergency stop, and please report what you find.

## Why this fork

This is a fork of [LynxCrew/adxl345-probe](https://github.com/LynxCrew/adxl345-probe),
which added X/Y homing to the original
[ADXL345 Probe by jniebuhr](https://github.com/jniebuhr/adxl345-probe).
LynxCrew's plugin no longer works on current Klipper. Its last single-file
version (`8b5cbf5`) fails `G28 X` with `KeyError: 'x'`, and master is an
unfinished refactor that doesn't load. This fork starts from `8b5cbf5` and
fixes it for Klipper v0.14.0 and newer. See [CHANGELOG.md](CHANGELOG.md)
for each fix. In short:

- Each axis has its own endstop, so only the axis being homed reacts, with
  its own `tap_thresh_*`, `tap_dur_*` and `tap_axes_*`.
- The gravity axis is left out of X/Y tap detection automatically, which
  stops the early stops caused by vertical shake.
- `enable_probe: False` is a clean X/Y-only setup that runs alongside an
  eddy-current Z probe (Cartographer, Beacon, BTT Eddy and others).
- New commands: `ADXL_TAP_TEST` (no motion), `ADXL_TAP_CALIBRATE`
  (measures and recommends settings), `ADXL_MEASURE_TRAVEL` (finds the
  real length of an axis) and per-axis `SET_ACCEL_PROBE`.
- The installer fails loudly, keeps Klipper's git status clean for
  Moonraker, and won't restart Klipper during a print.
- A batch-mode test suite runs the plugin against a real Klipper checkout,
  with no printer attached.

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

| Board | int_pin | probe_pin | Tested |
| --- | --- | --- | --- |
| LDO Nitehawk36 (V1.2) | int1 | gpio21 | **Yes** |
| Mellow Fly SB2040 (v1/v2) | int1 | gpio21 | No |
| Mellow Fly SHT36 v2 | int1 | PA10 | No |
| BTT EBB36 | int1/int2 | needs soldering | No |

The untested rows come from the upstream projects' documentation. Check
them against your board's schematic.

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
#   chip's 62.5 mg steps (612.9 mm/s^2 each).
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
#   detection, e.g. "y,z". "auto" (the default) finds the axis gravity
#   is on at startup and leaves it out for X and Y homing; Z probing
#   uses all three. The per-axis options default to tap_axes.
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
#   /tmp/adxl_homing-<axis>-<time>.csv. Useful while tuning.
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
homing_speed: 100          # calibrate at this speed
homing_retract_dist: 0     # one tap per G28 (see below)

[stepper_y]
endstop_pin: adxl_probe_y:virtual_endstop
position_endstop: 300
homing_speed: 100
homing_retract_dist: 0
```

X and Y still need `position_endstop`, unlike the old README said. Only
`probe:z_virtual_endstop` takes its position from the probe.

With `homing_retract_dist` above 0, Klipper homes twice: once at
`homing_speed`, then again at `second_homing_speed`. Each is a separate
tap, and the slower hit is weaker, so one threshold has to work at both
speeds. That is untested; start with 0.

### Homing acceleration

Lower the acceleration for homing moves in `activate_gcode`. The jolt as
the toolhead reaches full speed is usually the biggest travel vibration,
and it grows with acceleration:

```ini
[gcode_macro _ADXL_HOME_START]
gcode:
    SET_VELOCITY_LIMIT ACCEL=1500

[gcode_macro _ADXL_HOME_END]
gcode:
    SET_VELOCITY_LIMIT ACCEL={printer.configfile.settings.printer.max_accel}
```

```ini
[adxl345_probe]
activate_gcode: _ADXL_HOME_START
deactivate_gcode: _ADXL_HOME_END
```

At 1500 mm/s², the toolhead needs `homing_speed² / 3000` mm to reach full
speed: 3.3 mm at 100 mm/s, 7.5 mm at 150 and 21 mm at 250.

## Homing override

A tap needs a hit. If the toolhead starts **against the end it homes to**
(pushed there by hand, or parked there), it has nothing to hit: the motors
just push, and the axis grinds until Klipper reports `No trigger after full
movement`. Starting a millimetre or two away is almost as bad. The
toolhead hits before reaching homing speed, so the hit is weak. On the
tested printer, a Y home from about 0.5 mm cleared its threshold by only
1.3×.

The override below fixes that. Before each `G28 X` / `G28 Y`, it makes
sure the toolhead starts at least `backoff` mm from that end stop:

- if the axis is homed and closer than that, it moves out first;
- if the axis is homed and further away, it doesn't move first;
- if the axis isn't homed, its position is unknown, so it marks the axis
  as being at its end stop and moves `backoff` mm away blind.

After homing it backs off again, so the next axis doesn't start against
the frame. It honours `G28 X` and `G28 Y` on their own, and only homes Z on
a plain `G28` or `G28 Z`.

### What to change for your printer

Only these four values, at the top of the `gcode:` block:

| Value | What it is | How to pick it |
| --- | --- | --- |
| `cx`, `cy` | Where the nozzle goes before `G28 Z` | The bed centre in printer coordinates. Bed origin at its front-left corner: half the bed size, e.g. 117.5 × 117.5 for a 235 mm bed, 150 × 150 for 300 mm, 175 × 175 for 350 mm, 150 × 100 for 300 × 200 mm. If the Z probe isn't under the nozzle, subtract its `x_offset` / `y_offset`, so the probe lands on the centre. |
| `backoff` | Distance from the end stop to start homing from, and to back off to after | At least `homing_speed² / (2 × homing accel) + 2`, and 10 is a good minimum. At a homing accel of 1500 mm/s²: 10 up to 150 mm/s, 16 at 200 mm/s, 23 at 250 mm/s. |
| `z_hop` | How far the bed drops before X and Y home | Enough to clear clips or a probe. 5 mm is usual. |

Everything else is read from your config:

| Comes from your config | Where |
| --- | --- |
| Which end each axis homes to | `homing_positive_dir`, which Klipper works out from `position_endstop` if you don't set it |
| Where each end stop is | `position_endstop` in `[stepper_x]` / `[stepper_y]` |

So printers of any size, homing to either end, use the same override.
Make sure `position_endstop`, `position_min` and `position_max` are right
(`ADXL_MEASURE_TRAVEL` checks the far ends).

The moves use fixed speeds: 50 mm/s (`F3000`) for the run-up and
back-off, and 200 mm/s (`F12000`) to the bed centre. Klipper caps both at
your `max_velocity`.

### The override

It needs `SET_KINEMATIC_POSITION`, which Klipper only provides with
`[force_move]` enabled:

```ini
[force_move]
enable_force_move: True     # SET_KINEMATIC_POSITION for the homing override

[homing_override]
axes: xyz
gcode:
    # ---- Set these for your printer ------------------------------------
    {% set cx = 175 %}          # X to home Z at: bed centre (see README)
    {% set cy = 175 %}          # Y to home Z at: bed centre (see README)
    {% set backoff = 10 %}      # mm: back-off after homing, and the minimum
                                # run-up before it. At least
                                # homing_speed^2 / (2 * homing accel) + 2
    {% set z_hop = 5 %}         # mm the bed drops before XY homes
    # ---- Nothing below needs changing ----------------------------------
    # Which end each axis homes to, and where its end stop is, come from
    # [stepper_x] / [stepper_y].
    {% set sx = printer.configfile.settings.stepper_x %}
    {% set sy = printer.configfile.settings.stepper_y %}
    {% set x_away = -1 if sx.homing_positive_dir else 1 %}
    {% set y_away = -1 if sy.homing_positive_dir else 1 %}
    {% set x_start = sx.position_endstop + x_away * backoff %}
    {% set y_start = sy.position_endstop + y_away * backoff %}
    {% set home_all = 'X' not in params and 'Y' not in params and 'Z' not in params %}
    {% set do_x = home_all or 'X' in params %}
    {% set do_y = home_all or 'Y' in params %}
    {% set do_z = home_all or 'Z' in params %}
    {% set homed = printer.toolhead.homed_axes %}
    {% set pos = printer.toolhead.position %}

    {% if do_z and not do_x and not do_y and ('x' not in homed or 'y' not in homed) %}
      { action_raise_error("Home X and Y before Z") }
    {% endif %}

    # Drop the bed so the nozzle can't drag while XY homes
    {% if do_z %}
      {% if 'z' not in homed %}
        SET_KINEMATIC_POSITION Z=0 SET_HOMED=Z
      {% endif %}
      G90
      G0 Z{z_hop} F600
    {% endif %}

    {% if do_x %}
      # Run-up: start at least backoff mm from the X end stop, so the head
      # hits it at homing speed even if it was parked or pushed against it
      {% if 'x' in homed %}
        {% if (pos.x - x_start) * x_away < 0 %}
          G90
          G0 X{x_start} F3000
        {% endif %}
      {% else %}
        # Position unknown: assume it's at the end stop and move away blind
        SET_KINEMATIC_POSITION X={sx.position_endstop} SET_HOMED=X
        G91
        G0 X{x_away * backoff} F3000
        G90
      {% endif %}
      G28 X
      G91
      G0 X{x_away * backoff} F3000
      G90
    {% endif %}

    {% if do_y %}
      # Same for Y
      {% if 'y' in homed %}
        {% if (pos.y - y_start) * y_away < 0 %}
          G90
          G0 Y{y_start} F3000
        {% endif %}
      {% else %}
        SET_KINEMATIC_POSITION Y={sy.position_endstop} SET_HOMED=Y
        G91
        G0 Y{y_away * backoff} F3000
        G90
      {% endif %}
      G28 Y
      G91
      G0 Y{y_away * backoff} F3000
      G90
    {% endif %}

    {% if do_z %}
      G90
      G0 X{cx} Y{cy} F12000
      G28 Z
      G0 Z{z_hop} F600
    {% endif %}
```

On the tested printer, the run-up was checked from three starts: from a
toolhead pushed against both ends with the motors off, from homed and
parked 2 mm from the ends, and from mid-bed. In every case both axes hit
at full speed, X at about 4× its threshold and Y at about 6.5×. The
simulated printer also checks it with X and Y homing to the opposite ends.

See [Known limitations](#known-limitations) for what the blind back-off
can't handle.

## Setting it up

1. **Install, wire and configure** as above, with `debug: True` and
   `log_homing_data: True` while tuning. Back up `printer.cfg`.
2. **`ADXL_TAP_TEST AXIS=X`**: nothing moves. Check that the chip is found,
   which axis gravity is on, and that tapping the toolhead by hand triggers
   the endstop.
3. **`ADXL_TAP_CALIBRATE AXIS=X COUNT=3`**, then the same for Y. This moves
   the printer. Run it at the homing speed and acceleration you will use,
   and copy the recommended `tap_axes_*`, `tap_thresh_*` and `tap_dur_*`
   into `printer.cfg`.
4. **First homes**, one axis at a time, at low speed first. Follow
   [TESTING.md](TESTING.md) phase 2.
5. **Install the [homing override](#homing-override)**, adapted to your
   printer.
6. **`ADXL_MEASURE_TRAVEL AXIS=X`** and **`AXIS=Y`**: check that
   `position_min`/`position_max` don't let the toolhead reach the frame.
7. **Soak test** (TESTING.md phases 4 to 7): repeatability, the run-up
   from awkward start points, then ten full `G28`s with no false
   triggers.
8. Set `debug: False` and `log_homing_data: False`.

Re-calibrate whenever you change the homing speed, the homing
acceleration, the toolhead or how the toolboard is mounted.

## Commands

### SET_ACCEL_PROBE

`SET_ACCEL_PROBE [AXIS=X|Y|Z] [TAP_THRESH=<mm/s^2>] [TAP_DUR=<s>]
[TAP_AXES=auto|x,y,z]` changes the tap settings live, without a restart.
With `AXIS`, it changes that axis only. Without `AXIS`, it changes every
enabled axis and the defaults. With no values, it prints the current
settings. Changes take effect from the next homing or probing move and are
lost on restart, so copy them into `printer.cfg`.

### ADXL_TAP_TEST

`ADXL_TAP_TEST AXIS=X|Y|Z [DURATION=10]` arms tap detection with that
axis's settings and reports each tap for `DURATION` seconds (1 to 120). It
also prints the chip's resting reading on each axis and which axis gravity
is on. **Nothing moves.** Tap the toolhead by hand to check the threshold,
and to confirm that the probe pin sees what the chip detects.

### ADXL_TAP_CALIBRATE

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
3. For each choice of `tap_axes` and `tap_dur`, it finds the range of
   `tap_thresh` that ignores the travel and catches every hit, in every
   run. It recommends the widest range's setting, applies it until the
   next restart, and prints the lines to copy into `printer.cfg`, plus each
   run's travel peak and hit. The motors are turned off again at the end,
   so home before printing.

Everything is sized from your printer's config, so the defaults suit any
machine:

| Parameter | Default | Notes |
| --- | --- | --- |
| `SPEED` | the axis's `homing_speed` | 5 up to `max_velocity`. Calibrate at the speed you home at. |
| `TRAVEL` | the distance from `position_endstop` to the far limit (`position_min`/`position_max`) | Lower it if the toolhead can't really go that far. |
| `DISTANCE` | runs start at 10, 30, 50, 70 and 90% of `TRAVEL` | Give a single distance (20 or more) to test only that start point. |
| `OVERSHOOT` | 1 mm | 0.2 to 3. |
| `COUNT` | 1 pass over the start points (up to 3); 3 with `DISTANCE` (up to 10) | Use `COUNT=3`. |

Several start points matter. The jolt as the toolhead reaches full speed
depends on where on the axis it happens, so one start point can under-read
it by half. Several passes matter too: on the tested printer, a single pass
recommended a Y threshold only 1.4× above the worst travel vibration
seen over the whole soak test. Start points too close to reach `SPEED` at
the homing acceleration move out to the closest one that does.

The recording is saved to `/tmp/adxl_calibrate-<axis>-<time>.csv`, which
`scripts/simulate_tap.py` can replay. The toolhead's resting position is
only known to within about 0.4 mm, because turning the motors on lets each
one snap to its nearest full step. The analysis allows 0.5 mm either side
of the end. To push less hard on a miss, lower the motor current in
`activate_gcode` (with `SET_TMC_CURRENT`); homing then uses it too.

### ADXL_MEASURE_TRAVEL

`ADXL_MEASURE_TRAVEL AXIS=X|Y [SPEED=] [COUNT=1]` measures how far an axis
really travels. **It moves the printer.**

It runs `G28` for the axis (through your `homing_override`), then drives
toward the opposite end at `SPEED` (default: the axis's `homing_speed`)
with tap detection armed, the same way a homing move is, and stops at the
hit. It backs 10 mm away and reports:

- where the far end is, and the travel from the end stop;
- how much more than that `position_min`/`position_max` allows;
- a limit to set 2 mm inside the hit.

The trigger lands a few milliseconds after first contact, and the same
happens when homing, so at typical homing speeds the measured travel can
read up to about 1 mm long. The 2 mm covers that; a limit closer than that
to the hit may let moves press into the frame. `COUNT` (up to 5) repeats
the measurement and reports how closely the runs agree.

The far move never goes past the configured limit. If nothing is hit
before it, the axis is reported as travelling at least that far; to
measure further, raise the limit for the test. If the far end is a softer
stop than the homing end and its hit doesn't reach `tap_thresh`, the
toolhead pushes into it until the configured limit, as a missed home
would. Keep a hand on the emergency stop the first time.

### Status

`printer["adxl345_probe"]` reports `tap_thresh`, `tap_dur` and
`gravity_axis`, plus `x`/`y`/`z` sub-objects for the enabled axes (with
`tap_thresh`, `tap_dur` and the `tap_axes` in use), e.g.
`printer.adxl345_probe.x.tap_thresh`.

## Example: Nitehawk36, CoreXY, Cartographer for Z

This is the tested setup: a ZeroG Mercury 1.1 (CoreXY), an LDO Nitehawk36
V1.2 USB toolboard with its onboard ADXL345, and a Cartographer as the Z
probe.

```ini
[adxl345]
cs_pin: nitehawk:gpio27
spi_software_sclk_pin: nitehawk:gpio18
spi_software_mosi_pin: nitehawk:gpio20
spi_software_miso_pin: nitehawk:gpio19

[adxl345_probe]
probe_pin: nitehawk:gpio21
int_pin: int1                # INT2 isn't connected on the Nitehawk36
enable_probe: False          # the Cartographer owns Z
enable_x_homing: True
enable_y_homing: True
# Measured on the tested printer with ADXL_TAP_CALIBRATE. Yours will
# differ: calibrate your own.
tap_axes_x: y
tap_thresh_x: 26968
tap_dur_x: 0.01
tap_axes_y: z
tap_thresh_y: 15936
tap_dur_y: 0.01
activate_gcode: _ADXL_HOME_START       # SET_VELOCITY_LIMIT ACCEL=1500
deactivate_gcode: _ADXL_HOME_END

[stepper_x]
endstop_pin: adxl_probe_x:virtual_endstop
homing_speed: 150
homing_retract_dist: 0
# position_endstop, position_min, position_max as for your machine

[stepper_y]
endstop_pin: adxl_probe_y:virtual_endstop
homing_speed: 150
homing_retract_dist: 0

[stepper_z]
endstop_pin: probe:z_virtual_endstop   # provided by [cartographer]
```

On the tested printer, gravity is on chip x, chip y follows the printer's
X and chip z its Y. Hence `tap_axes_x: y`
and `tap_axes_y: z`. Check yours with `ADXL_TAP_TEST`, which prints the
resting reading per chip axis.

Measured on that printer, at a homing acceleration of 1500 mm/s²:

| Speed | X: worst travel / weakest hit (chip y) | Y: worst travel / weakest hit (chip z) |
| --- | --- | --- |
| 100 mm/s | 14,730 / 65,360 | 6,282 / 40,067 |
| 150 mm/s | 15,396 / 104,591 | 7,738 / 69,561 |
| 250 mm/s | 14,656 / 151,520 or more | 8,733 / 81,742 |

The 100 and 250 mm/s rows come from calibration runs (15 or more per
axis); the 150 mm/s row from about ten homes and travel measurements. The
thresholds above sit at least 1.75× above the worst travel and 2.4× below
the weakest hit at every speed. At 250 mm/s, X hits reach the top of
the ADXL345's ±16 g range, a shock of more than 15 g on the toolhead at
every home. The tested printer uses 150 mm/s.

## Known limitations

- **No hit to detect when resting against the end.** A toolhead that
  starts pressed against the end it homes to can't trigger. The
  [homing override](#homing-override) moves it away first.
- **The blind back-off can hit the opposite end.** With an axis unhomed,
  the override moves `backoff` mm away from the homing end without knowing
  where the toolhead is. If it is already that close to the *other* end, it
  pushes into that end for a fraction of a second (at 50 mm/s), then homes
  normally. On CoreXY, a stall while moving one axis can also shift the
  other axis slightly, and the Y back-off runs after X is already homed.
  That shift hasn't been measured. If your toolhead may be left at the far
  ends with the motors off, re-home X after Y, or home from mid-bed.
- **Thresholds are specific to speed and acceleration.** Re-run
  `ADXL_TAP_CALIBRATE` after changing either.
- **A false trigger is silent.** Klipper accepts it as home. Watch the
  first homes, and run `M84` before any other move if an axis stops short.
- **Plugin updates need a Klipper service restart**, not `RESTART`.
- **Z probing, a second homing touch, other toolboards and other
  kinematics are untested on hardware** (see [Tested
  hardware](#tested-hardware)).

## Troubleshooting

| Message | Meaning |
| --- | --- |
| `ADXL345 tap triggered before move, it may be set too sensitive.` | The chip kept reporting taps while armed and still. Raise that axis's threshold. Nothing moved, and `deactivate_gcode` has run. |
| The axis stops partway, with no error | A false trigger. Klipper now thinks the axis is homed where it stopped, so run `M84` before any other move. Then raise that axis's threshold, and check that `adxl345_probe: arming` in `klippy.log` doesn't list the gravity axis in `tap_axes`. |
| `WARNING: X homing uses chip axis x, which reads ... at rest` | `tap_axes_x` includes the axis gravity is on, so vibration on top of gravity can trigger it during travel. Use `tap_axes_x: auto`. |
| `No trigger on stepper_x after full movement` | The tap wasn't detected and the axis hit the end of travel. Lower the threshold or raise `tap_dur`. If the toolhead started against the end, use the [homing override](#homing-override). |
| `ADXL345 tap triggered after move` | Taps kept arriving after the move ended. Usually ringing from a hard hit, so lower `homing_speed`. |
| `ADXL_TAP_CALIBRATE`: `No end-stop hit stood out from the travel vibration` | The toolhead never clearly hit the end. Push it firmly against the end before `ACCEPT`, or raise `OVERSHOOT`. Nothing was changed. |
| `ADXL_TAP_CALIBRATE`: `No threshold catches the hit without also firing during travel` | At this speed the travel vibration is as strong as the hit. Try a lower `SPEED` or homing acceleration, or stiffen the toolboard mount. |
| `ADXL_MEASURE_TRAVEL`: `Warning: that's much less than the configured ...` | The far move stopped much earlier than the limits allow. If the axis really goes further, the tap fired on travel vibration; run it with `COUNT=3` and compare. |
| `ADXL_MEASURE_TRAVEL`: `tap triggered at the start of the move` | The tap fired within 1 mm of the start. The threshold is too sensitive for the start of a move. |
| `Unknown command:"SET_KINEMATIC_POSITION"` | The homing override needs `[force_move]` with `enable_force_move: True`. |
| `invalid ADXL345 id` at startup | SPI wiring or `[adxl345]` pins are wrong. |
| `adxl345_probe needs Klipper v0.14.0 or newer` | Update Klipper. |

The values written on every move are in `klippy.log`. Search for
`adxl345_probe: arming`. With `debug: True`, each of these lines also
appears in the console, so it shows up twice in `klippy.log`.

## Helper scripts

Both read `log_homing_data` CSVs from `/tmp` and move nothing.

- `scripts/homing_log_peaks.py /tmp/adxl_homing-x-*.csv` summarises how hard
  the toolhead shook while travelling versus how hard it hit, per chip
  axis, and suggests a threshold window.
- `scripts/simulate_tap.py [--axes y,z] [--thresh 3000,4000,...]
  [--dur 0.005,0.01,0.02] CSV...` replays CSVs through a model of the
  chip's tap detector, the same model `ADXL_TAP_CALIBRATE` uses, to show
  when given settings would have triggered. It also reads
  `ADXL_TAP_CALIBRATE` CSVs.

## Development

The tests run the plugin inside a real Klipper `klippy/` in batch mode,
against two simulated MCUs and a fake ADXL345 register file. The fake can
simulate end stops, so calibration, homing and travel measurement are
exercised end to end. The tests need Klipper's Python requirements and
`gcc` (to build the host-simulator MCU dictionary once):

```bash
~/klippy-env/bin/python tests/run_tests.py --klipper ~/klipper --python ~/klippy-env/bin/python
```

The runner works on a temporary copy of `klippy/`, so the Klipper checkout
isn't modified. `-k <name>` runs matching tests only, `-v` prints each
log's path and `--keep` keeps the logs.

## Credits and license

Based on [LynxCrew/adxl345-probe](https://github.com/LynxCrew/adxl345-probe)
and the original [ADXL345 Probe by jniebuhr](https://github.com/jniebuhr/adxl345-probe).
Full credit goes to both projects, and the original license still applies.

This work is licensed under a
[Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License][cc-by-nc-sa].
That suits a personal printer. Check the NonCommercial terms before using
it on machines used for commercial work.

[![CC BY-NC-SA 4.0][cc-by-nc-sa-image]][cc-by-nc-sa]

[cc-by-nc-sa]: http://creativecommons.org/licenses/by-nc-sa/4.0/
[cc-by-nc-sa-image]: https://licensebuttons.net/l/by-nc-sa/4.0/88x31.png
[cc-by-nc-sa-shield]: https://img.shields.io/badge/License-CC%20BY--NC--SA%204.0-lightgrey.svg?style=for-the-badge
