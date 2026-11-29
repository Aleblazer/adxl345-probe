# Changelog

## klipper-mainline (2026-11-28)

Forked from LynxCrew/adxl345-probe at `8b5cbf5`, the last single-file
version with X/Y homing. Upstream master (`de4774a`) is an unfinished
refactor that fails to load, so it was not used.

Tested in batch mode (`tests/run_tests.py`) against Klipper `7558e8c2`
(v0.14.0-1, 2026-11-24). Moonraker `update_manager` options were checked
against Moonraker v0.11.0 (`b559b9a`). Requires Klipper v0.14.0 or newer.

**Beta.** X/Y homing has been tested on one printer: an LDO Nitehawk36
V1.2 on a ZeroG Mercury 1.1 CoreXY, with a Cartographer for Z, homing at
100, 150 and 250 mm/s. Z probing, a second homing touch, other toolboards
and other kinematics have only been tested in batch mode. Follow
TESTING.md.

### Fixed

- `G28 X` / `G28 Y` failed with `KeyError: 'x'`. `setup_pin()` returned the
  shared pin, so the per-axis stepper lists stayed empty.
- Both the X and Y handlers ran on every X/Y homing move. The last one
  registered set the threshold, and activate/deactivate gcode ran twice.
- `AttributeError: motor_debug_enable`. Klipper removed that method in
  Sept 2025; the plugin now uses `set_motors_enable()`.
- With `enable_probe: False`, Z steppers were still put on the trigger pin
  and `z_offset` was still required. An existing `z_offset` is now
  accepted and ignored.
- `enable_probe: True` didn't work with Klipper's reworked probe code. It
  is now built on `DescendToEndstopHelper`, `SampleAveragingHelper` and
  `HomingViaProbeHelper`, and is flagged as a nozzle probe.
- The chip was programmed twice per move and always powered down
  afterwards, even if a measurement had been running before.
- The tap output data rate was never set. It depended on whether
  `SHAPER_CALIBRATE` or `ACCELEROMETER_QUERY` had run since power-up.
- With `log_homing_data`, starting the logger wiped the INT_INVERT bit
  (`int_pin: !int1`).
- If arming failed ("tap triggered before move"), `deactivate_gcode` never
  ran, so reduced acceleration stayed in effect.
- `SET_ACCEL_PROBE` never affected X or Y homing.
- `disable_fans` with an unsupported object failed halfway through a
  homing move.
- The installer reported failure but exited 0, left the link untracked in
  Klipper's git repo (Moonraker "untracked source files"), and restarted
  Klipper even during a print.
- The README used chip and option names the code didn't have
  (`accelerometer_endstop_x`), and wrongly said to remove
  `position_endstop` from X/Y.
- Klipper shut down with `KeyError: ('spi_transfer_response', 1)` after
  a homing move with `log_homing_data: True`. The logger's shutdown read
  of the chip could overlap the plugin's own reads.
- X/Y homing stopped early, with no contact. The ADXL345 compares each
  axis's raw reading, gravity included, with `tap_thresh`. On an upright
  toolboard the vertical axis already reads about 9800 mm/s², so a small
  vertical shake crossed a 12000 threshold. X/Y homing now leaves the
  gravity axis out of tap detection (found at startup), and warns if it
  is included explicitly.
- The resting reading at startup could combine the two bytes of one axis
  from different samples, so a 1 g axis read anywhere from 6,900 to
  13,900 mm/s². The data registers are now read in one burst, as the
  datasheet asks.

### Added

- `tap_axes`/`tap_axes_<axis>` (chip axes, default `auto`) and
  `SET_ACCEL_PROBE TAP_AXES=`. `ADXL_TAP_TEST` and the status object
  report the resting reading and gravity axis.
- `ADXL_TAP_CALIBRATE AXIS=X|Y [SPEED] [TRAVEL] [DISTANCE] [OVERSHOOT]
  [COUNT]`: drives the toolhead into the end stop from several start
  points along the axis, records travel vibration and the hit, and
  recommends (and applies) `tap_axes`, `tap_thresh` and `tap_dur` from a
  model of the chip's tap detector. Speed and start points come from the
  printer's `homing_speed`, `max_velocity` and axis limits.
- `ADXL_MEASURE_TRAVEL AXIS=X|Y [SPEED] [COUNT]`: homes the axis, drives
  to the far end with tap detection armed, and reports the real travel and
  a `position_min`/`position_max` to set. It never moves past the
  configured limits.
- `SET_ACCEL_PROBE AXIS=X|Y|Z` for live per-axis tuning.
- `printer["adxl345_probe"]` status, with per-axis values.
- `ADXL_TAP_TEST AXIS=...`: checks the wiring and thresholds with no motion.
- `activate_gcode_<axis>` / `deactivate_gcode_<axis>` overrides.
- A `debug` option, and a `klippy.log` line for every arm showing the
  register values written.
- Clear startup errors for a missing `[adxl345]` section, a wrong chip ID,
  bad `disable_fans` entries, and Klipper older than v0.14.0.
- `install.sh` with `--uninstall`, `--no-restart`, `-k` and `-s`, plus a
  Moonraker `update_manager` snippet.
- `scripts/homing_log_peaks.py`, which suggests a threshold window from a
  homing CSV, and `scripts/simulate_tap.py`, which replays a CSV through
  a model of the chip's tap detector for candidate settings.
- Batch-mode regression tests.
