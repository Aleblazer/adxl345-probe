# Hardware test procedure

Work through this before trusting ADXL X/Y homing. Do the phases in order,
and don't skip phase 1. A wrong threshold, or a probe pin that never
triggers, drives the gantry into the frame at full motor current.

It's written for a CoreXY with the ADXL345 on a toolboard and a separate Z
probe (`enable_probe: False`), such as the Nitehawk36 + Cartographer example
in the README. Other setups work the same way.

Throughout:

- Keep the emergency stop within reach: Mainsail/Fluidd's emergency button,
  or `M112` typed ready in the console.
- Set `debug: True` in `[adxl345_probe]` while testing. Every homing move
  then prints the values written to the chip:

  ```
  adxl345_probe: arming x: tap_thresh=8000 (THRESH_TAP=0x0d) tap_dur=0.0100 (DUR=0x10) tap_axes=y,z (TAP_AXES=0x03) rate=3200
  ```

- **If a homing move stops early, run `M84` before anything else.**
  Klipper accepts the trigger, so it now believes the axis is homed at
  the spot where it stopped. Any later move to a real coordinate can then
  drive the toolhead into the frame.

- Back up `printer.cfg` before each change.

## Phase 0: install check (nothing moves)

1. Install and restart:

   ```bash
   cd ~/adxl345-probe && ./install.sh
   ```

   After any later `git pull`, restart the service with `sudo systemctl
   restart klipper`. `RESTART`/`FIRMWARE_RESTART` keep running the old
   plugin code.
2. Klipper reaches `ready`, and `~/printer_data/logs/klippy.log` has no
   traceback after the last `Start printer`.
3. `ls -l ~/klipper/klippy/extras/adxl345_probe.py` shows a link to
   `~/adxl345-probe/adxl345_probe.py`.
4. `git -C ~/klipper status --short` prints nothing.
5. `ACCELEROMETER_QUERY` returns a reading, so the plugin hasn't broken
   normal ADXL use.
6. `QUERY_ENDSTOPS` lists `stepper_x` and `stepper_y` as `open`.
7. `SET_ACCEL_PROBE` with no arguments prints the X and Y values from your
   config.
8. With `enable_probe: False`, `QUERY_PROBE` must still answer from your Z
   probe (the Cartographer), not from this plugin.

## Phase 1: tap test (nothing moves)

This checks the wiring from the ADXL's INT1 to `probe_pin`, and gives a
first feel for the threshold.

1. `ADXL_TAP_TEST AXIS=X DURATION=20`. The first line shows the chip's
   resting reading and which axis gravity is on, and `tap_axes` must not
   include that axis. On a Nitehawk36 mounted upright, gravity is on chip
   x and X/Y homing uses `y,z`.
2. While it listens, tap the toolhead lightly with a fingertip in the X
   direction, then a bit harder, then bump it with the side of your hand.
3. Each detected tap prints `tap N: probe_pin triggered`.

Results:

| Result | Meaning |
| --- | --- |
| Taps reported, `probe_pin triggered` every time | Wiring is good. |
| Taps reported, `probe_pin did NOT trigger` | `probe_pin` isn't the pin wired to `int_pin`. **Stop and fix this.** Homing would never trigger. |
| Light finger taps already trigger | The threshold is very low for X. Expect false triggers during travel. |
| Even firm bumps don't trigger | The threshold is high. It may miss the end-stop impact. |

Repeat with `AXIS=Y`. Use `SET_ACCEL_PROBE AXIS=X TAP_THRESH=...` to try
other values without restarting.

## Phase 2: first homing move, X only

The safest possible first move.

1. In `printer.cfg`, set `homing_speed: 20` for `[stepper_x]` and
   `[stepper_y]`, and `homing_retract_dist: 0`. Restart.
2. **Watch out for `[homing_override]`.** If you have one, typing `G28 X`
   runs the whole override, including Y and Z. For this phase, either
   rename the section temporarily (`[homing_override_disabled]`) or make
   the override honour the axes you ask for (see the end of this file).
3. `M84` to release the motors, then push the toolhead by hand to the middle
   of the bed.
4. Hand on the emergency stop. Type `G28 X`.

Expected console output, in this order:

```
adxl345_probe: arming x: tap_thresh=... (THRESH_TAP=0x..) tap_dur=... (DUR=0x..) rate=3200
```

followed by whatever your `activate_gcode` and `deactivate_gcode` print,
**once each**. The toolhead travels toward the X end and stops at the first
contact. Both CoreXY motors stop together, with no grinding and no
skipping.

| What happens | Action |
| --- | --- |
| Stops at the end stop, quietly | Good. Go on to Y. |
| Stops partway, before touching anything | False trigger. **`M84` first**, because Klipper now thinks X is homed there. Then raise `tap_thresh_x` by about 20% and repeat. |
| `tap triggered before move` | Far too sensitive. Raise `tap_thresh_x`. |
| Reaches the frame and keeps pushing | **Emergency stop now.** Lower `tap_thresh_x` (try halving it), re-run phase 1, then repeat. |
| The arming line appears twice, or for the wrong axis | Report it with `klippy.log`. That is the bug this fork fixes. |

Then do the same with `G28 Y`. The arming line must say `y` and use the Y
values.

## Phase 3: find the threshold window, per axis

You want a threshold that ignores travel vibration but catches every
contact. Both change with speed, so tune at the `homing_speed` you will
actually use. A threshold found at 20 mm/s won't hold at 100.

### With ADXL_TAP_CALIBRATE (recommended)

This drives the toolhead into the end stop on purpose, from several
start points along the axis and a little past the end, and records what
the accelerometer sees. Stand by the emergency stop.

1. Check `[stepper_x]`'s `position_min`/`position_max` match how far the
   toolhead can really travel. The start points are worked out from
   them. If they allow more than the machine does, add `TRAVEL=<mm>`
   (the real distance from the end stop) to every command below.
2. Pick the speed. By default it's the axis's `homing_speed`. For a first
   try at a fast homing speed, start lower (for example `SPEED=50`) and
   go up in steps once each works. A miss at speed hits harder.
3. Run `ADXL_TAP_CALIBRATE AXIS=X COUNT=3`. The motors turn off, and it
   lists the start points it will use: 10, 30, 50, 70 and 90% of the
   travel, three times each. A single pass (`COUNT=1`) is quicker but can
   miss the worst travel vibration and recommend a threshold too close to
   it.
4. Push the toolhead by hand firmly against the X end stop (the end
   `G28 X` homes to). Check the nozzle is clear of the bed. Let go, and
   don't move anything else before the next step.
5. Run `ACCEPT`. The toolhead runs out to each start point and back into
   the end, pushing about 1 mm past it each time. Expect a knock at each
   hit.
6. Read the report. This one is from the test suite's simulated printer:

   ```
   ADXL_TAP_CALIBRATE X: 5 run(s) at 20 mm/s, accel 1500, from 30, 90, 150, 209, 269 mm
     chip x: gravity axis, not used for X/Y homing
     chip y: travel peak   1600, weakest end-stop hit  20940 mm/s^2
     chip z: travel peak    480, weakest end-stop hit    480 mm/s^2
     Per run on chip y (travel peak / hit):
       from   30 mm:   1600 /  20940
       from   90 mm:   1600 /  20966
       ...
     tap_axes=y tap_dur=0.0100 works from 1839 to 20839 mm/s^2 (11.3x)
     Recommended: tap_thresh_x 3065 (...)
   Applied until the next restart. To keep it, put this in [adxl345_probe]:
     tap_axes_x: y
     tap_thresh_x: 3065
     tap_dur_x: 0.01
   ```

   The wider the range (the `11.3x`), the more margin you have. Under
   1.5x is flagged as narrow: lower the speed or the homing acceleration.
   The per-run lines show whether some start points shake the toolhead
   much more than others.
7. The new values are already active. Make sure `homing_speed` is the
   speed you calibrated at, then home that axis a few times from
   different points (phase 2 table) to confirm it on the machine.
8. Repeat for Y, then copy the lines into `printer.cfg`.

If it reports `No end-stop hit stood out`, the toolhead didn't clearly
reach the end: push it firmly before `ACCEPT`, or add `OVERSHOOT=2`.
Nothing is changed in that case.

### By hand, from homing logs

1. **Measure.** Set `log_homing_data: True` and restart. Run `G28 X` with a
   threshold that works. A CSV is written to
   `/tmp/adxl_homing-x-<time>.csv`. On the Pi:

   ```bash
   ~/adxl345-probe/scripts/homing_log_peaks.py /tmp/adxl_homing-x-*.csv
   ```

   It prints the largest vibration during travel, the impact peak, and a
   suggested window between them. If the impact isn't clearly above the
   travel noise, lower the homing speed or acceleration first.
   Look at the axes that aren't marked as the gravity axis: the
   suggestion only uses those, matching what the plugin arms.

   Then replay the same CSV through a model of the chip's tap detector,
   to see when each setting would have fired:

   ```bash
   ~/adxl345-probe/scripts/simulate_tap.py --axes y,z --thresh 3000,4000,6000,8000 /tmp/adxl_homing-y-*.csv
   ```

   Pick a threshold that fires at the real contact, not earlier (a
   false stop) and not only at a later, bigger spike. A bigger spike
   usually means the axis kept pushing until something gave, such as a
   belt skipping. If contact shows up mainly on one chip axis, arm just
   that one (`tap_axes_y: z`) so noise on the other can't false-trigger.
2. **Find the low edge.** Lower the threshold in steps of about 10%:
   `SET_ACCEL_PROBE AXIS=X TAP_THRESH=<value>`, then `G28 X`, starting each
   run from mid-travel. The low edge is the first value that stops the
   move early, before contact. Early stops don't hit anything, but run
   `M84` after each one, before the next move.
3. **Choose.** Set `tap_thresh_x` to 1.5 to 2 times the low edge, and keep
   it inside the suggested window from step 1. Don't search for the high
   edge by provoking misses, because a miss means hitting the frame.
4. **`tap_dur`.** 0.01 s suits most machines. If impacts are missed even at
   low thresholds, try 0.015 to 0.02. If slow vibrations cause false
   triggers, try 0.005.
5. Repeat for Y. CoreXY gantries often need different X and Y values.
6. Copy the final values into `printer.cfg` and restart. `SET_ACCEL_PROBE`
   values don't survive a restart.

Threshold to register value, for reference (62.5 mg, i.e. 612.9 mm/s², per
step):

| tap_thresh | THRESH_TAP |
| --- | --- |
| 8000 | 0x0d |
| 10000 | 0x10 |
| 12000 | 0x14 |
| 15000 | 0x18 |
| 20000 | 0x21 |

## Phase 4: repeatability

1. Home X, back off, then home again, ten times, running `GET_POSITION`
   after each `G28 X`. From the `mcu:` line, note `stepper_x` and
   `stepper_y` (the step counts at the trigger).
2. On CoreXY both motors move for X, so both counts change. The spread
   (max − min) of each count, times the step distance
   (`rotation_distance / (200 * microsteps)` for a 1.8° motor), is the
   repeatability in mm. Expect a few hundredths of a mm. Anything near
   0.1 mm or worse points to a threshold too close to an edge, a loose
   toolhead or ADXL mount, or homing too fast.
3. Repeat for Y.

You can paste this macro and run `_ADXL_REPEAT AXIS=X`. It moves the
printer, so stand by the emergency stop. Like a typed `G28 X`, the macro's
`G28` runs through any `[homing_override]`, so use the same arrangement as
in phase 2. Set `BACKOFF` to the direction
away from your end stop: positive if the axis homes to its minimum,
negative if it homes to its maximum.

```ini
[gcode_macro _ADXL_REPEAT]
gcode:
    {% set axis = params.AXIS|default("X")|upper %}
    {% set backoff = params.BACKOFF|default(10)|float %}
    {% for i in range(params.COUNT|default(10)|int) %}
        G28 {axis}
        GET_POSITION
        G91
        G0 {axis}{backoff} F3000
        G90
    {% endfor %}
```

## Phase 5: run-up and travel

Install the run-up `[homing_override]` from the README (adapted to your
printer), with `[force_move]` enabled, and restart. Then:

1. **From against the ends:** `M84`, push the toolhead by hand into the
   corner where X and Y home, then `G28 X` and `G28 Y`. Each axis must
   first move 10 mm away, then home normally.
2. **Parked near the ends:** home X and Y, move to within 2 mm of both
   end stops, then `G28 X` and `G28 Y`. Each axis must move out to 10 mm
   first.
3. **From mid-bed:** move to the bed centre, then `G28 X` and `G28 Y`. No
   extra move first.
4. **Travel:** `ADXL_MEASURE_TRAVEL AXIS=X COUNT=3` and the same for Y.
   Check that `position_min`/`position_max` stay at least the suggested
   2 mm inside each far-end hit.

With `log_homing_data: True`, every home in steps 1 to 3 should hit as hard
as a normal home. `scripts/homing_log_peaks.py` shows the hit per CSV.

## Phase 6: full G28

Restore your normal homing speed, set `debug: False`, and restart. Run a
full `G28` ten times in a row. Each must home X, then Y, then Z on the Z
probe, with no false triggers and no errors.

## Phase 7: the accelerometer still works

1. `ACCELEROMETER_QUERY` returns readings.
2. After a homing cycle, `SHAPER_CALIBRATE` runs normally. This moves the
   printer. If it reports an ADXL error, include `klippy.log` in a bug
   report.
3. Set `log_homing_data: False` again, unless you want CSVs in `/tmp` on
   every homing move.

## Homing override that honours G28 X / G28 Y

If you'd rather keep your override in place during phase 2, gate each axis
on the parameters. Keep your own moves and distances. This only shows the
pattern; the README's [homing override](README.md#homing-override) does
the same and adds the run-up from phase 5:

```ini
[homing_override]
axes: xyz
set_position_z: 0
gcode:
    {% set all = 'X' not in params and 'Y' not in params and 'Z' not in params %}
    G90
    G0 Z5 F600                       ; drop the bed before XY homing
    {% if all or 'X' in params %}
        G28 X
        G91
        G0 X10 F3000                 ; back off away from the X end stop
        G90
    {% endif %}
    {% if all or 'Y' in params %}
        G28 Y
        G91
        G0 Y-10 F3000                ; back off away from the Y end stop
        G90
    {% endif %}
    {% if all or 'Z' in params %}
        G0 X150 Y150 F6000           ; bed centre, for the Z probe
        G28 Z
    {% endif %}
```
