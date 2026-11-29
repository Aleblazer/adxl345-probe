# ADXL345 tap detection as X/Y homing endstops and as a Z nozzle probe
#
# Original ADXL345 probe by jniebuhr (https://github.com/jniebuhr/adxl345-probe)
# X/Y homing by LynxCrew (https://github.com/LynxCrew/adxl345-probe)
#
# This work is licensed under CC BY-NC-SA 4.0
# (http://creativecommons.org/licenses/by-nc-sa/4.0/).
import bisect
import datetime
import logging
import math
import multiprocessing
import os

from . import probe, adxl345

REG_THRESH_TAP = 0x1D
REG_DUR = 0x21
REG_TAP_AXES = 0x2A
REG_BW_RATE = 0x2C
REG_INT_ENABLE = 0x2E
REG_INT_MAP = 0x2F
REG_INT_SOURCE = 0x30

INT_SINGLE_TAP = 0x40
POWER_CTL_MEASURE = 0x08
DATA_FORMAT_FULL_RES = 0x0B  # Full resolution, +/-16g, as adxl345.py uses
DATA_FORMAT_INT_INVERT = 0x20  # Interrupt pins active low
TAP_AXES_XYZ = 0x07
# TAP_AXES enable bits for the chip's own X, Y and Z axes
TAP_AXIS_BITS = (0x04, 0x02, 0x01)
CHIP_AXES = "xyz"
REG_DATAX0 = 0x32
# Static acceleration above this (in mm/s^2) marks the axis gravity is on
GRAVITY_AXIS_MIN = 0.5 * adxl345.FREEFALL_ACCEL
# Warn when resting acceleration plus this margin reaches the threshold
GRAVITY_WARN_MARGIN = 3000.0

DUR_SCALE = 0.000625  # 0.625 msec / LSB
TAP_SCALE = 0.0625 * adxl345.FREEFALL_ACCEL  # 62.5mg/LSB * Earth gravity in mm/s**2
MAX_TAP_THRESH = 100000.0
MAX_TAP_DUR = 0.1

ADXL345_REST_TIME = 0.1
CLEAR_TAP_TRIES = 8
LOGGER_STOP_TIMEOUT = 2.0

# ADXL_TAP_CALIBRATE
CAL_TAP_DURS = (0.005, 0.0075, 0.01, 0.015, 0.02)
# How far the real end may be from where it's assumed to be. Enabling the
# motors after the toolhead was pushed by hand lets each one snap to its
# nearest full-step position, up to about 0.4 mm on 1.8 degree motors with
# 20-tooth GT2 pulleys.
CAL_POSITION_TOLERANCE = 0.5
CAL_TIME_TOLERANCE = 0.005  # accelerometer timestamps vs. planned motion
CAL_PRE_MOVE = 0.05  # samples just before the move count as travel
CAL_SETTLE = 0.3  # pause between moves
CAL_MIN_CRUISE = 1.0  # mm at full speed before the end, at least
CAL_SAMPLE_TIMEOUT = 3.0
CAL_MAX_COUNT = 10
# Without DISTANCE, runs start at these fractions of the axis travel. The
# jolt as the toolhead reaches full speed depends on where on the axis it
# happens, so one start point isn't enough.
CAL_SPREAD = (0.1, 0.3, 0.5, 0.7, 0.9)
CAL_SPREAD_MAX_COUNT = 3
CAL_MIN_DISTANCE = 20.0
CAL_REC_FACTOR = 1.75  # recommend at most this times the travel limit
CAL_NARROW_RATIO = 1.5

# ADXL_MEASURE_TRAVEL
TRAVEL_MAX_COUNT = 5
TRAVEL_BACKOFF = 10.0  # mm to back away from the far end after the hit
TRAVEL_BACKOFF_SPEED = 50.0
# A hit closer than this to the configured limit counts as no hit: the move
# simply ran out
TRAVEL_LIMIT_TOLERANCE = 0.5
TRAVEL_MIN_MOVE = 1.0  # a hit sooner than this is a false trigger
# Suggest limits this far inside the hit: the trigger lands a little past
# first contact
TRAVEL_MARGIN = 2.0
TRAVEL_SHORT_RATIO = 0.5  # warn if the hit is this far short of the limit


def _reg_value(value, scale):
    return max(1, min(255, int(round(value / scale))))


def _parse_tap_axes(value, error):
    # "auto" (None) or a set of chip axis indexes from e.g. "y,z" / "yz"
    value = value.strip().lower()
    if value == "auto":
        return None
    axes = set()
    for ch in value.replace(",", " ").replace(" ", ""):
        if ch not in CHIP_AXES:
            raise error("tap_axes must be 'auto' or a list of x, y, z"
                        " (the ADXL345's own axes), got '%s'" % (value,))
        axes.add(CHIP_AXES.index(ch))
    if not axes:
        raise error("tap_axes must name at least one axis")
    return axes


def _format_tap_axes(axes):
    return ",".join(CHIP_AXES[i] for i in sorted(axes))


# Model of the ADXL345 single-tap detector, used by ADXL_TAP_CALIBRATE: a
# tap fires when the largest enabled axis reading (gravity included) rises
# above the threshold and falls back below it within tap_dur. It fires on
# the falling edge. This follows the datasheet; it is a model, not the chip.
def _first_tap(times, values, indexes, thresh, dur, end):
    # indexes: increasing sample indexes to look at. Samples left out must
    # be at or below thresh. Returns the index the tap fires at, or None.
    since = last = None
    for j in indexes:
        if since is not None and j != last + 1:
            # The reading dropped below at last + 1, a skipped sample
            if times[last + 1] - since <= dur:
                return last + 1
            since = None
        if values[j] > thresh:
            if since is None:
                since = times[j]
            last = j
        elif since is not None:
            if times[j] - since <= dur:
                return j
            since = None
    if since is not None and last + 1 < end and times[last + 1] - since <= dur:
        return last + 1
    return None


def _calibration_axis_sets(gravity_axis, mapped):
    axes = [i for i in range(3) if i in mapped and i != gravity_axis]
    sets = [(i,) for i in axes]
    for a in range(len(axes)):
        for b in range(a + 1, len(axes)):
            sets.append((axes[a], axes[b]))
    if len(axes) == 3:
        sets.append(tuple(axes))
    return sets


def analyze_tap_calibration(samples, axes_map, runs, gravity_axis,
                            pref_axes, pref_dur, yield_cb=None):
    """Find, for each tap_axes / tap_dur choice, the range of tap_thresh
    that fires at the end-stop contact in every run, and not before.

    samples: (time, x, y, z) in [adxl345] axes_map order, as Klipper logs
    them. runs: dicts with print times "start" (move begins), "contact"
    (toolhead reaches the assumed end), "end" (move ends past the end) and
    "speed" in mm/s. Thresholds are in THRESH_TAP register steps.
    """
    times = [s[0] for s in samples]
    # Tap detection works on the chip's own axes; undo axes_map. Only the
    # size of each reading matters, so the sign can be ignored.
    chip = {}
    for k, (pos, _scale) in enumerate(axes_map):
        chip.setdefault(pos, [abs(s[k + 1]) for s in samples])
    result = {"runs": [], "axes": {}, "options": [], "gravity_axis": gravity_axis}
    for run in runs:
        margin = (CAL_POSITION_TOLERANCE / run["speed"]) + CAL_TIME_TOLERANCE
        i_travel = bisect.bisect_left(times, run["start"] - CAL_PRE_MOVE)
        i_ws = bisect.bisect_left(times, run["contact"] - margin)
        i_we = bisect.bisect_right(times, run["end"] + CAL_TIME_TOLERANCE)
        complete = (i_travel > 0 and i_we < len(times)
                    and i_ws - i_travel > 10 and i_we - i_ws > 2)
        result["runs"].append({"range": (i_travel, i_ws, i_we),
                               "complete": complete})
    if not all(r["complete"] for r in result["runs"]):
        result["error"] = (
            "accelerometer data is missing for part of the test, so nothing"
            " can be recommended. Check klippy.log for ADXL345 errors.")
        return result
    for i in sorted(chip):
        series = chip[i]
        # Per run: largest reading in travel, and in the contact window
        per_run = [(max(series[a:b]), max(series[b:c]))
                   for a, b, c in (r["range"] for r in result["runs"])]
        result["axes"][i] = {"noise": max(p[0] for p in per_run),
                             "impact": min(p[1] for p in per_run),
                             "runs": per_run}
    for axes in _calibration_axis_sets(gravity_axis, chip):
        values = [max(v) for v in zip(*[chip[i] for i in axes])]
        for dur in CAL_TAP_DURS:
            lo = hi = None
            for run in result["runs"]:
                r_lo, r_hi = _calibration_range(
                    times, values, run["range"], dur)
                if r_hi is None:
                    lo = hi = None
                    break
                lo = r_lo if lo is None else max(lo, r_lo)
                hi = r_hi if hi is None else min(hi, r_hi)
            if lo is not None and lo <= hi:
                result["options"].append(
                    {"axes": axes, "dur": dur, "lo": lo, "hi": hi})
            if yield_cb is not None:
                yield_cb()
    if not result["options"]:
        return result
    pref = tuple(sorted(pref_axes))

    # Widest range first. On a tie, fewer axes (less vibration to pick up),
    # then the current settings.
    def rank(opt):
        return (opt["hi"] / float(opt["lo"]), -len(opt["axes"]),
                opt["axes"] == pref, -abs(opt["dur"] - pref_dur))
    best = max(result["options"], key=rank)
    rec = int(round(min(CAL_REC_FACTOR * best["lo"],
                        math.sqrt(best["lo"] * best["hi"]))))
    best["rec"] = max(best["lo"], min(best["hi"], rec))
    result["best"] = best
    return result


def _calibration_range(times, values, rng, dur):
    # Register range [lo, hi] that doesn't fire during travel but fires in
    # the contact window, for one run. hi is None if there is none.
    i_travel, i_ws, i_we = rng
    noise = max(values[i_travel:i_ws])
    top = max(1, min(255, int(math.ceil(noise / TAP_SCALE))))
    # At or above top nothing in travel crosses the threshold. Below that,
    # a threshold still holds if every crossing lasts longer than tap_dur.
    # Look no further than half of top: lower values would only be safe by
    # luck of timing.
    floor = max(1, (top + 1) // 2)
    floor_value = (floor - 1) * TAP_SCALE
    cand = [j for j in range(i_travel, i_ws) if values[j] > floor_value]
    lo = top
    while lo > floor and _first_tap(times, values, cand,
                                    (lo - 1) * TAP_SCALE, dur, i_ws) is None:
        lo -= 1
    # Look back far enough to catch a crossing that starts just before the
    # window
    back = max(i_travel, i_ws - int(dur * 4000.0) - 2)
    hi = None
    r = lo
    while r <= 255:
        hit = _first_tap(times, values, range(back, i_we), r * TAP_SCALE,
                         dur, i_we)
        if hit is None or hit < i_ws:
            break
        hi = r
        r += 1
    return lo, hi


# Per-axis endstop. Each homing rail gets its own instance, so Klipper's
# HomingMove reports exactly which axis is homing. All instances forward
# the MCU_endstop calls to the one shared probe pin. Only one axis homes
# at a time, so sharing the pin's trsync is safe.
#
# This class deliberately has no get_position_endstop(): current Klipper
# treats any endstop that has one as a "probe:z_virtual_endstop" and
# would try to home the rail through the probe API.
class ADXL345Endstop:
    def __init__(self, adxl345probe, axis, config):
        self.adxl345probe = adxl345probe
        self.printer = adxl345probe.printer
        self.axis = axis
        self.mcu_endstop = adxl345probe.mcu_endstop
        self.steppers = []
        self.aclient = None
        self.tap_thresh = config.getfloat(
            "tap_thresh_" + axis, adxl345probe.tap_thresh,
            minval=TAP_SCALE, maxval=MAX_TAP_THRESH
        )
        self.tap_dur = config.getfloat(
            "tap_dur_" + axis, adxl345probe.tap_dur,
            above=DUR_SCALE, maxval=MAX_TAP_DUR
        )
        self.tap_axes = _parse_tap_axes(
            config.get("tap_axes_" + axis, adxl345probe.tap_axes_str),
            config.error
        )
        # activate_gcode_<axis> / deactivate_gcode_<axis> override the
        # shared templates for this axis only
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.activate_gcode = adxl345probe.activate_gcode
        if config.get("activate_gcode_" + axis, None) is not None:
            self.activate_gcode = gcode_macro.load_template(
                config, "activate_gcode_" + axis
            )
        self.deactivate_gcode = adxl345probe.deactivate_gcode
        if config.get("deactivate_gcode_" + axis, None) is not None:
            self.deactivate_gcode = gcode_macro.load_template(
                config, "deactivate_gcode_" + axis
            )
        self.printer.register_event_handler(
            "homing:homing_move_begin", self.handle_homing_move_begin
        )
        self.printer.register_event_handler(
            "homing:homing_move_end", self.handle_homing_move_end
        )

    def setup_pin(self, pin_type, pin_params):
        # Validate pin
        ppins = self.printer.lookup_object("pins")
        if pin_type != "endstop" or pin_params["pin"] != "virtual_endstop":
            raise ppins.error("adxl_probe virtual endstop only useful as endstop")
        if pin_params["invert"] or pin_params["pullup"]:
            raise ppins.error("Can not pullup/invert adxl_probe virtual endstop")
        return self

    # MCU_endstop interface, forwarded to the shared probe pin
    def get_mcu(self):
        return self.mcu_endstop.get_mcu()

    def add_stepper(self, stepper):
        if stepper not in self.steppers:
            self.steppers.append(stepper)
        self.mcu_endstop.add_stepper(stepper)

    def get_steppers(self):
        return list(self.steppers)

    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        return self.mcu_endstop.home_start(
            print_time, sample_time, sample_count, rest_time,
            triggered=triggered
        )

    def home_wait(self, home_end_time):
        return self.mcu_endstop.home_wait(home_end_time)

    def query_endstop(self, print_time):
        return self.mcu_endstop.query_endstop(print_time)

    # Homing hooks: only react to moves that use this axis's endstop
    def handle_homing_move_begin(self, hmove):
        if self in hmove.get_mcu_endstops():
            self.adxl345probe.begin_tap_move(self)

    def handle_homing_move_end(self, hmove):
        if self in hmove.get_mcu_endstops():
            self.adxl345probe.end_tap_move(self)


# Z probe built from Klipper's own probe helpers, the same way bltouch.py
# and smart_effector.py do it. The Z ADXL345Endstop is the mcu_probe, so
# every probing move goes through the same homing hooks as X and Y.
class ADXL345ZProbe:
    def __init__(self, config, adxl345probe, mcu_probe):
        if not hasattr(probe, "DescendToEndstopHelper"):
            raise config.error(
                "adxl345_probe: enable_probe needs Klipper v0.14.0 or newer"
                " (probe.DescendToEndstopHelper is missing). Update Klipper"
                " or set enable_probe: False."
            )
        self.printer = config.get_printer()
        self.adxl345probe = adxl345probe
        self.mcu_probe = mcu_probe
        self.probe_offsets = probe.ProbeOffsetsHelper(config)
        self.param_helper = probe.ProbeParameterHelper(config)
        # Registers the Z steppers on mcu_probe at klippy:mcu_identify
        self.homing_helper = probe.DescendToEndstopHelper(
            config, mcu_probe, self.probe_offsets, self.param_helper
        )
        try:
            # The nozzle touches the bed, so skip axis twist compensation
            self.probe_session = probe.SampleAveragingHelper(
                config, self.param_helper, self._start_hw_session,
                nozzle_probe=True
            )
        except TypeError:
            # Klipper before 020d25e7 (Oct 2026) has no nozzle_probe flag
            self.probe_session = probe.SampleAveragingHelper(
                config, self.param_helper, self._start_hw_session
            )
        self.cmd_helper = probe.ProbeCommandHelper(
            config, self, mcu_probe.query_endstop
        )
        probe.HomingViaProbeHelper(
            config, self.probe_offsets.get_offsets()[2], mcu_probe.query_endstop
        )

    # Main external probe interface
    def get_probe_params(self, gcmd=None):
        return self.param_helper.get_probe_params(gcmd)

    def get_offsets(self, gcmd=None):
        return self.probe_offsets.get_offsets(gcmd)

    def get_status(self, eventtime):
        return self.cmd_helper.get_status(eventtime)

    def start_probe_session(self, gcmd):
        return self.probe_session.start_probe_session(gcmd)

    # Hardware probe session used by SampleAveragingHelper
    def _start_hw_session(self, gcmd):
        self.homing_helper.clear_trigger_positions()
        self.adxl345probe.multi_probe_begin()
        return self

    def run_probe(self, gcmd):
        self.homing_helper.descend_until_trigger(gcmd)

    def pull_probed_results(self):
        return self.homing_helper.pull_trigger_positions()

    def end_probe_session(self):
        self.homing_helper.clear_trigger_positions()
        self.adxl345probe.multi_probe_end()


class ADXL345Probe:
    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.activate_gcode = gcode_macro.load_template(config, "activate_gcode", "")
        self.deactivate_gcode = gcode_macro.load_template(
            config, "deactivate_gcode", ""
        )
        int_pin = config.get("int_pin").strip()
        self.inverted = False
        if int_pin.startswith("!"):
            self.inverted = True
            int_pin = int_pin[1:].strip()
        if int_pin != "int1" and int_pin != "int2":
            raise config.error("int_pin must specify one of int1 or int2 pins")
        self.int_map = 0x40 if int_pin == "int2" else 0x0
        probe_pin = config.get("probe_pin")
        adxl345_name = config.get("chip", "adxl345")
        self.tap_thresh = config.getfloat(
            "tap_thresh", 5000, minval=TAP_SCALE, maxval=MAX_TAP_THRESH
        )
        self.tap_dur = config.getfloat(
            "tap_dur", 0.01, above=DUR_SCALE, maxval=MAX_TAP_DUR
        )
        # Which of the chip's own axes take part in tap detection. The chip
        # compares each axis's raw reading, gravity included, against the
        # threshold, so for X/Y homing "auto" leaves out the axis gravity
        # is on (found at startup).
        self.tap_axes_str = config.get("tap_axes", "auto")
        _parse_tap_axes(self.tap_axes_str, config.error)
        self.static_accel = None
        self.vertical_axis = None
        self.disable_fans = [
            fan.strip() for fan in config.get("disable_fans", "").split(",") if fan
        ]
        self.enable_x_homing = config.getboolean("enable_x_homing", False)
        self.enable_y_homing = config.getboolean("enable_y_homing", False)
        self.enable_probe = config.getboolean("enable_probe", True)
        self.log_homing_data = config.getboolean("log_homing_data", False)
        self.stepper_enable_dwell_time = config.getfloat(
            "stepper_enable_dwell_time", 0.1, minval=0.0
        )
        self.debug = config.getboolean("debug", False)

        # load_object() so [adxl345] may come before or after this section
        if not config.has_section(adxl345_name):
            raise config.error(
                "adxl345_probe: chip '%s' has no [%s] section"
                % (adxl345_name, adxl345_name)
            )
        self.adxl345 = self.printer.load_object(config, adxl345_name)
        if not isinstance(self.adxl345, adxl345.ADXL345):
            raise config.error(
                "adxl345_probe: [%s] is not an ADXL345" % (adxl345_name,)
            )
        self._saved_fan_speeds = {}
        self.stepper_enable = self.printer.load_object(config, "stepper_enable")
        if not hasattr(self.stepper_enable, "set_motors_enable"):
            raise config.error(
                "adxl345_probe needs Klipper v0.14.0 or newer"
                " (stepper_enable.set_motors_enable is missing)"
            )
        # Tap-move state
        self.was_measuring = False
        self._in_multi_probe = False
        # Create an "endstop" object to handle the sensor pin
        ppins = self.printer.lookup_object("pins")
        pin_params = ppins.lookup_pin(probe_pin, can_invert=True, can_pullup=True)
        mcu = pin_params["chip"]
        self.mcu_endstop = mcu.setup_pin("endstop", pin_params)
        # Register commands and callbacks
        self.gcode.register_mux_command(
            "SET_ACCEL_PROBE",
            "CHIP",
            None,
            self.cmd_SET_ACCEL_PROBE,
            desc=self.cmd_SET_ACCEL_PROBE_help,
        )
        self.gcode.register_command(
            "ADXL_TAP_TEST", self.cmd_ADXL_TAP_TEST,
            desc=self.cmd_ADXL_TAP_TEST_help,
        )
        self.gcode.register_command(
            "ADXL_TAP_CALIBRATE", self.cmd_ADXL_TAP_CALIBRATE,
            desc=self.cmd_ADXL_TAP_CALIBRATE_help,
        )
        self.gcode.register_command(
            "ADXL_MEASURE_TRAVEL", self.cmd_ADXL_MEASURE_TRAVEL,
            desc=self.cmd_ADXL_MEASURE_TRAVEL_help,
        )
        self._cal = None
        self.endstops = {}
        if self.enable_x_homing:
            self.endstops["x"] = ADXL345Endstop(self, "x", config)
            ppins.register_chip("adxl_probe_x", self.endstops["x"])
        if self.enable_y_homing:
            self.endstops["y"] = ADXL345Endstop(self, "y", config)
            ppins.register_chip("adxl_probe_y", self.endstops["y"])
        if self.enable_probe:
            self.endstops["z"] = ADXL345Endstop(self, "z", config)
            self.z_probe = ADXL345ZProbe(config, self, self.endstops["z"])
            self.printer.add_object("probe", self.z_probe)
        else:
            # Older configs set z_offset even without a probe, because it
            # used to be required. Accept and ignore it.
            config.getfloat("z_offset", None)
        self.printer.register_event_handler("klippy:connect", self.handle_connect)

    def _log(self, msg):
        logging.info("adxl345_probe: %s", msg)
        if self.debug:
            self.gcode.respond_info("adxl345_probe: %s" % (msg,))

    def handle_connect(self):
        for name in self.disable_fans:
            fan = self.printer.lookup_object(name, None)
            if fan is None:
                raise self.printer.config_error(
                    "adxl345_probe: disable_fans: unknown object '%s'" % (name,)
                )
            if not hasattr(fan, "fan_speed"):
                raise self.printer.config_error(
                    "adxl345_probe: disable_fans: '%s' has no fan_speed;"
                    " only [heater_fan] and [controller_fan] are supported"
                    % (name,)
                )
        dev_id = self.adxl345.read_reg(adxl345.REG_DEVID)
        if dev_id != adxl345.ADXL345_DEV_ID:
            raise self.printer.config_error(
                "adxl345_probe: invalid ADXL345 id (got 0x%02x, expected"
                " 0x%02x). Check the accelerometer wiring."
                % (dev_id, adxl345.ADXL345_DEV_ID)
            )
        self.adxl345.set_reg(REG_INT_ENABLE, 0x00)
        self._program_tap(self.tap_thresh, self.tap_dur, TAP_AXES_XYZ)
        self._detect_vertical_axis()

    def _read_static_accel(self, samples=4):
        # Average of a few readings from the data registers, in mm/s^2
        chip = self.adxl345
        reactor = self.printer.get_reactor()
        scales = (adxl345.SCALE_XY, adxl345.SCALE_XY, adxl345.SCALE_Z)
        sums = [0.0, 0.0, 0.0]
        for _ in range(samples):
            reactor.pause(reactor.monotonic() + 0.01)
            # All six data registers in one burst. Reading them one at a
            # time can mix bytes from different samples (at 3200 Hz a new
            # one arrives every 0.3 ms), which the datasheet warns about.
            params = chip.spi.spi_transfer(
                [REG_DATAX0 | adxl345.REG_MOD_READ | adxl345.REG_MOD_MULTI]
                + [0x00] * 6)
            data = bytearray(params["response"])[1:7]
            for i in range(3):
                raw = data[2 * i] | (data[2 * i + 1] << 8)
                if raw & 0x8000:
                    raw -= 0x10000
                sums[i] += raw * scales[i]
        return [v / samples for v in sums]

    def _detect_vertical_axis(self):
        chip = self.adxl345
        was_measuring = bool(
            chip.read_reg(adxl345.REG_POWER_CTL) & POWER_CTL_MEASURE
        )
        if not was_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, POWER_CTL_MEASURE)
        try:
            reactor = self.printer.get_reactor()
            reactor.pause(reactor.monotonic() + 0.05)
            self.static_accel = self._read_static_accel()
        finally:
            if not was_measuring:
                chip.set_reg(adxl345.REG_POWER_CTL, 0x00)
        strongest = max(range(3), key=lambda i: abs(self.static_accel[i]))
        if abs(self.static_accel[strongest]) >= GRAVITY_AXIS_MIN:
            self.vertical_axis = strongest
        logging.info(
            "adxl345_probe: at rest chip x=%.0f y=%.0f z=%.0f mm/s^2;"
            " gravity axis: %s",
            self.static_accel[0], self.static_accel[1], self.static_accel[2],
            CHIP_AXES[self.vertical_axis] if self.vertical_axis is not None
            else "not found"
        )

    def _tap_axes(self, endstop):
        # Chip axes (indexes) used for this endstop's tap detection
        if endstop.tap_axes is not None:
            return set(endstop.tap_axes)
        return self._tap_axes_auto(endstop.axis)

    def _gravity_warning(self, endstop, axes):
        # X/Y homing on an axis that already sits near the threshold at rest
        if endstop.axis not in "xy" or self.static_accel is None:
            return None
        risky = [i for i in sorted(axes)
                 if abs(self.static_accel[i]) + GRAVITY_WARN_MARGIN
                 >= endstop.tap_thresh]
        if not risky:
            return None
        return (
            "adxl345_probe: WARNING: %s homing uses chip axis %s, which reads"
            " %s mm/s^2 at rest, close to tap_thresh=%.0f. Gravity alone can"
            " trigger it during travel; leave that axis out with tap_axes_%s."
            % (endstop.axis.upper(), _format_tap_axes(risky),
               "/".join("%.0f" % abs(self.static_accel[i]) for i in risky),
               endstop.tap_thresh, endstop.axis)
        )

    def _program_tap(self, tap_thresh, tap_dur, tap_axes_mask):
        # Write everything tap detection depends on. The output data rate
        # matters too: tap duration is sampled at that rate, and the chip
        # keeps whatever rate the last ACCELEROMETER_QUERY/SHAPER_CALIBRATE
        # left behind, so set it explicitly. POWER_CTL is not touched, so a
        # measurement that is already running carries on.
        chip = self.adxl345
        data_format = DATA_FORMAT_FULL_RES
        if self.inverted:
            data_format |= DATA_FORMAT_INT_INVERT
        thresh_reg = _reg_value(tap_thresh, TAP_SCALE)
        dur_reg = _reg_value(tap_dur, DUR_SCALE)
        chip.set_reg(REG_BW_RATE, adxl345.QUERY_RATES[chip.data_rate])
        chip.set_reg(adxl345.REG_DATA_FORMAT, data_format)
        chip.set_reg(REG_INT_MAP, self.int_map)
        chip.set_reg(REG_TAP_AXES, tap_axes_mask)
        chip.set_reg(REG_THRESH_TAP, thresh_reg)
        chip.set_reg(REG_DUR, dur_reg)
        return thresh_reg, dur_reg

    def control_fans(self, disable=True):
        # heater_fan/controller_fan apply fan_speed on their next periodic
        # update (about once a second)
        for name in self.disable_fans:
            fan = self.printer.lookup_object(name)
            if disable:
                # Keep the first saved speed if disabled twice in a row
                self._saved_fan_speeds.setdefault(name, fan.fan_speed)
                fan.fan_speed = 0.0
            elif name in self._saved_fan_speeds:
                fan.fan_speed = self._saved_fan_speeds.pop(name)

    def multi_probe_begin(self):
        self._in_multi_probe = True
        self.control_fans(disable=True)

    def multi_probe_end(self):
        self.control_fans(disable=False)
        self._in_multi_probe = False

    def _try_clear_tap(self):
        # Reading INT_SOURCE clears a latched tap. If it keeps coming back,
        # the threshold is below the machine's background vibration.
        for _ in range(CLEAR_TAP_TRIES):
            if not (self.adxl345.read_reg(REG_INT_SOURCE) & INT_SINGLE_TAP):
                return True
        return False

    def begin_tap_move(self, endstop):
        toolhead = self.printer.lookup_object("toolhead")
        # Enabling a motor jolts the gantry, which can trip the tap detector.
        # Enable the motors first and let them settle before arming.
        stepper_names = [s.get_name() for s in endstop.get_steppers()]
        if (self.stepper_enable.set_motors_enable(stepper_names, True)
                and self.stepper_enable_dwell_time):
            toolhead.dwell(self.stepper_enable_dwell_time)
        endstop.activate_gcode.run_gcode_from_command()
        try:
            if self.log_homing_data:
                # Starting a measurement rewrites DATA_FORMAT and BW_RATE,
                # so it has to happen before the tap registers are written.
                endstop.aclient = self.adxl345.start_internal_client()
            self._arm(endstop, toolhead)
        except Exception:
            # Don't leave the printer in its homing state (e.g. reduced
            # acceleration from activate_gcode) if arming fails
            try:
                self._disarm(toolhead)
            except Exception:
                logging.exception("adxl345_probe: disarm after failed arm")
            self._finish_tap_move(endstop, write_log=False)
            raise

    def _arm(self, endstop, toolhead):
        chip = self.adxl345
        power_ctl = chip.read_reg(adxl345.REG_POWER_CTL)
        self.was_measuring = bool(power_ctl & POWER_CTL_MEASURE)
        axes = self._tap_axes(endstop)
        mask = sum(TAP_AXIS_BITS[i] for i in axes)
        thresh_reg, dur_reg = self._program_tap(
            endstop.tap_thresh, endstop.tap_dur, mask
        )
        self._log(
            "arming %s: tap_thresh=%.0f (THRESH_TAP=0x%02x) tap_dur=%.4f"
            " (DUR=0x%02x) tap_axes=%s (TAP_AXES=0x%02x) rate=%d"
            % (endstop.axis, endstop.tap_thresh, thresh_reg,
               endstop.tap_dur, dur_reg, _format_tap_axes(axes), mask,
               chip.data_rate)
        )
        warning = self._gravity_warning(endstop, axes)
        if warning:
            logging.warning(warning)
            self.gcode.respond_info(warning)
        toolhead.flush_step_generation()
        toolhead.dwell(ADXL345_REST_TIME)
        print_time = toolhead.get_last_move_time()
        clock = chip.mcu.print_time_to_clock(print_time)
        chip.set_reg(REG_INT_ENABLE, 0x00, minclock=clock)
        chip.read_reg(REG_INT_SOURCE)
        chip.set_reg(REG_INT_ENABLE, INT_SINGLE_TAP, minclock=clock)
        if not self.was_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, POWER_CTL_MEASURE, minclock=clock)
        if not self._try_clear_tap():
            raise self.printer.command_error(
                "ADXL345 tap triggered before move, it may be set too sensitive."
            )
        if not self._in_multi_probe:
            self.control_fans(disable=True)

    def _disarm(self, toolhead):
        chip = self.adxl345
        toolhead.dwell(ADXL345_REST_TIME)
        print_time = toolhead.get_last_move_time()
        clock = chip.mcu.print_time_to_clock(print_time)
        chip.set_reg(REG_INT_ENABLE, 0x00, minclock=clock)
        if not self.was_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, 0x00)

    def _wait_for_logger_stop(self, aclient):
        # Klipper's bulk reader drops a finished client on its next batch
        # and, if no clients are left, stops measuring from that timer with
        # an SPI query to the chip. Klipper can't have two SPI queries to
        # the chip in flight at once: the second crashes klippy with
        # KeyError ('spi_transfer_response', oid) in serialhdl. So wait for
        # the reader to let go before any more register access.
        bulk = getattr(self.adxl345, "batch_bulk", None)
        if bulk is None:
            return
        reactor = self.printer.get_reactor()
        deadline = reactor.monotonic() + LOGGER_STOP_TIMEOUT
        handle = aclient.handle_batch
        while True:
            clients = bulk.client_cbs
            # Done once our client is gone and the reader has either
            # stopped or stays running for other clients
            if handle not in clients and (clients or not bulk.is_started):
                return
            now = reactor.monotonic()
            if now >= deadline or self.printer.is_shutdown():
                logging.warning(
                    "adxl345_probe: accelerometer logger still running"
                    " %.1fs after the homing move", LOGGER_STOP_TIMEOUT
                )
                return
            reactor.pause(now + 0.02)

    def _finish_tap_move(self, endstop, write_log=True):
        aclient, endstop.aclient = endstop.aclient, None
        if aclient is not None:
            aclient.finish_measurements()
            if write_log:
                filename = self._log_filename(endstop.axis)
                aclient.write_to_file(filename)
                self.gcode.respond_info("Writing homing data to %s" % (filename,))
            self._wait_for_logger_stop(aclient)
        try:
            endstop.deactivate_gcode.run_gcode_from_command()
        finally:
            if not self._in_multi_probe:
                self.control_fans(disable=False)

    def end_tap_move(self, endstop):
        toolhead = self.printer.lookup_object("toolhead")
        tap_clear = False
        try:
            self._disarm(toolhead)
            # Check before the logger is told to stop, so its shutdown
            # can't overlap these reads (see _wait_for_logger_stop)
            tap_clear = self._try_clear_tap()
        finally:
            self._finish_tap_move(endstop)
        if not tap_clear:
            raise self.printer.command_error(
                "ADXL345 tap triggered after move, it may be set too sensitive."
            )

    def _log_filename(self, axis):
        now = datetime.datetime.now()
        return os.path.join(
            "/tmp", "adxl_homing-%s-%s.csv" % (axis, now.strftime("%Y%m%d_%H%M%S"))
        )

    def _lookup_axis(self, gcmd, axis):
        axis = axis.strip().lower()
        if axis not in self.endstops:
            enabled = ", ".join(a.upper() for a in sorted(self.endstops))
            raise gcmd.error(
                "%s: AXIS=%s is not enabled (enabled: %s)"
                % (gcmd.get_command(), axis.upper(), enabled or "none")
            )
        return self.endstops[axis]

    cmd_ADXL_TAP_TEST_help = (
        "Arm tap detection for an axis without moving and report taps"
        " AXIS=X|Y|Z [DURATION=10]"
    )

    def cmd_ADXL_TAP_TEST(self, gcmd):
        endstop = self._lookup_axis(gcmd, gcmd.get("AXIS"))
        duration = gcmd.get_float("DURATION", 10.0, minval=1.0, maxval=120.0)
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        chip = self.adxl345
        reactor = self.printer.get_reactor()
        pin_mcu = self.mcu_endstop.get_mcu()
        was_measuring = bool(
            chip.read_reg(adxl345.REG_POWER_CTL) & POWER_CTL_MEASURE
        )
        axes = self._tap_axes(endstop)
        mask = sum(TAP_AXIS_BITS[i] for i in axes)
        thresh_reg, dur_reg = self._program_tap(
            endstop.tap_thresh, endstop.tap_dur, mask
        )
        chip.read_reg(REG_INT_SOURCE)
        chip.set_reg(REG_INT_ENABLE, INT_SINGLE_TAP)
        if not was_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, POWER_CTL_MEASURE)
        gcmd.respond_info(
            "ADXL_TAP_TEST %s: tap_thresh=%.0f (THRESH_TAP=0x%02x)"
            " tap_dur=%.4f (DUR=0x%02x) tap_axes=%s. %s Listening for %.0fs;"
            " nothing will move. Tap the toolhead along %s."
            % (endstop.axis.upper(), endstop.tap_thresh, thresh_reg,
               endstop.tap_dur, dur_reg, _format_tap_axes(axes),
               self._describe_static(), duration, endstop.axis.upper())
        )
        warning = self._gravity_warning(endstop, axes)
        if warning:
            gcmd.respond_info(warning)
        taps = pin_hits = 0
        try:
            end_time = reactor.monotonic() + duration
            while not self.printer.is_shutdown():
                now = reactor.monotonic()
                if now >= end_time:
                    break
                # The INT pin stays asserted until INT_SOURCE is read, so
                # sample the pin first, then read (and clear) the source
                pin = self.mcu_endstop.query_endstop(
                    pin_mcu.estimated_print_time(now)
                )
                if chip.read_reg(REG_INT_SOURCE) & INT_SINGLE_TAP:
                    taps += 1
                    pin_hits += 1 if pin else 0
                    gcmd.respond_info(
                        "tap %d: probe_pin %s"
                        % (taps, "triggered" if pin else "did NOT trigger")
                    )
                reactor.pause(now + 0.05)
        finally:
            chip.set_reg(REG_INT_ENABLE, 0x00)
            if not was_measuring:
                chip.set_reg(adxl345.REG_POWER_CTL, 0x00)
        msg = "ADXL_TAP_TEST %s: %d tap(s), probe_pin triggered on %d" % (
            endstop.axis.upper(), taps, pin_hits)
        if taps and pin_hits < taps:
            msg += (". The chip saw taps the probe pin missed: check that"
                    " probe_pin is the MCU pin wired to the int_pin you set.")
        elif not taps:
            msg += (". No taps: tap harder, or lower the threshold with"
                    " SET_ACCEL_PROBE AXIS=%s TAP_THRESH=..." % endstop.axis.upper())
        gcmd.respond_info(msg)

    cmd_ADXL_MEASURE_TRAVEL_help = (
        "Home X or Y, then drive to its far end with tap detection armed and"
        " report how far the axis really travels"
        " AXIS=X|Y [SPEED=<homing_speed>] [COUNT=1]"
    )

    def cmd_ADXL_MEASURE_TRAVEL(self, gcmd):
        axis, endstop, rail, index = self._xy_rail(gcmd)
        self._check_not_printing(gcmd)
        toolhead = self.printer.lookup_object("toolhead")
        hinfo = rail.get_homing_info()
        pos_min, pos_max = rail.get_range()
        max_velocity = toolhead.get_max_velocity()[0]
        speed = gcmd.get_float("SPEED", min(hinfo.speed, max_velocity),
                               minval=5.0, maxval=max_velocity)
        count = gcmd.get_int("COUNT", 1, minval=1, maxval=TRAVEL_MAX_COUNT)
        name = axis.upper()
        home = hinfo.position_endstop
        # The far end is the configured limit opposite the end stop. The
        # move stops there if nothing is hit first, so nothing past the
        # configured limits is ever tried.
        if hinfo.positive_dir:
            far, far_end, limit_name, away = pos_min, "minimum", "position_min", -1.0
        else:
            far, far_end, limit_name, away = pos_max, "maximum", "position_max", 1.0
        homing = self.printer.lookup_object("homing")
        hits = []
        for _ in range(count):
            self.gcode.run_script_from_command("G28 %s" % (name,))
            start = toolhead.get_position()
            target = list(start)
            target[index] = far
            trig = homing.manual_home(
                toolhead, [(endstop, "adxl_probe_" + axis)], target, speed,
                probe_pos=True, triggered=True, check_triggered=False)
            hit = trig[index]
            if abs(hit - far) < TRAVEL_LIMIT_TOLERANCE:
                hits.append(None)
                break
            if abs(hit - start[index]) < TRAVEL_MIN_MOVE:
                raise gcmd.error(
                    "%s: tap triggered at the start of the move to the %s"
                    " end; tap_thresh_%s may be too sensitive for the start"
                    " of a move" % (gcmd.get_command(), far_end, axis))
            hits.append(hit)
            # Back away from the far end
            pos = toolhead.get_position()
            back = list(pos)
            back[index] = pos[index] - away * min(TRAVEL_BACKOFF,
                                                  abs(pos[index] - home))
            toolhead.manual_move(back, TRAVEL_BACKOFF_SPEED)
        toolhead.wait_moves()
        gcmd.respond_info(self._travel_report(
            name, rail, speed, home, far, far_end, limit_name, away, hits))

    def _travel_report(self, name, rail, speed, home, far, far_end,
                       limit_name, away, hits):
        lines = ["ADXL_MEASURE_TRAVEL %s: homed to %.3f (position_endstop),"
                 " then moved toward the %s end at %.0f mm/s"
                 % (name, home, far_end, speed)]
        for i, hit in enumerate(hits):
            if hit is None:
                lines.append("  run %d: no hit before %s %.3f"
                             % (i + 1, limit_name, far))
            else:
                lines.append("  run %d: hit at %.3f, %.2f mm from the end"
                             " stop" % (i + 1, hit, abs(hit - home)))
        configured = abs(far - home)
        found = [h for h in hits if h is not None]
        if not found:
            lines.append(
                "No hit before %s: %s travels at least %.1f mm. Nothing past"
                " [%s] %s was tried; to measure further, raise it for the"
                " test." % (limit_name, name, configured, rail.get_name(),
                            limit_name))
            return "\n".join(lines)
        # The shortest run is the safe one to set a limit from
        nearest = min(found, key=lambda h: abs(h - home))
        travel = abs(nearest - home)
        if len(found) > 1:
            spread = max(found) - min(found)
            lines.append("Travel: %.2f mm (runs agree within %.2f mm)"
                         % (travel, spread))
            if spread > TRAVEL_MARGIN:
                lines.append(
                    "Warning: runs disagree by %.1f mm; one may have stopped"
                    " early on travel vibration, not the end." % (spread,))
        else:
            lines.append("Travel: %.2f mm" % (travel,))
        if travel < TRAVEL_SHORT_RATIO * configured:
            lines.append(
                "Warning: that's much less than the configured %.1f mm. If"
                " the axis really goes further, the tap fired early on"
                " travel vibration; check with COUNT=3." % (configured,))
        lines.append(
            "[%s] %s %.3f allows %.1f mm, %.1f mm more than the axis travels."
            % (rail.get_name(), limit_name, far, configured,
               configured - travel))
        lines.append(
            "Suggested: %s: %.1f (%.0f mm inside the hit, because the trigger"
            " lands slightly past first contact)"
            % (limit_name, nearest - away * TRAVEL_MARGIN, TRAVEL_MARGIN))
        return "\n".join(lines)

    cmd_ADXL_TAP_CALIBRATE_help = (
        "Measure travel vibration and the end-stop hit for X or Y homing,"
        " and recommend tap settings AXIS=X|Y [SPEED=<homing_speed>]"
        " [TRAVEL=<axis length>] [DISTANCE=] [OVERSHOOT=1] [COUNT=]"
    )

    def _xy_rail(self, gcmd):
        # AXIS=X|Y, checked to home on this probe: (axis, endstop, rail,
        # index into toolhead coordinates)
        cmd = gcmd.get_command()
        axis = gcmd.get("AXIS").strip().lower()
        if axis not in ("x", "y"):
            raise gcmd.error("%s: AXIS must be X or Y" % (cmd,))
        endstop = self._lookup_axis(gcmd, axis)
        kin = self.printer.lookup_object("toolhead").get_kinematics()
        rails = getattr(kin, "rails", None)
        index = "xy".index(axis)
        if not rails or len(rails) <= index:
            raise gcmd.error("%s: these kinematics have no %s rail"
                             % (cmd, axis.upper()))
        rail = rails[index]
        stepper_names = [s.get_name() for s in endstop.get_steppers()]
        if rail.get_name() not in stepper_names:
            raise gcmd.error(
                "%s: [%s] doesn't home on this probe; set"
                " endstop_pin: adxl_probe_%s:virtual_endstop"
                % (cmd, rail.get_name(), axis))
        return axis, endstop, rail, index

    def _check_not_printing(self, gcmd):
        print_stats = self.printer.lookup_object("print_stats", None)
        if print_stats is not None:
            state = print_stats.get_status(
                self.printer.get_reactor().monotonic())["state"]
            if state in ("printing", "paused"):
                raise gcmd.error("%s: not while %s"
                                 % (gcmd.get_command(), state))

    def cmd_ADXL_TAP_CALIBRATE(self, gcmd):
        axis, endstop, rail, index = self._xy_rail(gcmd)
        toolhead = self.printer.lookup_object("toolhead")
        hinfo = rail.get_homing_info()
        pos_min, pos_max = rail.get_range()
        sign = 1.0 if hinfo.positive_dir else -1.0
        # Everything is sized from this printer's config: the speed it
        # homes at, its max_velocity, and how far the axis can travel
        room = (hinfo.position_endstop - pos_min if hinfo.positive_dir
                else pos_max - hinfo.position_endstop)
        max_velocity = toolhead.get_max_velocity()[0]
        speed = gcmd.get_float("SPEED", min(hinfo.speed, max_velocity),
                               minval=5.0, maxval=max_velocity)
        overshoot = gcmd.get_float("OVERSHOOT", 1.0, minval=0.2, maxval=3.0)
        if room < CAL_MIN_DISTANCE + overshoot:
            raise gcmd.error(
                "ADXL_TAP_CALIBRATE: %s can only travel %.1f mm from its end"
                " stop; check position_min/position_max"
                % (rail.get_name(), room))
        # TRAVEL: how far the toolhead can really go from the end stop, for
        # when position_min/position_max allow more than the machine does
        travel = gcmd.get_float("TRAVEL", room,
                                minval=CAL_MIN_DISTANCE + overshoot,
                                maxval=room)
        usable = travel - overshoot
        distance = gcmd.get_float("DISTANCE", None, minval=CAL_MIN_DISTANCE,
                                  maxval=usable)
        if distance is None:
            distances = sorted(set(
                round(max(CAL_MIN_DISTANCE, f * usable), 1)
                for f in CAL_SPREAD))
            count = gcmd.get_int("COUNT", 1, minval=1,
                                 maxval=CAL_SPREAD_MAX_COUNT)
        else:
            distances = [distance]
            count = gcmd.get_int("COUNT", 3, minval=1, maxval=CAL_MAX_COUNT)
        self._check_not_printing(gcmd)
        # ACCEPT/ABORT are shared with Klipper's manual probe and bed screw
        # helpers, so only one of them can be waiting at a time
        try:
            self.gcode.register_command(
                "ACCEPT", self.cmd_CAL_ACCEPT, desc="Start ADXL_TAP_CALIBRATE")
        except self.printer.config_error:
            raise gcmd.error(
                "ADXL_TAP_CALIBRATE: another command is waiting for ACCEPT;"
                " finish it or ABORT it first")
        try:
            self.gcode.register_command(
                "ABORT", self.cmd_CAL_ABORT, desc="Cancel ADXL_TAP_CALIBRATE")
        except self.printer.config_error:
            self.gcode.register_command("ACCEPT", None)
            raise gcmd.error(
                "ADXL_TAP_CALIBRATE: another command is waiting for ABORT;"
                " finish it first")
        self._cal = {
            "endstop": endstop, "axis": axis, "index": index, "rail": rail,
            "speed": speed, "distances": distances, "overshoot": overshoot,
            "count": count, "sign": sign, "hinfo": hinfo, "travel": travel,
        }
        self.gcode.run_script_from_command("M84")
        end_name = "maximum" if hinfo.positive_dir else "minimum"
        name = axis.upper()
        if travel < room:
            travel_note = "TRAVEL=%.0f" % (travel,)
        else:
            travel_note = (
                "%.0f mm of travel from [%s] position_min/position_max. If"
                " the toolhead can't really go that far, ABORT and add"
                " TRAVEL=<mm>" % (travel, rail.get_name()))
        gcmd.respond_info(
            "ADXL_TAP_CALIBRATE %s: motors are off and nothing is homed.\n"
            "Push the toolhead by hand firmly against the %s %s end, where"
            " G28 %s stops (position_endstop %.1f). Make sure the nozzle is"
            " clear of the bed, then let go.\n"
            "Run ACCEPT to start, or ABORT to cancel.\n"
            "ACCEPT moves %s %d time(s): out to %s mm from the end, and back"
            " into it at %.0f mm/s, pushing %.1f mm past where you left it."
            " Based on %s. Keep a hand on the emergency stop."
            % (name, name, end_name, name, hinfo.position_endstop, name,
               count * len(distances),
               ", ".join("%.0f" % d for d in distances), speed, overshoot,
               travel_note))

    def _cal_unregister(self):
        self.gcode.register_command("ACCEPT", None)
        self.gcode.register_command("ABORT", None)
        cal, self._cal = self._cal, None
        return cal

    def cmd_CAL_ABORT(self, gcmd):
        cal = self._cal_unregister()
        gcmd.respond_info("ADXL_TAP_CALIBRATE %s cancelled; nothing moved."
                          % (cal["axis"].upper(),))

    def cmd_CAL_ACCEPT(self, gcmd):
        cal = self._cal_unregister()
        runs, samples, accel = self._run_calibration(cal)
        endstop = cal["endstop"]
        reactor = self.printer.get_reactor()
        result = analyze_tap_calibration(
            samples, self.adxl345.axes_map, runs, self.vertical_axis,
            self._tap_axes(endstop), endstop.tap_dur,
            yield_cb=lambda: reactor.pause(reactor.monotonic() + 0.001))
        filename = self._write_calibration_csv(cal, runs, samples, accel)
        gcmd.respond_info(self._calibration_report(cal, result, accel,
                                                   filename, runs))

    def _run_calibration(self, cal):
        toolhead = self.printer.lookup_object("toolhead")
        endstop, index = cal["endstop"], cal["index"]
        speed, sign = cal["speed"], cal["sign"]
        end = cal["hinfo"].position_endstop
        # Klipper thinks the toolhead sits OVERSHOOT short of the end, so
        # moving to position_endstop pushes that far past where it really
        # is, and every move stays inside the axis limits
        contact = end - sign * cal["overshoot"]
        pos = toolhead.get_position()
        pos[index] = contact
        toolhead.set_position(pos, homing_axes=cal["axis"])
        runs = []
        aclient = None
        finished = fans_off = False
        try:
            stepper_names = [s.get_name() for s in endstop.get_steppers()]
            self.stepper_enable.set_motors_enable(stepper_names, True)
            toolhead.dwell(max(self.stepper_enable_dwell_time, CAL_SETTLE))
            endstop.activate_gcode.run_gcode_from_command()
            if not self._in_multi_probe:
                self.control_fans(disable=True)
                fans_off = True
            # activate_gcode may set the homing acceleration; use it, as a
            # real homing move would
            accel = toolhead.get_max_velocity()[1]
            runup = speed * speed / (2.0 * accel)
            needed = runup + CAL_MIN_CRUISE
            distances = cal["distances"]
            if len(distances) == 1 and distances[0] < needed:
                raise self.printer.command_error(
                    "ADXL_TAP_CALIBRATE: at accel %.0f the toolhead needs %.1f"
                    " mm to reach %.0f mm/s; use DISTANCE=%.0f or more"
                    % (accel, runup, speed, math.ceil(needed)))
            if needed > cal["travel"] - cal["overshoot"]:
                raise self.printer.command_error(
                    "ADXL_TAP_CALIBRATE: at accel %.0f the toolhead needs %.1f"
                    " mm to reach %.0f mm/s, more than this axis can travel;"
                    " use a lower SPEED" % (accel, runup, speed))
            # Start points too close to reach full speed move out to the
            # closest one that does
            distances = sorted(set(round(max(d, needed), 1)
                                   for d in distances))
            cal["distances"] = distances
            # Decelerate within the last part of the overshoot, so the
            # toolhead reaches the end at full speed as when homing.
            # minimum_cruise_ratio limits how fast a short move can slow
            # down, so allow for it.
            mcr = getattr(toolhead, "min_cruise_ratio", 0.5)
            stop_accel = (2.0 * speed * speed
                          / (cal["overshoot"] * max(0.05, 1.0 - mcr)))
            aclient = self.adxl345.start_internal_client()
            plan = [d for _ in range(cal["count"]) for d in distances]
            for distance in plan:
                move_time = speed / accel + (distance - runup) / speed
                run = {"speed": speed, "distance": distance}
                away = list(pos)
                away[index] = contact - sign * distance
                toolhead.move(away, speed)
                toolhead.dwell(CAL_SETTLE)
                target = list(pos)
                target[index] = contact
                toolhead.move(target, speed)
                toolhead.register_lookahead_callback(
                    lambda t, run=run, mt=move_time: run.update(
                        contact=t, start=t - mt))
                toolhead.set_max_velocities(None, stop_accel, None, None)
                try:
                    target = list(pos)
                    target[index] = end
                    toolhead.move(target, speed)
                    toolhead.register_lookahead_callback(
                        lambda t, run=run: run.update(end=t))
                finally:
                    toolhead.set_max_velocities(None, accel, None, None)
                toolhead.dwell(CAL_SETTLE)
                runs.append(run)
            toolhead.wait_moves()
            self._wait_for_samples(aclient, runs[-1]["end"] + CAL_SETTLE / 2)
            # get_samples() only returns samples up to the time
            # finish_measurements() records
            aclient.finish_measurements()
            finished = True
            samples = list(aclient.get_samples())
        finally:
            if aclient is not None:
                if not finished:
                    aclient.finish_measurements()
                self._wait_for_logger_stop(aclient)
            try:
                endstop.deactivate_gcode.run_gcode_from_command()
            finally:
                if fans_off:
                    self.control_fans(disable=False)
                # The position Klipper has is made up; don't keep it
                self.gcode.run_script_from_command("M84")
        return runs, samples, accel

    def _wait_for_samples(self, aclient, print_time):
        # Accelerometer data arrives in batches, a little behind the motion
        reactor = self.printer.get_reactor()
        deadline = reactor.monotonic() + CAL_SAMPLE_TIMEOUT
        while True:
            msgs = aclient.msgs
            if msgs and msgs[-1]["data"] and msgs[-1]["data"][-1][0] >= print_time:
                return
            now = reactor.monotonic()
            if now >= deadline or self.printer.is_shutdown():
                logging.warning("adxl345_probe: accelerometer data late")
                return
            reactor.pause(now + 0.05)

    def _write_calibration_csv(self, cal, runs, samples, accel):
        now = datetime.datetime.now()
        filename = os.path.join("/tmp", "adxl_calibrate-%s-%s.csv" % (
            cal["axis"], now.strftime("%Y%m%d_%H%M%S")))
        header = ["# ADXL_TAP_CALIBRATE axis=%s speed=%.1f distance=%s"
                  " overshoot=%.2f accel=%.0f travel=%.1f" % (
                      cal["axis"], cal["speed"],
                      ",".join("%.1f" % d for d in cal["distances"]),
                      cal["overshoot"], accel, cal["travel"])]
        for n, run in enumerate(runs):
            header.append(
                "# run %d: start=%.6f contact=%.6f end=%.6f distance=%.1f" % (
                    n + 1, run["start"], run["contact"], run["end"],
                    run["distance"]))
        header.append("#time,accel_x,accel_y,accel_z")

        def write_impl():
            try:
                os.nice(20)
            except Exception:
                pass
            with open(filename, "w") as f:
                f.write("\n".join(header) + "\n")
                for s in samples:
                    f.write("%.6f,%.6f,%.6f,%.6f\n" % tuple(s[:4]))
        proc = multiprocessing.Process(target=write_impl)
        proc.daemon = True
        proc.start()
        return filename

    def _calibration_report(self, cal, result, accel, filename, runs):
        endstop, axis = cal["endstop"], cal["axis"]
        name = axis.upper()
        lines = ["ADXL_TAP_CALIBRATE %s: %d run(s) at %.0f mm/s, accel %.0f,"
                 " from %s mm" % (name, len(runs), cal["speed"], accel,
                                  ", ".join("%.0f" % d
                                            for d in cal["distances"]))]
        if "error" in result:
            lines.append("  " + result["error"])
            lines.append("Data: %s" % (filename,))
            return "\n".join(lines)
        for i in sorted(result["axes"]):
            a = result["axes"][i]
            if i == result["gravity_axis"]:
                lines.append("  chip %s: gravity axis, not used for X/Y homing"
                             % (CHIP_AXES[i],))
                continue
            lines.append("  chip %s: travel peak %6.0f, weakest end-stop hit"
                         " %6.0f mm/s^2" % (CHIP_AXES[i], a["noise"],
                                            a["impact"]))
        best = result.get("best")
        if best is None:
            used = [a for i, a in result["axes"].items()
                    if i != result["gravity_axis"]]
            noise = max(a["noise"] for a in used) if used else 0.0
            impact = max(a["impact"] for a in used) if used else 0.0
            if impact < 1.2 * noise:
                lines.append(
                    "  No end-stop hit stood out from the travel vibration."
                    " Make sure the toolhead was pressed against the end"
                    " before ACCEPT; if it was, try OVERSHOOT=%.1f."
                    % (min(3.0, cal["overshoot"] * 2),))
            else:
                lines.append(
                    "  No threshold catches the hit without also firing"
                    " during travel. Try a lower SPEED or homing"
                    " acceleration, and check the toolboard is mounted"
                    " rigidly.")
            lines.append("  Settings left unchanged.")
            lines.append("Data: %s" % (filename,))
            return "\n".join(lines)
        lo, hi, rec = best["lo"], best["hi"], best["rec"]
        thresh = int(round(rec * TAP_SCALE))
        axes_str = _format_tap_axes(best["axes"])
        # Per run, on the recommended axes: shows how the travel peak
        # depends on where the move started
        lines.append("  Per run on chip %s (travel peak / hit):" % (axes_str,))
        for n, run in enumerate(runs):
            noise = max(result["axes"][i]["runs"][n][0] for i in best["axes"])
            impact = max(result["axes"][i]["runs"][n][1] for i in best["axes"])
            lines.append("    from %4.0f mm: %6.0f / %6.0f"
                         % (run["distance"], noise, impact))
        lines.append("  tap_axes=%s tap_dur=%.4f works from %.0f to %.0f"
                     " mm/s^2 (%.1fx)" % (axes_str, best["dur"],
                                          lo * TAP_SCALE, hi * TAP_SCALE,
                                          hi / float(lo)))
        if hi / float(lo) < CAL_NARROW_RATIO:
            lines.append("  That range is narrow: expect occasional early"
                         " stops or hard hits. A lower SPEED or homing"
                         " acceleration may widen it.")
        lines.append("  Recommended: tap_thresh_%s %d (%.1fx the lowest value"
                     " that held during travel, %.1fx below the highest that"
                     " caught every hit)"
                     % (axis, thresh, rec / float(lo), hi / float(rec)))
        hinfo = cal["hinfo"]
        if abs(hinfo.speed - cal["speed"]) > 0.5:
            lines.append("  Note: [%s] homing_speed is %.0f, but these are"
                         " for %.0f mm/s. Use the same speed for both."
                         % (cal["rail"].get_name(), hinfo.speed, cal["speed"]))
        if hinfo.retract_dist:
            lines.append("  Note: homing_retract_dist is set, so Klipper homes"
                         " a second time at %.0f mm/s. Check that speed too,"
                         " or set homing_retract_dist: 0."
                         % (hinfo.second_homing_speed,))
        auto_axes = self._tap_axes_auto(axis)
        endstop.tap_thresh = float(thresh)
        endstop.tap_dur = best["dur"]
        endstop.tap_axes = (None if set(best["axes"]) == auto_axes
                            else set(best["axes"]))
        lines.append("Applied until the next restart. To keep it, put this in"
                     " [adxl345_probe]:")
        if endstop.tap_axes is not None:
            lines.append("  tap_axes_%s: %s" % (axis, axes_str))
        lines.append("  tap_thresh_%s: %d" % (axis, thresh))
        lines.append("  tap_dur_%s: %s" % (axis, ("%.4f" % best["dur"])
                                         .rstrip("0")))
        lines.append("Data: %s" % (filename,))
        return "\n".join(lines)

    def _tap_axes_auto(self, axis):
        axes = {0, 1, 2}
        if axis in "xy" and self.vertical_axis is not None:
            axes.discard(self.vertical_axis)
        return axes

    def _describe_static(self):
        if self.static_accel is None:
            return "Resting acceleration not measured yet."
        return "At rest: chip x=%.0f y=%.0f z=%.0f mm/s^2, gravity on %s." % (
            self.static_accel[0], self.static_accel[1], self.static_accel[2],
            "chip " + CHIP_AXES[self.vertical_axis]
            if self.vertical_axis is not None else "no single axis")

    def get_status(self, eventtime):
        status = {
            "tap_thresh": self.tap_thresh, "tap_dur": self.tap_dur,
            "gravity_axis": (CHIP_AXES[self.vertical_axis]
                             if self.vertical_axis is not None else None),
        }
        for axis, endstop in self.endstops.items():
            status[axis] = {"tap_thresh": endstop.tap_thresh,
                            "tap_dur": endstop.tap_dur,
                            "tap_axes": _format_tap_axes(self._tap_axes(endstop))}
        return status

    cmd_SET_ACCEL_PROBE_help = (
        "Set ADXL345 tap settings [AXIS=X|Y|Z] [TAP_THRESH=] [TAP_DUR=]"
        " [TAP_AXES=auto|x,y,z]"
    )

    def cmd_SET_ACCEL_PROBE(self, gcmd):
        axis = gcmd.get("AXIS", None)
        if axis is None:
            targets = [self.endstops[a] for a in sorted(self.endstops)]
        else:
            targets = [self._lookup_axis(gcmd, axis)]
        tap_thresh = gcmd.get_float(
            "TAP_THRESH", None, minval=TAP_SCALE, maxval=MAX_TAP_THRESH
        )
        tap_dur = gcmd.get_float(
            "TAP_DUR", None, above=DUR_SCALE, maxval=MAX_TAP_DUR
        )
        tap_axes_str = gcmd.get("TAP_AXES", None)
        tap_axes = None
        if tap_axes_str is not None:
            tap_axes = _parse_tap_axes(tap_axes_str, gcmd.error)
        if axis is None:
            # Without AXIS, also change the defaults the axes started from
            if tap_thresh is not None:
                self.tap_thresh = tap_thresh
            if tap_dur is not None:
                self.tap_dur = tap_dur
        for endstop in targets:
            if tap_thresh is not None:
                endstop.tap_thresh = tap_thresh
            if tap_dur is not None:
                endstop.tap_dur = tap_dur
            if tap_axes_str is not None:
                endstop.tap_axes = tap_axes
            gcmd.respond_info(
                "adxl345_probe %s: tap_thresh=%.0f tap_dur=%.4f tap_axes=%s%s"
                % (endstop.axis.upper(), endstop.tap_thresh, endstop.tap_dur,
                   _format_tap_axes(self._tap_axes(endstop)),
                   " (auto)" if endstop.tap_axes is None else "")
            )
        if tap_thresh is not None or tap_dur is not None or tap_axes_str:
            gcmd.respond_info(
                "Used from the next homing/probing move. Copy the values to"
                " [adxl345_probe] in printer.cfg to keep them."
            )


def load_config(config):
    return ADXL345Probe(config)
