# ADXL345 tap detection as X/Y homing endstops and as a Z nozzle probe
#
# Original ADXL345 probe by jniebuhr (https://github.com/jniebuhr/adxl345-probe)
# X/Y homing by LynxCrew (https://github.com/LynxCrew/adxl345-probe)
#
# This work is licensed under CC BY-NC-SA 4.0
# (http://creativecommons.org/licenses/by-nc-sa/4.0/).
import datetime
import logging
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
            for i in range(3):
                lo = chip.read_reg(REG_DATAX0 + 2 * i)
                hi = chip.read_reg(REG_DATAX0 + 2 * i + 1)
                raw = (hi << 8) | lo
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
        axes = {0, 1, 2}
        if endstop.axis in "xy" and self.vertical_axis is not None:
            axes.discard(self.vertical_axis)
        return axes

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
