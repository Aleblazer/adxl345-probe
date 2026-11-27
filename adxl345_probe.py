import datetime
import os

from . import probe, adxl345

REG_THRESH_TAP = 0x1D
REG_DUR = 0x21
REG_INT_MAP = 0x2F
REG_TAP_AXES = 0x2A
REG_INT_ENABLE = 0x2E
REG_INT_SOURCE = 0x30

DUR_SCALE = 0.000625  # 0.625 msec / LSB
TAP_SCALE = 0.0625 * adxl345.FREEFALL_ACCEL  # 62.5mg/LSB * Earth gravity in mm/s**2

ADXL345_REST_TIME = 0.1


# Per-axis endstop. Each homing rail gets its own instance, so Klipper's
# HomingMove reports exactly which axis is homing. All instances forward
# the MCU_endstop calls to the one shared probe pin. Only one axis homes
# at a time, so sharing the pin's trsync is safe.
#
# This class deliberately has no get_position_endstop(): current Klipper
# treats any endstop that has one as a "probe:z_virtual_endstop" and
# would try to home the rail through the probe API.
class ADXL345Endstop:
    def __init__(self, adxl345probe, axis):
        self.adxl345probe = adxl345probe
        self.printer = adxl345probe.printer
        self.axis = axis
        self.mcu_endstop = adxl345probe.mcu_endstop
        self.steppers = []
        self.stepper_enable = self.printer.load_object(
            self.adxl345probe.config, "stepper_enable"
        )
        self.gcode = self.printer.lookup_object("gcode")
        self.aclient = None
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

    def handle_homing_move_begin(self, hmove):
        if self not in hmove.get_mcu_endstops():
            return

        # Enabling a motor jolts the gantry, which can trip the tap detector.
        # Enable the motors first and let them settle before arming.
        stepper_names = [s.get_name() for s in self.get_steppers()]
        if self.stepper_enable.set_motors_enable(stepper_names, True):
            self.printer.lookup_object("toolhead").dwell(
                self.adxl345probe.stepper_enable_dwell_time
            )

        self.adxl345probe.init_adxl(self.axis)
        if self.adxl345probe.log_homing_data:
            self.aclient = self.adxl345probe.adxl345.start_internal_client()

        self.adxl345probe.probe_prepare(hmove, axis=self.axis)

    def handle_homing_move_end(self, hmove):
        if self not in hmove.get_mcu_endstops():
            return

        if self.adxl345probe.log_homing_data:
            self.aclient.finish_measurements()
            raw_name = self.get_filename()
            self.aclient.write_to_file(raw_name)
            self.gcode.respond_info("Writing homing data to %s file" % raw_name)
        self.adxl345probe.probe_finish(hmove, axis=self.axis)

    def get_filename(self):
        name = "adxl_homing-"
        time = datetime.datetime.now()
        return os.path.join("/tmp", name + time.strftime("%Y-%m-%d_%H:%M:%S") + ".csv")


# Z probe built from Klipper's own probe helpers, the same way bltouch.py
# and smart_effector.py do it. The Z ADXL345Endstop is the mcu_probe, so
# every probing move goes through the same homing hooks as X and Y.
class ADXL345ZProbe:
    def __init__(self, config, adxl345probe, mcu_probe):
        if not hasattr(probe, "DescendToEndstopHelper"):
            raise config.error(
                "adxl345_probe: enable_probe needs Klipper from May 2026 or"
                " newer (probe.DescendToEndstopHelper is missing). Update"
                " Klipper or set enable_probe: False."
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
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.activate_gcode = gcode_macro.load_template(config, "activate_gcode", "")
        self.deactivate_gcode = gcode_macro.load_template(
            config, "deactivate_gcode", ""
        )
        int_pin = config.get("int_pin").strip()
        self.inverted = False
        self.is_measuring = False
        self._in_multi_probe = False
        if int_pin.startswith("!"):
            self.inverted = True
            int_pin = int_pin[1:].strip()
        if int_pin != "int1" and int_pin != "int2":
            raise config.error("int_pin must specify one of int1 or int2 pins")
        probe_pin = config.get("probe_pin")
        adxl345_name = config.get("chip", "adxl345")
        self.int_map = 0x40 if int_pin == "int2" else 0x0
        self.tap_thresh = config.getfloat(
            "tap_thresh", 5000, minval=TAP_SCALE, maxval=100000.0
        )
        self.tap_thresh_x = self.tap_thresh
        self.tap_thresh_y = self.tap_thresh
        self.tap_thresh_z = self.tap_thresh
        self.tap_dur = config.getfloat("tap_dur", 0.01, above=DUR_SCALE, maxval=0.1)
        self.tap_dur_x = self.tap_dur
        self.tap_dur_y = self.tap_dur
        self.tap_dur_z = self.tap_dur
        self.disable_fans = [
            fan.strip() for fan in config.get("disable_fans", "").split(",") if fan
        ]

        self.adxl345 = self.printer.lookup_object(adxl345_name)
        self.next_cmd_time = self.action_end_time = 0.0
        # Create an "endstop" object to handle the sensor pin
        ppins = self.printer.lookup_object("pins")
        pin_params = ppins.lookup_pin(probe_pin, can_invert=True, can_pullup=True)
        mcu = pin_params["chip"]
        self.mcu_endstop = mcu.setup_pin("endstop", pin_params)
        self.enable_x_homing = config.getboolean("enable_x_homing", False)
        self.enable_y_homing = config.getboolean("enable_y_homing", False)
        self.enable_probe = config.getboolean("enable_probe", True)
        self.log_homing_data = config.getboolean("log_homing_data", False)
        self.stepper_enable_dwell_time = config.getfloat(
            "stepper_enable_dwell_time", 0.1
        )
        # Register commands and callbacks
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_mux_command(
            "SET_ACCEL_PROBE",
            "CHIP",
            None,
            self.cmd_SET_ACCEL_PROBE,
            desc=self.cmd_SET_ACCEL_PROBE_help,
        )
        if self.enable_probe:
            self.tap_thresh_z = config.getfloat(
                "tap_thresh_z", self.tap_thresh, minval=TAP_SCALE, maxval=100000.0
            )
            self.tap_dur_z = config.getfloat(
                "tap_dur_z", self.tap_dur, above=DUR_SCALE, maxval=0.1
            )
            self.z_probe = ADXL345ZProbe(config, self, ADXL345Endstop(self, "z"))
            self.printer.add_object("probe", self.z_probe)
        else:
            # Older configs set z_offset even without a probe, because it
            # used to be required. Accept and ignore it.
            config.getfloat("z_offset", None)
        if self.enable_x_homing:
            x_endstop = ADXL345Endstop(self, "x")
            ppins.register_chip("adxl_probe_x", x_endstop)

            self.tap_thresh_x = config.getfloat(
                "tap_thresh_x", self.tap_thresh, minval=TAP_SCALE, maxval=100000.0
            )
            self.tap_dur_x = config.getfloat(
                "tap_dur_x", self.tap_dur, above=DUR_SCALE, maxval=0.1
            )
        if self.enable_y_homing:
            y_endstop = ADXL345Endstop(self, "y")
            ppins.register_chip("adxl_probe_y", y_endstop)

            self.tap_thresh_y = config.getfloat(
                "tap_thresh_y", self.tap_thresh, minval=TAP_SCALE, maxval=100000.0
            )
            self.tap_dur_y = config.getfloat(
                "tap_dur_y", self.tap_dur, above=DUR_SCALE, maxval=0.1
            )
        self.printer.register_event_handler("klippy:connect", self.init_adxl)

    def init_adxl(self, axis=None):
        tap_thresh = self.tap_thresh
        tap_dur = self.tap_dur
        if axis == "x":
            tap_thresh = self.tap_thresh_x
            tap_dur = self.tap_dur_x
        elif axis == "y":
            tap_thresh = self.tap_thresh_y
            tap_dur = self.tap_dur_y
        elif axis == "z":
            tap_thresh = self.tap_thresh_z
            tap_dur = self.tap_dur_z
        chip = self.adxl345
        chip.set_reg(adxl345.REG_POWER_CTL, 0x00)
        chip.set_reg(adxl345.REG_DATA_FORMAT, 0x0B)
        if self.inverted:
            chip.set_reg(adxl345.REG_DATA_FORMAT, 0x2B)
        chip.set_reg(REG_INT_MAP, self.int_map)
        chip.set_reg(REG_TAP_AXES, 0x7)
        chip.set_reg(REG_THRESH_TAP, int(tap_thresh / TAP_SCALE))
        chip.set_reg(REG_DUR, int(tap_dur / DUR_SCALE))

    def control_fans(self, disable=True):
        for fan in self.disable_fans:
            fan = self.printer.lookup_object(fan)
            if disable:
                fan._fan_speed = fan.fan_speed
                fan.fan_speed = 0
            else:
                fan.fan_speed = fan._fan_speed
                fan._fan_speed = 0

    def multi_probe_begin(self):
        self._in_multi_probe = True
        self.control_fans(disable=True)

    def multi_probe_end(self):
        self.control_fans(disable=False)
        self._in_multi_probe = False

    def _try_clear_tap(self):
        chip = self.adxl345
        tries = 8
        while tries > 0:
            val = chip.read_reg(REG_INT_SOURCE)
            if not (val & 0x40):
                return True
            tries -= 1
        return False

    def probe_prepare(self, hmove, axis="z"):
        self.init_adxl(axis)
        self.activate_gcode.run_gcode_from_command()
        chip = self.adxl345
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.flush_step_generation()
        toolhead.dwell(ADXL345_REST_TIME)
        print_time = toolhead.get_last_move_time()
        clock = self.adxl345.mcu.print_time_to_clock(print_time)
        chip.set_reg(REG_INT_ENABLE, 0x00, minclock=clock)
        chip.read_reg(REG_INT_SOURCE)
        chip.set_reg(REG_INT_ENABLE, 0x40, minclock=clock)
        self.is_measuring = chip.read_reg(adxl345.REG_POWER_CTL) == 0x08
        if not self.is_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, 0x08, minclock=clock)
        if not self._try_clear_tap():
            raise self.printer.command_error(
                "ADXL345 tap triggered before move, it may be set too sensitive."
            )
        if axis != "z" or not self._in_multi_probe:
            self.control_fans(disable=True)

    def probe_finish(self, hmove, axis="z"):
        chip = self.adxl345
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.dwell(ADXL345_REST_TIME)
        print_time = toolhead.get_last_move_time()
        clock = chip.mcu.print_time_to_clock(print_time)
        chip.set_reg(REG_INT_ENABLE, 0x00, minclock=clock)
        if not self.is_measuring:
            chip.set_reg(adxl345.REG_POWER_CTL, 0x00)
        self.deactivate_gcode.run_gcode_from_command()
        if not self._try_clear_tap():
            raise self.printer.command_error(
                "ADXL345 tap triggered after move, it may be set too sensitive."
            )
        if axis != "z" or not self._in_multi_probe:
            self.control_fans(disable=False)
        # self.init_adxl()

    cmd_SET_ACCEL_PROBE_help = "Configure ADXL345 parameters related to probing"

    def cmd_SET_ACCEL_PROBE(self, gcmd):
        chip = self.adxl345
        self.tap_thresh = gcmd.get_float(
            "TAP_THRESH", self.tap_thresh, minval=TAP_SCALE, maxval=100000.0
        )
        self.tap_dur = gcmd.get_float(
            "TAP_DUR", self.tap_dur, above=DUR_SCALE, maxval=0.1
        )
        chip.set_reg(REG_THRESH_TAP, int(self.tap_thresh / TAP_SCALE))
        chip.set_reg(REG_DUR, int(self.tap_dur / DUR_SCALE))


def load_config(config):
    return ADXL345Probe(config)
