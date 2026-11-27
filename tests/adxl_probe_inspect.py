# Test-only Klipper module. The test runner links it into klippy/extras
# alongside adxl345_probe.py; it is never installed on a printer.
#
# [adxl_probe_inspect] adds ADXL_PROBE_INSPECT, which reports the plugin's
# internal wiring so the batch tests can assert on it without hardware.


class ADXLProbeInspect:
    def __init__(self, config):
        self.printer = config.get_printer()
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("ADXL_PROBE_INSPECT", self.cmd_INSPECT)

    def cmd_INSPECT(self, gcmd):
        aprobe = self.printer.lookup_object("adxl345_probe")
        names = sorted(s.get_name() for s in aprobe.mcu_endstop.get_steppers())
        gcmd.respond_info("INSPECT pin_steppers=%s" % (",".join(names),))
        has_probe = self.printer.lookup_object("probe", None) is not None
        gcmd.respond_info("INSPECT probe_object=%s" % (has_probe,))
        ppins = self.printer.lookup_object("pins")
        for axis in "xyz":
            chip = ppins.chips.get("adxl_probe_" + axis)
            if chip is None:
                continue
            snames = sorted(s.get_name() for s in chip.get_steppers())
            gcmd.respond_info(
                "INSPECT axis_%s_steppers=%s" % (axis, ",".join(snames))
            )


def load_config(config):
    return ADXLProbeInspect(config)
