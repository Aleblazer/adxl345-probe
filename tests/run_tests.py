#!/usr/bin/env python3
# Batch-mode regression tests for adxl345_probe.
#
# Runs a real Klipper klippy/ (copied to a temp dir, so the checkout is
# never modified) in batch mode against two simulated MCUs, with the
# ADXL345 replaced by a fake register file (see harness.py). No printer
# or hardware is needed and nothing moves.
#
# usage: tests/run_tests.py [--klipper ~/klipper] [--python PY]
#                           [--dict klipper.dict] [-k NAME] [-v]
#
# --python must have Klipper's requirements installed (pyserial, cffi,
# greenlet, jinja2); on a Klipper host use ~/klippy-env/bin/python.
# Without --dict, Klipper's host-simulator MCU is built once with gcc.
import argparse, os, re, shutil, subprocess, sys, tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(TESTS_DIR)
INSPECT_SECTION = "\n[adxl_probe_inspect]\n"

XY_REGS = {
    # tap_thresh_x 11000 / 612.9 = 17.9 -> 0x12, tap_dur_x 0.01 -> 16
    "x": ("0x12", "0x10"),
    # tap_thresh_y 13000 / 612.9 = 21.2 -> 0x15, tap_dur_y 0.02 -> 32
    "y": ("0x15", "0x20"),
    # tap_thresh_z 9000 / 612.9 = 14.7 -> 0x0f, tap_dur_z 0.015 -> 24
    "z": ("0x0f", "0x18"),
}


class Case:
    def __init__(self, name, cfg, gcode, checks, cfg_edit=None, env=None):
        self.name = name
        self.cfg = cfg
        self.gcode = gcode
        self.checks = checks
        self.cfg_edit = cfg_edit
        self.env = env or {}


def check_clean(log):
    for bad in ("Traceback", "Internal error", "Transition to shutdown",
                "Config error"):
        if bad in log:
            return "unexpected %r in klippy.log" % (bad,)


def expect(*needles):
    def check(log):
        for n in needles:
            if n not in log:
                return "missing %r" % (n,)
    return check


def expect_count(needle, count):
    def check(log):
        found = log.count(needle)
        if found != count:
            return "%r appears %d times, expected %d" % (needle, found, count)
    return check


def expect_armed(axis, regs=None):
    thresh, dur = regs or XY_REGS[axis]

    def check(log):
        found = re.findall(r"adxl345_probe: arming %s: .*\(THRESH_TAP=(0x..)\)"
                           r".*\(DUR=(0x..)\)" % axis, log)
        if not found:
            return "no arming line for %s" % (axis,)
        for got in found:
            if got != (thresh, dur):
                return "axis %s armed with THRESH_TAP=%s DUR=%s, expected %s %s" % (
                    axis, got[0], got[1], thresh, dur)
    return check


def expect_not(*needles):
    def check(log):
        for n in needles:
            if n in log:
                return "unexpected %r" % (n,)
    return check


PRINT_ACCEL = (
    "[gcode_macro _PRINT_ACCEL]\n"
    "gcode:\n"
    "    {action_respond_info(\"ACCEL=%d\" % printer.toolhead.max_accel)}\n"
)


PRINT_STATUS = (
    "[gcode_macro _PRINT_STATUS]\n"
    "gcode:\n"
    "    {% set s = printer.adxl345_probe %}\n"
    "    {action_respond_info(\"STATUS x=%d y=%d\" % (s.x.tap_thresh,"
    " s.y.tap_thresh))}\n"
)


RESPOND_X = (
    "\n[gcode_macro RESPOND_X]\n"
    "gcode:\n"
    "    {action_respond_info(\"TEST %s\" % params.MSG)}\n"
)


def move_adxl345_section_to_end(cfg):
    m = re.search(r"\[adxl345\]\n(?:[^\[\n].*\n)*", cfg)
    return cfg[:m.start()] + cfg[m.end():] + "\n" + m.group(0)


PRINT_STATUS2 = (
    "[gcode_macro _PRINT_STATUS2]\n"
    "gcode:\n"
    "    {% set s = printer.adxl345_probe %}\n"
    "    {action_respond_info(\"STATUS2 gravity=%s x_axes=%s\" % (s.gravity_axis,"
    " s.x.tap_axes))}\n"
)


PRINT_HOMED = (
    "[gcode_macro _PRINT_HOMED]\n"
    "gcode:\n"
    "    {action_respond_info(\"HOMED='%s'\" % printer.toolhead.homed_axes)}\n"
)


def expect_recommended(axis, low, high):
    # The recommended threshold printed for printer.cfg is within [low, high]
    def check(log):
        m = re.search(r"tap_thresh_%s: (\d+)\n" % axis, log)
        if not m:
            return "no recommended tap_thresh_%s" % (axis,)
        value = int(m.group(1))
        if not low <= value <= high:
            return "tap_thresh_%s %d not in [%d, %d]" % (axis, value, low, high)
    return check


def add_option(option):
    def edit(cfg):
        return cfg.replace("[adxl345_probe]\n", "[adxl345_probe]\n%s\n" % option)
    return edit


def build_cases():
    xy = "printer.cfg"
    zp = "printer-zprobe.cfg"
    return [
        Case("xy_homing", xy, "ADXL_PROBE_INSPECT\nG28 X\nG28 Y\n", [
            check_clean,
            expect("INSPECT pin_steppers=stepper_x,stepper_y\n",
                   "INSPECT probe_object=False",
                   "INSPECT axis_x_steppers=stepper_x,stepper_y",
                   "INSPECT axis_y_steppers=stepper_x,stepper_y"),
            expect_count("TEST activate_gcode\n", 2),
            expect_count("TEST deactivate_gcode\n", 2),
            expect_count("adxl345_probe: arming x", 1),
            expect_count("adxl345_probe: arming y", 1),
            expect_armed("x"), expect_armed("y"),
        ]),
        Case("set_accel_probe_live", xy,
             "SET_ACCEL_PROBE AXIS=X TAP_THRESH=20000 TAP_DUR=0.005\n"
             "G28 X\nG28 Y\nSET_ACCEL_PROBE AXIS=Q\nSET_ACCEL_PROBE\n"
             "_PRINT_STATUS\n", [
                 check_clean,
                 # 20000 / 612.9 = 32.6 -> 0x21, 0.005 / 0.000625 = 8
                 expect_armed("x", ("0x21", "0x08")),
                 expect_armed("y"),
                 expect("AXIS=Q is not enabled (enabled: X, Y)",
                        "adxl345_probe X: tap_thresh=20000 tap_dur=0.0050",
                        "adxl345_probe Y: tap_thresh=13000 tap_dur=0.0200",
                        "STATUS x=20000 y=13000"),
             ], cfg_edit=lambda c: c + PRINT_STATUS),
        Case("tap_test_quiet", xy, "ADXL_TAP_TEST AXIS=Y DURATION=1\n", [
            check_clean,
            expect("ADXL_TAP_TEST Y: tap_thresh=13000 (THRESH_TAP=0x15)",
                   "ADXL_TAP_TEST Y: 0 tap(s)", "No taps"),
        ]),
        # Batch mode reads the pin as idle, so latched taps look like a
        # wiring fault, which exercises the diagnostic
        Case("tap_test_pin_missed", xy, "ADXL_TAP_TEST AXIS=X DURATION=1\n", [
            check_clean,
            expect("tap 1: probe_pin did NOT trigger",
                   "check that probe_pin is the MCU pin wired"),
        ], env={"ADXL_FAKE_TAP_LATCHED": "1"}),
        # Nitehawk36 on a vertical mount: gravity on the chip's X axis. The
        # chip compares raw readings (gravity included) to the threshold,
        # so X/Y homing must leave that axis out.
        Case("gravity_axis_excluded", xy, "G28 X\nG28 Y\n_PRINT_STATUS2\n", [
            check_clean,
            expect("gravity axis: x",
                   "arming x: tap_thresh=11000 (THRESH_TAP=0x12)"
                   " tap_dur=0.0100 (DUR=0x10) tap_axes=y,z (TAP_AXES=0x03)",
                   "arming y: tap_thresh=13000 (THRESH_TAP=0x15)"
                   " tap_dur=0.0200 (DUR=0x20) tap_axes=y,z (TAP_AXES=0x03)",
                   "STATUS2 gravity=x x_axes=y,z"),
            expect_not("WARNING"),
        ], cfg_edit=lambda c: c + PRINT_STATUS2,
           env={"ADXL_FAKE_GRAVITY_AXIS": "x"}),
        Case("gravity_axis_default_flat_mount", xy, "G28 X\n", [
            check_clean,
            expect("gravity axis: z", "tap_axes=x,y (TAP_AXES=0x06)"),
        ]),
        Case("gravity_axis_forced_in_warns", xy,
             "G28 X\nSET_ACCEL_PROBE AXIS=X TAP_AXES=y,z\nG28 X\n"
             "SET_ACCEL_PROBE AXIS=X TAP_AXES=auto\nSET_ACCEL_PROBE AXIS=X TAP_AXES=q\n", [
                 check_clean,
                 expect("WARNING: X homing uses chip axis x, which reads 980",
                        "adxl345_probe X: tap_thresh=11000 tap_dur=0.0100 tap_axes=y,z\n",
                        "tap_axes=y,z (auto)",
                        "tap_axes must be 'auto' or a list of x, y, z"),
                 # One armed move with the vertical axis included: logged
                 # once and echoed to the console once
                 expect_count("WARNING: X homing", 2),
             ], cfg_edit=add_option("tap_axes_x: x,y,z"),
             env={"ADXL_FAKE_GRAVITY_AXIS": "x"}),
        Case("per_axis_gcode", xy, "G28 X\nG28 Y\n", [
            check_clean,
            expect_count("TEST activate_x\n", 1),
            expect_count("TEST deactivate_x\n", 1),
            # Y still uses the shared templates
            expect_count("TEST activate_gcode\n", 1),
            expect_count("TEST deactivate_gcode\n", 1),
        ], cfg_edit=lambda c: add_option(
            "activate_gcode_x: RESPOND_X MSG=activate_x\n"
            "deactivate_gcode_x: RESPOND_X MSG=deactivate_x")(c) + RESPOND_X),
        Case("adxl345_section_after_probe", xy, "G28 X\n", [
            check_clean, expect_armed("x"),
        ], cfg_edit=move_adxl345_section_to_end),
        Case("missing_adxl345_section", xy, "", [
            expect("chip 'adxl345' has no [adxl345] section"),
        ], cfg_edit=lambda c: c.replace("[adxl345]\n", "[adxl345 other]\n")),
        Case("disable_fans_unknown", xy, "", [
            expect("disable_fans: unknown object 'heater_fan nope'"),
        ], cfg_edit=add_option("disable_fans: heater_fan nope")),
        Case("disable_fans_wrong_type", xy, "", [
            expect("'fan' has no fan_speed"),
        ], cfg_edit=lambda c: add_option("disable_fans: fan")(c)
           + "\n[fan]\npin: 11\n"),
        Case("legacy_z_offset_ignored", xy, "G28 X\n", [check_clean],
             cfg_edit=add_option("z_offset: 0")),
        Case("homing_override_full_g28", xy, "G28\nG28\nG28\n", [
            check_clean,
            expect_count("adxl345_probe: arming x", 3),
            expect_count("adxl345_probe: arming y", 3),
            expect_count("TEST activate_gcode\n", 6),
        ], cfg_edit=lambda c: c + HOMING_OVERRIDE),
        Case("tap_latched_before_move", xy, "G28 X\n_PRINT_ACCEL\n", [
            expect("ADXL345 tap triggered before move"),
            expect_count("TEST activate_gcode\n", 1),
            expect_count("TEST deactivate_gcode\n", 1),
            expect("ACCEL=3000"),
            expect_not("Transition to shutdown"),
        ], cfg_edit=lambda c: c + PRINT_ACCEL,
           env={"ADXL_FAKE_TAP_LATCHED": "1"}),
        Case("homing_data_log", xy, "G28 X\n", [
            check_clean,
            expect("Writing homing data to /tmp/adxl_homing-x-"),
        ], cfg_edit=add_option("log_homing_data: True")),
        # The crash seen on hardware: with logging on, the logger shuts
        # down from a timer after each move, and its SPI read overlapped
        # the plugin's own reads (KeyError in serialhdl). Many logged
        # moves in a row make the overlap near-certain if it can happen.
        Case("homing_data_log_no_spi_overlap", xy,
             "G28\nG28\nG28\nG28\nG28\nG28 X\nG28 Y\nG28 X\nG28 Y\n", [
                 check_clean,
                 expect_not("FAKE_ADXL concurrent SPI query"),
                 # The test override homes X and Y on every G28
                 expect_count("adxl345_probe: arming x", 9),
                 expect_count("adxl345_probe: arming y", 9),
                 expect_count("Writing homing data to /tmp/adxl_homing-", 18),
             ], cfg_edit=lambda c: add_option("log_homing_data: True")(c)
                + HOMING_OVERRIDE,
             env={"ADXL_FAKE_SPI_LATENCY": "0.05"}),
        # ADXL_TAP_CALIBRATE against a simulated end stop. Gravity on chip
        # x; travel vibration peaks at 80 mm/s^2 per mm/s on chip y, and the
        # wall hits chip y with 20000. The wall sits OVERSHOOT (1 mm) inside
        # the end stop. X homes to its minimum (0) at homing_speed 20, over
        # 300 mm of travel, so by default runs start 10% to 90% of 299 mm out.
        Case("tap_calibrate_x", xy,
             "ADXL_TAP_CALIBRATE AXIS=X\nACCEPT\n_PRINT_STATUS\n_PRINT_HOMED\n"
             "G28 X\n", [
                 check_clean,
                 expect("Push the toolhead by hand firmly against the X minimum",
                        "ACCEPT moves X 5 time(s): out to 30, 90, 150, 209, 269"
                        " mm from the end, and back into it at 20 mm/s, pushing"
                        " 1.0 mm past",
                        "Based on 300 mm of travel from [stepper_x]"
                        " position_min/position_max",
                        "ADXL_TAP_CALIBRATE X: 5 run(s) at 20 mm/s, accel 1500,"
                        " from 30, 90, 150, 209, 269 mm",
                        "chip x: gravity axis",
                        "tap_axes=y tap_dur=",
                        "Per run on chip y (travel peak / hit):\n"
                        "    from   30 mm:",
                        "    from  269 mm:",
                        "Applied until the next restart",
                        "tap_axes_x: y\n",
                        "Data: /tmp/adxl_calibrate-x-",
                        "HOMED=''"),
                 # Travel peak 1600 at 20 mm/s, hit 20000; at most 1.75x the
                 # travel limit
                 expect_recommended("x", 1800, 3300),
                 expect_count("TEST activate_gcode\n", 2),
                 expect_count("TEST deactivate_gcode\n", 2),
                 # The next G28 X uses the new values
                 expect("tap_axes=y (TAP_AXES=0x02)"),
                 expect_not("Note: homing_retract_dist",
                            "Note: [stepper_x] homing_speed"),
             ], cfg_edit=lambda c: c + PRINT_STATUS + PRINT_HOMED,
             env={"ADXL_FAKE_GRAVITY_AXIS": "x", "ADXL_FAKE_WALL": "x<1"}),
        # Y homes to its maximum (300). One fixed start point, faster than
        # homing_speed: 8000 of travel vibration.
        Case("tap_calibrate_y_fixed_distance", xy,
             "ADXL_TAP_CALIBRATE AXIS=Y SPEED=100 DISTANCE=30 COUNT=1\n"
             "ACCEPT\n", [
                 check_clean,
                 expect("Push the toolhead by hand firmly against the Y maximum",
                        "1 run(s) at 100 mm/s, accel 1500, from 30 mm",
                        "Note: [stepper_y] homing_speed is 20, but these are"
                        " for 100 mm/s"),
                 expect_recommended("y", 8000, 15000),
             ], env={"ADXL_FAKE_GRAVITY_AXIS": "x",
                     "ADXL_FAKE_WALL": "y>299"}),
        # TRAVEL caps the spread. At 300 mm/s and accel 1500 the toolhead
        # needs 31 mm to reach speed, so the 20 and 30 mm start points move
        # out to 31.
        Case("tap_calibrate_travel_cap", xy,
             "ADXL_TAP_CALIBRATE AXIS=Y SPEED=300 TRAVEL=100\nACCEPT\n", [
                 check_clean,
                 expect("out to 20, 30, 50, 69, 89 mm from the end",
                        "Based on TRAVEL=100",
                        "4 run(s) at 300 mm/s, accel 1500, from 31, 50, 69,"
                        " 89 mm"),
                 expect_recommended("y", 6000, 13000),
             ], env={"ADXL_FAKE_GRAVITY_AXIS": "x", "ADXL_FAKE_WALL": "y>299",
                     "ADXL_FAKE_NOISE": "20"}),
        Case("tap_calibrate_no_contact", xy,
             "ADXL_TAP_CALIBRATE AXIS=X DISTANCE=30 COUNT=1\nACCEPT\n"
             "_PRINT_STATUS\n", [
                 check_clean,
                 expect("No end-stop hit stood out", "try OVERSHOOT=2.0",
                        "Settings left unchanged", "STATUS x=11000 y=13000"),
             ], cfg_edit=lambda c: c + PRINT_STATUS,
             env={"ADXL_FAKE_GRAVITY_AXIS": "x", "ADXL_FAKE_WALL": "none"}),
        Case("tap_calibrate_abort", xy,
             "ADXL_TAP_CALIBRATE AXIS=X\nADXL_TAP_CALIBRATE AXIS=Y\nABORT\n"
             "ACCEPT\n", [
                 check_clean,
                 expect("another command is waiting for ACCEPT",
                        "ADXL_TAP_CALIBRATE X cancelled; nothing moved",
                        'Unknown command:"ACCEPT"'),
                 expect_not("TEST activate_gcode\n"),
             ]),
        # Limits come from the printer: max_velocity 300, 300 mm of X travel
        Case("tap_calibrate_validation", xy,
             "ADXL_TAP_CALIBRATE AXIS=Z\n"
             "ADXL_TAP_CALIBRATE AXIS=X DISTANCE=300\n"
             "ADXL_TAP_CALIBRATE AXIS=X SPEED=400\n"
             "ADXL_TAP_CALIBRATE AXIS=X TRAVEL=400\n"
             "ADXL_TAP_CALIBRATE AXIS=X SPEED=300 DISTANCE=20\nACCEPT\n"
             "ADXL_TAP_CALIBRATE AXIS=X SPEED=300 TRAVEL=25\nACCEPT\n"
             "_PRINT_ACCEL\n_PRINT_HOMED\n", [
                 check_clean,
                 expect("AXIS must be X or Y",
                        "DISTANCE must have maximum of 299.0",
                        "SPEED must have maximum of 300.0",
                        "TRAVEL must have maximum of 300.0",
                        # 300^2 / (2 * 1500) = 30 mm to reach full speed
                        "needs 30.0 mm to reach 300 mm/s; use DISTANCE=31",
                        "more than this axis can travel; use a lower SPEED",
                        "ACCEL=3000", "HOMED=''"),
                 expect_count("TEST deactivate_gcode\n", 2),
             ], cfg_edit=lambda c: c + PRINT_ACCEL + PRINT_HOMED,
             env={"ADXL_FAKE_GRAVITY_AXIS": "x", "ADXL_FAKE_WALL": "x<1"}),
        # ADXL_MEASURE_TRAVEL: X homes to its minimum (0), and the far end
        # is a wall at 280, 20 mm short of position_max 300
        Case("measure_travel_x", xy, "ADXL_MEASURE_TRAVEL AXIS=X COUNT=2\n"
             "_PRINT_HOMED\n", [
                 check_clean,
                 expect("ADXL_MEASURE_TRAVEL X: homed to 0.000"
                        " (position_endstop), then moved toward the maximum"
                        " end at 20 mm/s",
                        "  run 1: hit at 280.0",
                        "  run 2: hit at 280.0",
                        "Travel: 280.0",
                        "[stepper_x] position_max 300.000 allows 300.0 mm,"
                        " 20.0 mm more than the axis travels.",
                        "Suggested: position_max: 278.0",
                        "HOMED='x'"),
                 expect_count("adxl345_probe: arming x", 4),
                 expect_count("TEST deactivate_gcode\n", 4),
                 expect_not("Warning:"),
             ], cfg_edit=lambda c: c + PRINT_HOMED,
             env={"ADXL_FAKE_WALL": "x<0.5,x>280"}),
        # Y homes to its maximum (300); the far end is a wall at 12.5
        Case("measure_travel_y", xy, "ADXL_MEASURE_TRAVEL AXIS=Y\n", [
            check_clean,
            expect("moved toward the minimum end at 20 mm/s",
                   "  run 1: hit at 12.",
                   "Travel: 287.",
                   "[stepper_y] position_min 0.000 allows 300.0 mm,",
                   "Suggested: position_min: 14."),
        ], env={"ADXL_FAKE_WALL": "y>299.5,y<12.5"}),
        Case("measure_travel_no_hit", xy,
             "ADXL_MEASURE_TRAVEL AXIS=X COUNT=3\n", [
                 check_clean,
                 expect("  run 1: no hit before position_max 300.000",
                        "No hit before position_max: X travels at least"
                        " 300.0 mm. Nothing past [stepper_x] position_max"
                        " was tried"),
                 expect_not("run 2:", "Suggested:"),
                 expect_count("adxl345_probe: arming x", 2),
             ], env={"ADXL_FAKE_WALL": "x<0.5"}),
        # A wall 30 mm out looks like an axis far shorter than configured
        Case("measure_travel_short", xy, "ADXL_MEASURE_TRAVEL AXIS=X\n", [
            check_clean,
            expect("Travel: 30.0",
                   "Warning: that's much less than the configured 300.0 mm"),
        ], env={"ADXL_FAKE_WALL": "x<0.5,x>30"}),
        Case("measure_travel_validation", xy,
             "ADXL_MEASURE_TRAVEL AXIS=Z\n"
             "ADXL_MEASURE_TRAVEL AXIS=X SPEED=1000\n"
             "ADXL_MEASURE_TRAVEL AXIS=X COUNT=6\n", [
                 expect("ADXL_MEASURE_TRAVEL: AXIS must be X or Y",
                        "Error on 'ADXL_MEASURE_TRAVEL AXIS=X SPEED=1000':"
                        " SPEED must have maximum of 300.0",
                        "COUNT must have maximum of 5"),
                 expect_not("arming x"),
             ]),
        Case("z_probe", zp,
             "ADXL_PROBE_INSPECT\nG28\nPROBE\nG1 Z5\nPROBE_ACCURACY SAMPLES=2\n", [
                 check_clean,
                 expect("INSPECT pin_steppers=stepper_x,stepper_y,stepper_z\n",
                        "INSPECT probe_object=True",
                        "probe accuracy results"),
                 expect_armed("x"), expect_armed("y"), expect_armed("z"),
                 # G28 Z (1) + PROBE samples=3 + PROBE_ACCURACY 2
                 expect_count("adxl345_probe: arming z", 6),
             ]),
    ]


HOMING_OVERRIDE = """
[homing_override]
axes: xyz
set_position_z: 0
gcode:
    G90
    G0 Z5 F600
    G28 X
    G91
    G0 X10 F3000
    G90
    G28 Y
    G91
    G0 Y-10 F3000
    G90
    G0 X150 Y150 F6000
    G28 Z
"""


def build_dict(klipper, workdir):
    out = os.path.join(workdir, "simu-out") + "/"
    kconfig = os.path.join(workdir, "simu.config")
    shutil.copy(os.path.join(klipper, "test", "configs", "hostsimulator.config"),
                kconfig)
    args = ["make", "-C", klipper, "KCONFIG_CONFIG=" + kconfig, "OUT=" + out]
    subprocess.check_call(args + ["olddefconfig"], stdout=subprocess.DEVNULL)
    subprocess.check_call(args + ["-j4"], stdout=subprocess.DEVNULL)
    return os.path.join(out, "klipper.dict")


def run_case(case, python, klippy, dictfile, workdir, verbose):
    cfg = open(os.path.join(TESTS_DIR, case.cfg)).read() + INSPECT_SECTION
    if case.cfg_edit is not None:
        cfg = case.cfg_edit(cfg)
    base = os.path.join(workdir, case.name)
    with open(base + ".cfg", "w") as f:
        f.write(cfg)
    with open(base + ".gcode", "w") as f:
        f.write(case.gcode)
    logfile = base + ".log"
    env = dict(os.environ, **case.env)
    args = [python, os.path.join(TESTS_DIR, "harness.py"), klippy,
            base + ".cfg", "-i", base + ".gcode", "-o", base + ".serial",
            "-d", dictfile, "-d", "nitehawk=" + dictfile, "-l", logfile]
    res = subprocess.run(args, env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT)
    log = open(logfile).read() if os.path.exists(logfile) else ""
    log += res.stdout.decode(errors="replace")
    errors = [e for e in (c(log) for c in case.checks) if e]
    if verbose or errors:
        sys.stdout.write("---- %s log: %s\n" % (case.name, logfile))
    for path in re.findall(r"Writing homing data to (\S+)", log):
        if path.startswith("/tmp/adxl_homing-") and os.path.exists(path):
            os.remove(path)
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--klipper", default=os.path.expanduser("~/klipper"))
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--dict", default=None)
    ap.add_argument("-k", dest="only", default=None)
    ap.add_argument("-v", dest="verbose", action="store_true")
    ap.add_argument("--keep", action="store_true",
                    help="keep the temp dir with configs and logs")
    opts = ap.parse_args()
    klipper = os.path.abspath(os.path.expanduser(opts.klipper))
    workdir = tempfile.mkdtemp(prefix="adxl345_probe_tests-")
    # Private copy of klippy/ with the plugin linked in
    klippy = os.path.join(workdir, "klippy")
    shutil.copytree(os.path.join(klipper, "klippy"), klippy, symlinks=True,
                    ignore=shutil.ignore_patterns("__pycache__"))
    extras = os.path.join(klippy, "extras")
    for name in ("adxl345_probe.py", "adxl_probe_inspect.py"):
        dst = os.path.join(extras, name)
        if os.path.lexists(dst):
            os.remove(dst)
    os.symlink(os.path.join(REPO_DIR, "adxl345_probe.py"),
               os.path.join(extras, "adxl345_probe.py"))
    os.symlink(os.path.join(TESTS_DIR, "adxl_probe_inspect.py"),
               os.path.join(extras, "adxl_probe_inspect.py"))
    dictfile = opts.dict or build_dict(klipper, workdir)
    failed = 0
    cases = [c for c in build_cases() if not opts.only or opts.only in c.name]
    for case in cases:
        errors = run_case(case, opts.python, klippy, dictfile, workdir,
                          opts.verbose)
        status = "FAIL" if errors else "ok"
        sys.stdout.write("%-28s %s\n" % (case.name, status))
        for e in errors:
            sys.stdout.write("    %s\n" % (e,))
        failed += bool(errors)
    if failed or opts.keep:
        sys.stdout.write("logs kept in %s\n" % (workdir,))
    else:
        shutil.rmtree(workdir)
    sys.stdout.write("%d/%d passed\n" % (len(cases) - failed, len(cases)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
