#!/usr/bin/env python3
# Run Klipper in batch mode with a fake ADXL345.
#
# Klipper's batch mode (klippy.py -i gcode -o out -d dict) talks to no
# hardware, so every query command returns zeros. The stock ADXL345 code
# reads each register back after writing it and would fail. This script
# patches the ADXL345 class so that:
#
# - registers live in an in-memory register file, and every write is
#   logged to klippy.log;
# - each register read takes a few milliseconds, like a real SPI round
#   trip, and two reads in flight at once raise an error. On a real
#   printer that overlap crashes klippy with a KeyError in serialhdl,
#   because both queries wait on the same (spi_transfer_response, oid).
# - bulk measurements produce a sample every batch, so finished clients
#   are removed and the reader stops from Klipper's timer, as it does on
#   hardware. Stopping does the same SPI work as the real one, but skips
#   the MCU acknowledgement that batch mode can't provide.
#
# The patched class is then used by an unmodified klippy.py.
#
# usage: harness.py <klipper/klippy dir> [klippy.py args...]
#
# Environment:
#   ADXL_FAKE_TAP_LATCHED=1  INT_SOURCE always reports a single tap, to
#                            exercise the "triggered before move" path.
#   ADXL_FAKE_GRAVITY_AXIS=a Chip axis (x, y or z; default z) whose data
#                            registers read +1 g, as at rest.
#   ADXL_FAKE_SPI_LATENCY=s  Seconds per register read (default 0.003).
#                            Batch mode runs moves far faster than real
#                            time, so a longer read is what lets Klipper's
#                            bulk-sensor timer fire while reads are in
#                            flight, as it does on a printer.
#   ADXL_FAKE_WALL=x<0.5     Simulate an end stop, for ADXL_TAP_CALIBRATE:
#                            measurements are made up from the toolhead's
#                            planned motion. Travel shakes chip y and z in
#                            proportion to speed (ADXL_FAKE_NOISE per
#                            mm/s, default 80), and crossing the wall (here
#                            x below 0.5) hits chip y with a 4 ms pulse of
#                            ADXL_FAKE_IMPACT mm/s^2 (default 20000).
#   ADXL_FAKE_WALL=none      The same vibration with no wall to hit.
import logging, math, os, runpy, sys

klippy_dir = os.path.abspath(sys.argv[1])
sys.argv = [os.path.join(klippy_dir, "klippy.py")] + sys.argv[2:]
sys.path.insert(0, klippy_dir)

import extras.adxl345 as adxl345  # noqa: E402

REG_DEVID = 0x00
REG_INT_SOURCE = 0x30
ADXL345_DEV_ID = 0xE5
SPI_LATENCY = float(os.environ.get("ADXL_FAKE_SPI_LATENCY", "0.003"))
tap_latched = os.environ.get("ADXL_FAKE_TAP_LATCHED") == "1"
gravity_axis = "xyz".index(os.environ.get("ADXL_FAKE_GRAVITY_AXIS", "z"))
REG_DATAX0 = 0x32


def data_reg(reg):
    # Little-endian 16-bit readings: +1 g on the gravity axis, 0 elsewhere
    axis, high = divmod(reg - REG_DATAX0, 2)
    scale = adxl345.SCALE_Z if axis == 2 else adxl345.SCALE_XY
    raw = int(round(adxl345.FREEFALL_ACCEL / scale)) if axis == gravity_axis else 0
    raw &= 0xFFFF
    return (raw >> 8) if high else (raw & 0xFF)
registers = {}
spi_busy = [False]
measuring = set()


def fake_read_reg(self, reg):
    if spi_busy[0]:
        msg = ("FAKE_ADXL concurrent SPI query (reg 0x%02x): on hardware this"
               " is KeyError ('spi_transfer_response', oid) in serialhdl" % reg)
        logging.error(msg)
        raise RuntimeError(msg)
    spi_busy[0] = True
    try:
        reactor = self.printer.get_reactor()
        reactor.pause(reactor.monotonic() + SPI_LATENCY)
    finally:
        spi_busy[0] = False
    if reg == REG_DEVID:
        return ADXL345_DEV_ID
    if reg == REG_INT_SOURCE:
        return 0x40 if tap_latched else 0x00
    if REG_DATAX0 <= reg < REG_DATAX0 + 6:
        return data_reg(reg)
    return registers.get(reg, 0x00)


import extras.bus as bus  # noqa: E402
orig_spi_transfer = bus.MCU_SPI.spi_transfer
REG_BURST_READ = 0xC0  # read + multi-byte


def fake_spi_transfer(self, data, minclock=0, reqclock=0):
    # Burst read of the data registers (adxl345_probe's resting reading).
    # Batch mode answers every query with zeros, so fake it here.
    if data and data[0] == (REG_DATAX0 | REG_BURST_READ):
        if spi_busy[0]:
            raise RuntimeError("FAKE_ADXL concurrent SPI query (burst read)")
        resp = [0] + [data_reg(REG_DATAX0 + i) for i in range(len(data) - 1)]
        return {"response": bytes(resp)}
    return orig_spi_transfer(self, data, minclock=minclock, reqclock=reqclock)


bus.MCU_SPI.spi_transfer = fake_spi_transfer


def fake_set_reg(self, reg, val, minclock=0):
    # Still emit the SPI command so the output stream is realistic
    self.spi.spi_send([reg, val & 0xFF], minclock=minclock)
    registers[reg] = val & 0xFF
    logging.info("FAKE_ADXL write reg=0x%02x val=0x%02x", reg, val & 0xFF)
    # The real set_reg reads the register back
    self.read_reg(reg)


orig_start = adxl345.ADXL345._start_measurements


def fake_start_measurements(self):
    orig_start(self)
    measuring.add(id(self))


def fake_finish_measurements(self):
    self.set_reg(adxl345.REG_POWER_CTL, 0x00)
    self.ffreader.note_end()
    measuring.discard(id(self))
    logging.info("ADXL345 finished '%s' measurements", self.name)


WALL = os.environ.get("ADXL_FAKE_WALL")
NOISE = float(os.environ.get("ADXL_FAKE_NOISE", "80"))
IMPACT = float(os.environ.get("ADXL_FAKE_IMPACT", "20000"))
SAMPLE_RATE = 3200.0


def fake_process_batch(self, eventtime):
    if id(self) not in measuring:
        return {}
    if WALL:
        # Batch mode runs moves far ahead of real time. Report data up to
        # the end of the planned motion; the samples themselves come from
        # fake_get_samples.
        print_time = self.printer.lookup_object("toolhead").print_time
    else:
        print_time = self.mcu.estimated_print_time(eventtime)
    return {"data": [(print_time, 0.0, 0.0, adxl345.FREEFALL_ACCEL)],
            "errors": 0, "overflows": 0}


def parse_wall():
    if WALL == "none":
        return None
    op = "<" if "<" in WALL else ">"
    axis, coord = WALL.split(op)
    return "xyz".index(axis.strip()), op, float(coord)


def fake_get_samples(self):
    # Accelerometer readings made up from the toolhead's trapq
    import chelper
    toolhead = self.printer.lookup_object("toolhead")
    ffi_main, ffi_lib = chelper.get_ffi()
    data = ffi_main.new("struct pull_move[1]")
    wall = parse_wall()
    gravity = [0.0, 0.0, 0.0]
    gravity[gravity_axis] = adxl345.FREEFALL_ACCEL
    samples = []
    hit_time = None
    touching = False
    t = self.request_start_time
    while t <= self.request_end_time:
        pos, vel = None, 0.0
        if ffi_lib.trapq_extract_old(toolhead.get_trapq(), data, 1, 0., t):
            m = data[0]
            rel = t - m.print_time
            mt = max(0., min(m.move_t, rel))
            dist = (m.start_v + .5 * m.accel * mt) * mt
            pos = (m.start_x + m.x_r * dist, m.start_y + m.y_r * dist)
            if 0. <= rel <= m.move_t:
                vel = m.start_v + m.accel * mt
        acc = list(gravity)
        phase = 2. * math.pi * 190. * t
        acc[1] += NOISE * abs(vel) * math.sin(phase)
        acc[2] += 0.3 * NOISE * abs(vel) * math.cos(phase)
        if wall is not None and pos is not None:
            axis, op, coord = wall
            now_touching = (pos[axis] < coord if op == "<"
                            else pos[axis] > coord)
            if now_touching and not touching:
                hit_time = t
            touching = now_touching
        if hit_time is not None:
            since = t - hit_time
            if since < 0.002:
                acc[1] += IMPACT
            elif since < 0.004:
                acc[1] -= 0.6 * IMPACT
        samples.append(adxl345.Accel_Measurement(t, acc[0], acc[1], acc[2]))
        t += 1. / SAMPLE_RATE
    self.samples = samples
    return samples


adxl345.ADXL345.read_reg = fake_read_reg
adxl345.ADXL345.set_reg = fake_set_reg
adxl345.ADXL345._start_measurements = fake_start_measurements
adxl345.ADXL345._finish_measurements = fake_finish_measurements
adxl345.ADXL345._process_batch = fake_process_batch
if WALL:
    adxl345.AccelQueryHelper.get_samples = fake_get_samples
    # fake_get_samples reads the whole test back from the trapq history,
    # which Klipper normally trims to the last 30 s
    import extras.motion_queuing as motion_queuing
    motion_queuing.MOVE_HISTORY_EXPIRE = 1e9

runpy.run_path(sys.argv[0], run_name="__main__")
