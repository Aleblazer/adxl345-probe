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
#   ADXL_FAKE_SPI_LATENCY=s  Seconds per register read (default 0.003).
#                            Batch mode runs moves far faster than real
#                            time, so a longer read is what lets Klipper's
#                            bulk-sensor timer fire while reads are in
#                            flight, as it does on a printer.
import logging, os, runpy, sys

klippy_dir = os.path.abspath(sys.argv[1])
sys.argv = [os.path.join(klippy_dir, "klippy.py")] + sys.argv[2:]
sys.path.insert(0, klippy_dir)

import extras.adxl345 as adxl345  # noqa: E402

REG_DEVID = 0x00
REG_INT_SOURCE = 0x30
ADXL345_DEV_ID = 0xE5
SPI_LATENCY = float(os.environ.get("ADXL_FAKE_SPI_LATENCY", "0.003"))
tap_latched = os.environ.get("ADXL_FAKE_TAP_LATCHED") == "1"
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
    return registers.get(reg, 0x00)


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


def fake_process_batch(self, eventtime):
    if id(self) not in measuring:
        return {}
    print_time = self.mcu.estimated_print_time(eventtime)
    return {"data": [(print_time, 0.0, 0.0, adxl345.FREEFALL_ACCEL)],
            "errors": 0, "overflows": 0}


adxl345.ADXL345.read_reg = fake_read_reg
adxl345.ADXL345.set_reg = fake_set_reg
adxl345.ADXL345._start_measurements = fake_start_measurements
adxl345.ADXL345._finish_measurements = fake_finish_measurements
adxl345.ADXL345._process_batch = fake_process_batch

runpy.run_path(sys.argv[0], run_name="__main__")
