#!/usr/bin/env python3
# Run Klipper in batch mode with a fake ADXL345 register file.
#
# Klipper's batch mode (klippy.py -i gcode -o out -d dict) talks to no
# hardware, so every query command returns zeros. The stock ADXL345 code
# reads each register back after writing it and would fail. This script
# patches read_reg/set_reg to use an in-memory register file, logs every
# register write to klippy.log, and then runs klippy.py unchanged.
#
# usage: harness.py <klipper/klippy dir> [klippy.py args...]
#
# Environment:
#   ADXL_FAKE_TAP_LATCHED=1  INT_SOURCE always reports a single tap, to
#                            exercise the "triggered before move" path.
import logging, os, runpy, sys

klippy_dir = os.path.abspath(sys.argv[1])
sys.argv = [os.path.join(klippy_dir, "klippy.py")] + sys.argv[2:]
sys.path.insert(0, klippy_dir)

import extras.adxl345 as adxl345  # noqa: E402

REG_DEVID = 0x00
REG_INT_SOURCE = 0x30
ADXL345_DEV_ID = 0xE5
tap_latched = os.environ.get("ADXL_FAKE_TAP_LATCHED") == "1"
registers = {}


def fake_read_reg(self, reg):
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


adxl345.ADXL345.read_reg = fake_read_reg
adxl345.ADXL345.set_reg = fake_set_reg

runpy.run_path(sys.argv[0], run_name="__main__")
