#!/bin/bash
# Check the Pi's I2C bus sees what it should (D3).
#   0x76  Bar02 (MS5837), wired straight to the Pi header. REQUIRED.
#   0x40  PCA9685 (0x70 = its all-call address). OPTIONAL: only fitted for
#         the torpedo configuration (fin servos) or the pca9685 fallback.
# Anything else, or a slow/garbled scan, suggests a second master (Pixhawk
# wired to this bus) or a wiring fault.
set -e
BUS=${1:-1}
i2cdetect -y "$BUS"
OUT=$(i2cdetect -y "$BUS")
if echo "$OUT" | grep -qE "(^| )76( |$)"; then
  echo "OK    0x76 present (Bar02)"
else
  echo "FAIL  0x76 missing (Bar02): check its four wires to Pi pins 1, 3, 5 and 6"
fi
if echo "$OUT" | grep -qE "(^| )40( |$)"; then
  echo "INFO  0x40 present (PCA9685 fitted)"
else
  echo "INFO  0x40 not present (no PCA9685: fine for three_thruster, needed for config:=torpedo)"
fi
