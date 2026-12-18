"""Decode the Pixhawk's SCALED_PRESSURE2 MAVLink message.

Pure functions, no ROS imports, so they can be tested anywhere.

When the Bar02 is plugged into the Pixhawk's I2C port, ArduSub reports it as
its SECOND barometer in a message called SCALED_PRESSURE2 (message id 137).
(The first barometer, SCALED_PRESSURE, is the one inside the Pixhawk.)
mavros does not turn SCALED_PRESSURE2 into a topic of its own, but it does
publish every raw MAVLink message on /uas1/mavlink_source. This module reads
the pressure out of that raw message.

Layout of the message payload (little-endian):
    bytes 0-3    time_boot_ms   unsigned 32-bit integer
    bytes 4-7    press_abs      float, hectopascal (same as millibar)
    bytes 8-11   press_diff     float
    bytes 12-13  temperature    signed 16-bit integer, hundredths of a degree C
"""
import struct

SCALED_PRESSURE2_ID = 137
FRAMING_OK = 1
HPA_TO_PA = 100.0
PAYLOAD_BYTES = 14


def payload_to_bytes(payload64):
    """mavros hands over the payload as a list of 64-bit numbers. Join them
    back into the original bytes."""
    data = b''
    for word in payload64:
        data = data + struct.pack('<Q', word)
    return data


def decode_scaled_pressure2(payload64):
    """Return (pressure in pascal, temperature in degrees C).

    MAVLink 2 leaves off zero bytes at the end of a message, so the payload
    can arrive short. Missing bytes are filled in with zeros.
    """
    data = payload_to_bytes(payload64)
    while len(data) < PAYLOAD_BYTES:
        data = data + b'\x00'
    fields = struct.unpack('<Iffh', data[0:PAYLOAD_BYTES])
    press_abs_hpa = fields[1]
    temperature_c = fields[3] / 100.0
    return press_abs_hpa * HPA_TO_PA, temperature_c
