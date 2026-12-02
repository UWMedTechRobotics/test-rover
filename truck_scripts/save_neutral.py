#!/usr/bin/env python3
"""
Save steering-center and throttle-neutral as the MCP4728's POWER-UP values (EEPROM),
so after any boot or power glitch the DAC starts at neutral instead of ~1.22 V.

Uses the voltages from car_control.py. Re-run this if you change STEER_CENTER_V or
THROTTLE_NEUTRAL_V there. Only channels A (steering) and B (throttle) are touched.
EEPROM is rated for ~1 million writes, so running this occasionally is fine.

Run:  python3 save_neutral.py
"""

import time

from smbus2 import SMBus, i2c_msg

from car_control import (I2C_ADDR, I2C_BUS, STEER_CENTER_V, STEER_CH,
                         THROTTLE_CH, THROTTLE_NEUTRAL_V, volts_to_code)


def read_back(bus):
    m = i2c_msg.read(I2C_ADDR, 24)
    bus.i2c_rdwr(m)
    d = list(m)
    for ch in (STEER_CH, THROTTLE_CH):
        for name, off in (("now", 1), ("power-up", 4)):
            hi = d[ch * 6 + off]
            code = ((hi & 0x0F) << 8) | d[ch * 6 + off + 1]
            fs = 4.096 if (hi & 0x80 and hi & 0x10) else 2.048   # internal ref, x2 gain
            print(f"  channel {'ABCD'[ch]} {name:<8} {code / 4095 * fs:.2f} V")


def main():
    bus = SMBus(I2C_BUS)
    print("before:")
    read_back(bus)
    for ch, v in ((STEER_CH, STEER_CENTER_V), (THROTTLE_CH, THROTTLE_NEUTRAL_V)):
        code = volts_to_code(v)
        # Single Write command (writes DAC register AND EEPROM): 0 1 0 1 1 DAC1 DAC0 UDAC=0
        # Data: VREF=1 (internal), PD=00, GAIN=1 (x2), D11..D0 — same format car_control.py uses
        bus.write_i2c_block_data(I2C_ADDR, 0x58 | (ch << 1),
                                 [0x80 | 0x10 | ((code >> 8) & 0x0F), code & 0xFF])
        time.sleep(0.1)   # EEPROM write takes up to ~50 ms
    print("after:")
    read_back(bus)


if __name__ == "__main__":
    main()
