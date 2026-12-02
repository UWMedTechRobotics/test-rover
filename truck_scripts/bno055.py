#!/usr/bin/env python3
"""
Minimal BNO055 reader over I2C (smbus2), for the truck.

Wiring: SDA -> header pin 27, SCL -> pin 28 (I2C bus 5, overlay rk3588-i2c5-m3),
power from pin 17 (3.3 V). ADR pin high -> address 0x29.
Mounted on its edge; see REMAP_* below for the axis remap.

Run directly to print heading / roll / pitch / calibration:
    python3 bno055.py
"""

import struct
import time

from smbus2 import SMBus

IMU_BUS = 5
IMU_ADDR = 0x29

# registers (page 0)
CHIP_ID = 0x00
EULER = 0x1A        # heading, roll, pitch: 3 x int16, 1/16 degree
GYRO = 0x14         # x, y, z: 3 x int16, 1/16 deg/s
LIN_ACC = 0x28      # linear accel (gravity removed): 3 x int16, 1/100 m/s^2
CALIB_STAT = 0x35
OPR_MODE = 0x3D
SYS_TRIGGER = 0x3F
AXIS_MAP_CONFIG = 0x41
AXIS_MAP_SIGN = 0x42

# How the board is mounted on the truck (measured 2026-11-27):
#   standing on its edge: sensor +X = up, sensor +Y = forward, sensor -Z = right.
# Remap to the BNO's standard frame (X right, Y forward, Z up) so heading = yaw.
#   AXIS_MAP_CONFIG: bits[1:0] new X <- sensor axis, [3:2] new Y, [5:4] new Z (0=X,1=Y,2=Z)
#   AXIS_MAP_SIGN:   bit2 = new X negated, bit1 = new Y, bit0 = new Z
# Re-measure and change these if you ever re-mount the board.
REMAP_CONFIG = (0 << 4) | (1 << 2) | 2   # Z<-X, Y<-Y, X<-Z  = 0x06
REMAP_SIGN = 0b100                        # new X = -sensor Z

MODE_CONFIG = 0x00
MODE_NDOF = 0x0C    # full fusion: accel + gyro + magnetometer -> absolute heading
MODE_IMU = 0x08     # accel + gyro only: relative heading, immune to motor magnetic noise


class BNO055:
    def __init__(self, bus=IMU_BUS, addr=IMU_ADDR, mode=MODE_NDOF):
        self.bus = SMBus(bus)
        self.addr = addr
        chip = self._read(CHIP_ID, 1)[0]
        if chip != 0xA0:
            raise RuntimeError(f"BNO055 not found on bus {bus} addr 0x{addr:02x} (chip id 0x{chip:02x})")
        self._write(OPR_MODE, MODE_CONFIG)
        time.sleep(0.03)
        self._write(SYS_TRIGGER, 0x00)    # internal oscillator
        time.sleep(0.01)
        self._write(AXIS_MAP_CONFIG, REMAP_CONFIG)
        self._write(AXIS_MAP_SIGN, REMAP_SIGN)
        time.sleep(0.01)
        self._write(OPR_MODE, mode)
        time.sleep(0.03)

    def _read(self, reg, n):
        # BNO055 sometimes NAKs during clock stretching; retry a few times
        for attempt in range(3):
            try:
                return self.bus.read_i2c_block_data(self.addr, reg, n)
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(0.002)

    def _write(self, reg, val):
        self.bus.write_byte_data(self.addr, reg, val)

    def accel(self):
        """(x, y, z) raw accel in m/s^2 incl. gravity, in the remapped truck frame
        (x right, y forward, z up). At rest, the axis pointing up reads about +9.8."""
        x, y, z = struct.unpack("<hhh", bytes(self._read(0x08, 6)))
        return x / 100.0, y / 100.0, z / 100.0

    def euler(self):
        """(heading, roll, pitch) in degrees. Heading 0..360, increases clockwise."""
        h, r, p = struct.unpack("<hhh", bytes(self._read(EULER, 6)))
        return h / 16.0, r / 16.0, p / 16.0

    def gyro(self):
        """(x, y, z) in deg/s. z is the yaw rate when the board is flat."""
        x, y, z = struct.unpack("<hhh", bytes(self._read(GYRO, 6)))
        return x / 16.0, y / 16.0, z / 16.0

    def linear_accel(self):
        """(x, y, z) in m/s^2 with gravity removed."""
        x, y, z = struct.unpack("<hhh", bytes(self._read(LIN_ACC, 6)))
        return x / 100.0, y / 100.0, z / 100.0

    def calibration(self):
        """(sys, gyro, accel, mag), each 0 (uncalibrated) .. 3 (fully calibrated)."""
        c = self._read(CALIB_STAT, 1)[0]
        return (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3, c & 3


if __name__ == "__main__":
    imu = BNO055()
    print("BNO055 ok. Rotate the truck by hand; Ctrl+C to quit.")
    print("Calibration (0-3): gyro = keep still a few s, mag = wave in a figure-8, accel = tilt to several angles")
    try:
        while True:
            h, r, p = imu.euler()
            gz = imu.gyro()[2]
            s, g, a, m = imu.calibration()
            print(f"\rheading {h:6.1f}°  roll {r:6.1f}°  pitch {p:6.1f}°  yaw-rate {gz:+7.1f}°/s"
                  f"  | cal sys{s} gyr{g} acc{a} mag{m}   ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
