#!/usr/bin/env python3
"""
Step 2: drive straight using the BNO055 heading.

Records the heading at start, then steers to keep it:
    steer = KP * (target - heading)      (heading increases clockwise = turning right)

1) Stand test (no throttle) — DO THIS FIRST, wheels off the ground:
       python3 heading_hold.py --stand
   Twist the truck by hand to the RIGHT: the front wheels should steer LEFT
   (back toward the start heading), and vice versa. If they steer the wrong way,
   stop and tell me — don't drive it.

2) Drive test, on the floor with room in front:
       python3 heading_hold.py                  # 15% throttle for 3 s
       python3 heading_hold.py --throttle 0.2 --time 4 --kp 0.04
Ctrl+C at any time -> neutral. If the IMU stops answering, it goes neutral and quits.
Don't run this while car_control.py is running.
"""

import argparse
import time

from bno055 import BNO055, MODE_IMU
from car_control import Car

MAX_THROTTLE = 0.5   # hard cap for this test
MAX_STEER = 0.7      # don't use full lock for corrections
RATE_HZ = 50


def wrap180(deg):
    """Map any angle to -180..+180."""
    return (deg + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stand", action="store_true", help="no throttle, 30 s, just watch the steering react")
    ap.add_argument("--throttle", type=float, default=0.15)
    ap.add_argument("--time", type=float, default=3.0, help="seconds of driving")
    ap.add_argument("--settle", type=float, default=5.0, help="seconds to sit at neutral before starting (default 5)")
    ap.add_argument("--kp", type=float, default=0.03, help="steer per degree of error (0.03 -> 10° error = 30%% steer)")
    args = ap.parse_args()

    throttle = 0.0 if args.stand else max(0.0, min(MAX_THROTTLE, args.throttle))
    duration = 30.0 if args.stand else args.time

    imu = BNO055(mode=MODE_IMU)   # gyro+accel only: not fooled by the motor's magnets
    car = Car()
    try:
        # Hold neutral while the IMU settles (and the ESC arms), keep the truck still.
        print(f"settling for {args.settle:.0f} s — keep the truck still...")
        end = time.monotonic() + args.settle
        next_count = 0.0
        while time.monotonic() < end:
            car.command(0.0, 0.0, armed=True)
            imu.euler()
            left = end - time.monotonic()
            if time.monotonic() >= next_count:
                print(f"  starting in {left:4.0f} s", flush=True)
                next_count = time.monotonic() + 5.0
            time.sleep(1.0 / RATE_HZ)

        target = imu.euler()[0]
        print(f"target heading {target:.1f}°  ({'STAND test, no throttle' if args.stand else f'driving {throttle:.0%} for {duration:.1f} s'})")

        end = time.monotonic() + duration
        last_print = 0.0
        while time.monotonic() < end:
            heading = imu.euler()[0]
            error = wrap180(target - heading)          # + means we drifted left -> steer right
            steer = max(-MAX_STEER, min(MAX_STEER, args.kp * error))
            car.command(steer, throttle, armed=True)
            now = time.monotonic()
            if now - last_print > 0.2:
                side = "right" if steer > 0.02 else "left " if steer < -0.02 else "center"
                print(f"heading {heading:6.1f}°  error {error:+6.1f}°  -> steer {steer:+.2f} ({side})")
                last_print = now
            time.sleep(1.0 / RATE_HZ)
        print("done.")
    except KeyboardInterrupt:
        print("\nstopped by Ctrl+C")
    except OSError as e:
        print(f"\nIMU read failed ({e}) — stopping")
    finally:
        car.neutral()
        print("outputs at neutral.")


if __name__ == "__main__":
    main()
