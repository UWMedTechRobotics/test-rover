#!/usr/bin/env python3
"""
Step 1: does the truck respond to commands from code (no browser)?

Uses the same Car class / voltages / watchdog as car_control.py.
Put the truck ON A STAND (wheels off the ground) for the first run.

Run:
  python3 drive_test.py                 # steering sweep + short forward pulse at 15%
  python3 drive_test.py --steer-only    # just wiggle the steering
  python3 drive_test.py --throttle 0.2 --time 2 --reverse
Ctrl+C at any time -> neutral.

Don't run this while car_control.py is running (both would drive the DAC).
"""

import argparse
import time

from car_control import Car

MAX_TEST_THROTTLE = 0.5   # hard cap for this test, whatever you pass on the command line
RATE_HZ = 20              # must be well above 1/WATCHDOG_S (0.4 s) or the watchdog trips


def hold(car, steer, throttle, seconds, label):
    """Send the same command repeatedly for `seconds` (keeps the watchdog fed)."""
    print(f"{label:<22} steer={steer:+.2f} throttle={throttle:+.2f}", end="", flush=True)
    end = time.monotonic() + seconds
    st = None
    while time.monotonic() < end:
        st = car.command(steer, throttle, armed=True)
        time.sleep(1.0 / RATE_HZ)
    print(f"   -> {st['v_steer']:.2f} V steer, {st['v_throttle']:.2f} V throttle")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--throttle", type=float, default=0.15, help="forward throttle 0..0.5 (default 0.15)")
    ap.add_argument("--time", type=float, default=1.5, help="seconds of throttle (default 1.5)")
    ap.add_argument("--steer-only", action="store_true", help="skip the throttle part")
    ap.add_argument("--reverse", action="store_true", help="also try reverse after forward")
    args = ap.parse_args()
    thr = max(0.0, min(MAX_TEST_THROTTLE, args.throttle))

    car = Car()
    try:
        # Neutral first: many ESCs need a few seconds of neutral to arm.
        for i in (3, 2, 1):
            hold(car, 0.0, 0.0, 1.0, f"starting in {i}...")

        hold(car, -1.0, 0.0, 1.0, "steer LEFT")
        hold(car, 0.0, 0.0, 0.7, "steer center")
        hold(car, 1.0, 0.0, 1.0, "steer RIGHT")
        hold(car, 0.0, 0.0, 0.7, "steer center")

        if not args.steer_only:
            hold(car, 0.0, thr, args.time, "FORWARD")
            hold(car, 0.0, 0.0, 1.5, "neutral")
            if args.reverse:
                # Many RC ESCs treat the first reverse pulse as BRAKE; reverse
                # engages after going back to neutral and reverse again.
                hold(car, 0.0, -thr, 0.5, "reverse (brake?)")
                hold(car, 0.0, 0.0, 0.5, "neutral")
                hold(car, 0.0, -thr, args.time, "REVERSE")
                hold(car, 0.0, 0.0, 1.0, "neutral")
        print("done.")
    except KeyboardInterrupt:
        print("\nstopped by Ctrl+C")
    finally:
        car.neutral()
        print("outputs at neutral.")


if __name__ == "__main__":
    main()
