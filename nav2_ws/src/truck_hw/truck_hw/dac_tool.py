"""Bench tool to calibrate the DAC. WHEELS OFF THE GROUND. Does not need ROS or calibrated: true.

    ros2 run truck_hw dac_tool                 # interactive
    ros2 run truck_hw dac_tool --save-neutral  # store neutral as the DAC's power-up output

Interactive: s 0.42 (steering position), t 0.51 (throttle position), s+ s- t+ t- (nudge 0.005),
n (throttle neutral), q (neutral and quit). Values outside the configured limits are refused.
A throttle away from neutral returns to neutral by itself after --hold seconds (default 2).
"""
import argparse
import os
import select
import sys
import time

import yaml

from .dac import BACKENDS
from .exit_guard import ignore_signals, stop_on_signals


def default_config():
    """truck_hw_pi.yaml (the Orange Pi truck's own settings) when installed, else truck_hw.yaml."""
    from ament_index_python.packages import get_package_share_directory
    config = os.path.join(get_package_share_directory('truck_hw'), 'config')
    pi = os.path.join(config, 'truck_hw_pi.yaml')
    return pi if os.path.exists(pi) else os.path.join(config, 'truck_hw.yaml')


def parse(line, positions, limits, neutral):
    """Returns new positions, or raises ValueError."""
    line = line.strip().replace(' ', '')
    if line == 'n':
        return {**positions, 'throttle': neutral}
    name = {'s': 'steering', 't': 'throttle'}.get(line[:1])
    if name is None or len(line) < 2:
        raise ValueError('use s 0.42, t 0.51, s+, s-, t+, t-, n or q')
    value = (positions[name] + (0.005 if line[1] == '+' else -0.005) if line[1:] in ('+', '-')
             else float(line[1:]))
    low, high = limits[name]
    if not low <= value <= high:
        raise ValueError(f'{value} is outside {name} limits [{low}, {high}]')
    return {**positions, name: value}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', default=None)
    parser.add_argument('--backend', choices=sorted(BACKENDS))
    parser.add_argument('--hold', type=float, default=2.0)
    parser.add_argument('--save-neutral', action='store_true')
    args = parser.parse_args()
    config = args.config or default_config()
    print(f'config: {config}')
    with open(config) as stream:
        cfg = yaml.safe_load(stream)
    neutral = float(cfg['throttle']['neutral'])
    centre = next((float(p) for a, p in cfg['steering']['table'] if float(a) == 0.0), 0.5)
    limits = {k: [float(x) for x in cfg[k]['limits']] for k in ('steering', 'throttle')}
    stop_on_signals()
    dac = BACKENDS[args.backend or cfg['dac']['backend']](cfg['dac'])
    positions = {'steering': centre, 'throttle': neutral}
    try:
        if args.save_neutral:
            dac.save_power_up(positions)
            print(f'Saved as power-up output: {positions}')
            return
        dac.write(positions)
        print(__doc__)
        since = time.monotonic()
        while True:
            print(f'{positions}', flush=True)
            while True:
                if select.select([sys.stdin], [], [], 0.05)[0]:
                    break
                if positions['throttle'] != neutral and time.monotonic() - since > args.hold:
                    positions['throttle'] = neutral
                    dac.write(positions)
                    print(f'hold time over, throttle to neutral: {positions}', flush=True)
            line = sys.stdin.readline()
            if not line or line.strip() == 'q':
                break
            try:
                positions = parse(line, positions, limits, neutral)
                dac.write(positions)
                since = time.monotonic()
            except ValueError as error:
                print(f'refused: {error}')
    except KeyboardInterrupt:
        pass
    finally:
        ignore_signals()
        dac.write({'steering': centre, 'throttle': neutral})
        dac.close()


if __name__ == '__main__':
    main()
