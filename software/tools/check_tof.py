#!/usr/bin/env python3
"""Which way round the front ToF's 8x8 grid is, with the robot stack running:

  python3 software/tools/check_tof.py

Point the nose at open space (nothing within 0.5 m), then hold a hand 5-15 cm in front of the sensor
where it asks: over the top half of the view, then over the left half (the robot's left, looking out).
It prints the flip_x and flip_y that tof_front needs."""
import argparse
import sys
import time

import numpy as np

SIDES = ('top', 'bottom', 'left', 'right')


def covered(open_view, frame, near=0.3):
    """The half of the grid the hand is over, None if that isn't clear. NaN = no target."""
    before = np.nan_to_num(open_view, nan=9.0)
    hand = np.nan_to_num(frame, nan=9.0) < np.minimum(near, before - 0.1)
    if not 12 <= hand.sum() <= 52:
        return None
    share = {'top': hand[:4].mean(), 'bottom': hand[4:].mean(), 'left': hand[:, :4].mean(), 'right': hand[:, 4:].mean()}
    best = max(SIDES, key=share.get)
    other = SIDES[SIDES.index(best) ^ 1]
    return best if share[best] - share[other] > 0.4 else None


def verdict(top, left, flip_x=True, flip_y=False):
    """(flip_x, flip_y) to set, from where a hand at the top and at the left showed up; None if
    the grid is turned by 90 degrees, which the flips can't undo."""
    if top in ('left', 'right') or left in ('top', 'bottom'):
        return None
    return flip_x != (left == 'right'), flip_y != (top == 'bottom')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='nose/tof/depth')
    ap.add_argument('--flip-x', type=int, choices=(0, 1), default=1, help='what tof_front runs with now (default 1)')
    ap.add_argument('--flip-y', type=int, choices=(0, 1), default=0, help='what tof_front runs with now (default 0)')
    ap.add_argument('--timeout', type=float, default=60, help='seconds to wait for each step')
    a = ap.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('check_tof')
    frames = []
    node.create_subscription(
        Image, a.topic, lambda m: frames.append(np.frombuffer(bytes(m.data), '<f4').reshape(8, 8)), qos_profile_sensor_data)

    def wait(done, what):
        end = time.monotonic() + a.timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            r = done()
            if r is not None:
                return r
        sys.exit(f'{what} (waited {a.timeout:.0f} s)')

    wait(lambda: True if frames else None, f'nothing on {a.topic}: is tof_front running and the sensor found?')
    print('Keep the view clear.', flush=True)
    frames.clear()
    clear = wait(lambda: np.median(np.nan_to_num(frames[-15:], nan=9.0), 0) if len(frames) >= 30 else None, 'too few frames')
    if (clear < 0.5).any():
        sys.exit('something is closer than 0.5 m: point the nose at open space and start again')

    def hand(where):
        print(f'Hand over the {where} half, 5-15 cm away, and hold it.', flush=True)
        frames.clear()

        def steady():
            seen = [covered(clear, f) for f in frames[-10:]]
            return seen[0] if len(seen) == 10 and seen[0] and len(set(seen)) == 1 else None
        side = wait(steady, f'no steady hand over one half of the view ({where})')
        print(f'  seen at the {side}. Take it away.', flush=True)
        frames.clear()
        wait(lambda: True if len(frames) >= 10 and all((np.nan_to_num(f, nan=9.0) > 0.3).all() for f in frames[-10:]) else None,
             'the hand is still there')
        return side

    now = bool(a.flip_x), bool(a.flip_y)
    want = verdict(hand('top'), hand('left'), *now)
    if want is None:
        sys.exit('the grid is turned by 90 degrees: flip_x and flip_y cannot fix that, check how the sensor is mounted')
    if want == now:
        print('Right way round, nothing to change.')
    else:
        print('Set in tof_front: flip_x = %s, flip_y = %s' % tuple(str(v).lower() for v in want))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
