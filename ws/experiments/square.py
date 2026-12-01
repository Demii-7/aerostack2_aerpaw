#!/usr/bin/env python3
"""SQUARE: each drone flies a square from its takeoff point, then lands.

Run:    python3 square.py --drones drone0
AERPAW: python3 square.py --drones drone0 --side 20 --east -1 --alt 25   (pilot arms: OEO "1 arm")
        (the Nov 23 mission: west and north, the start point is < 20 m from the geofence's east edge)
"""

import argparse

from as2kit import Swarm


def fly_square(swarm, args, n):
    x0, y0, z = swarm.home[n]
    z = args.alt or z
    sx, sy = args.side * args.east, args.side * args.north
    for corner in [[x0 + sx, y0, z], [x0 + sx, y0 + sy, z], [x0, y0 + sy, z], [x0, y0, z]]:
        if not swarm.go_to(n, corner, args.speed):
            return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0'])
    ap.add_argument('--side', type=float, default=10.0, help='side (m)')
    ap.add_argument('--speed', type=float, default=2.0, help='m/s')
    ap.add_argument('--alt', type=float, default=None,
                    help='height (m); default: height after takeoff. AERPAW: 25 (reading lags after takeoff)')
    ap.add_argument('--east', type=int, default=1, choices=[-1, 1], help='+1 east, -1 west')
    ap.add_argument('--north', type=int, default=1, choices=[-1, 1], help='+1 north, -1 south')
    args = ap.parse_args()

    swarm = Swarm(args.drones)
    try:
        if swarm.start():
            swarm.all_do('square', lambda n: fly_square(swarm, args, n))
    finally:
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
