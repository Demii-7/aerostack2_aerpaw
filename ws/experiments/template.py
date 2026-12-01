#!/usr/bin/env python3
"""TEMPLATE: copy to start an experiment (cp template.py my_experiment.py).

Write what each drone does in mission(). For feedback control (velocity commands at a fixed
rate) see leader_follower.py: it runs a loop with every() instead of / next to the mission.

Run: python3 my_experiment.py --drones drone0 drone1
"""

import argparse

from as2kit import Swarm


def mission(swarm, args, n):
    """What drone n does after takeoff. Return True if it went well."""
    x, y, z = swarm.home[n]
    return swarm.go_to(n, [x, y + 5.0, z], 2.0) and swarm.go_to(n, [x, y, z], 2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0'])
    args = ap.parse_args()

    swarm = Swarm(args.drones)
    try:
        if swarm.start():
            swarm.all_do('mission', lambda n: mission(swarm, args, n))
    finally:
        swarm.land()
        swarm.close()


if __name__ == '__main__':
    main()
