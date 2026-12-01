#!/usr/bin/env python3
"""QGC_VIEW: show the simulator's drones in QGroundControl (view only).

The Aerostack2 simulator's drones do not speak MAVLink, so QGroundControl cannot see them.
This reads each drone's position and serves it as MAVLink on TCP port 5760, one vehicle per
drone (drone0 = vehicle 1, drone1 = vehicle 2, ...). Anything QGroundControl sends is ignored.

Run in the simulator container, next to the experiment:
    python3 qgc_view.py --drones drone0 drone1 drone2
QGroundControl: TCP link to the container port 5760 (through an ssh tunnel, see LIVE_DEMO.md).
"""

import argparse
import math
import socket
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from pymavlink.dialects.v20 import common as mav
from rclpy.qos import qos_profile_sensor_data

ORIGIN = (40.4405287, -3.6898277, 100.0)   # the simulator's GPS origin (run_sim.sh world)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', nargs='+', default=['drone0', 'drone1', 'drone2'])
    ap.add_argument('--port', type=int, default=5760)
    args = ap.parse_args()

    # Latest pose of each drone from the simulator.
    rclpy.init()
    node = rclpy.create_node('qgc_view')
    pose = {}
    for n in args.drones:
        node.create_subscription(PoseStamped, f'/{n}/self_localization/pose',
                                 lambda m, n=n: pose.__setitem__(n, m.pose), qos_profile_sensor_data)

    # TCP server for QGroundControl.
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', args.port))
    server.listen(1)
    server.setblocking(False)
    print(f'waiting for QGroundControl on TCP port {args.port}...', flush=True)
    client = None
    links = {n: mav.MAVLink(None, srcSystem=i + 1, srcComponent=1) for i, n in enumerate(args.drones)}
    t0, last_hb = time.time(), 0.0

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if client is None:
            try:
                client, addr = server.accept()
                print(f'QGroundControl connected from {addr}', flush=True)
            except BlockingIOError:
                continue
        out = bytearray()
        now = time.time()
        boot_ms = int((now - t0) * 1000)
        for n, link in links.items():
            if now - last_hb > 1.0:   # once a second: "I am a quadcopter, armed/flying"
                out += link.heartbeat_encode(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_GENERIC,
                                             mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                                             mav.MAV_MODE_FLAG_SAFETY_ARMED, 0,
                                             mav.MAV_STATE_ACTIVE).pack(link)
            p = pose.get(n)
            if p is None:
                continue
            # Local x east / y north (m) -> latitude / longitude around the origin.
            lat = ORIGIN[0] + p.position.y / 111320.0
            lon = ORIGIN[1] + p.position.x / (111320.0 * math.cos(math.radians(ORIGIN[0])))
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            hdg = int((90.0 - math.degrees(yaw)) % 360 * 100)   # ENU yaw -> compass heading
            out += link.gps_raw_int_encode(boot_ms * 1000, 3, int(lat * 1e7), int(lon * 1e7),
                                           int((ORIGIN[2] + p.position.z) * 1000), 100, 100,
                                           0, 0, 12).pack(link)
            out += link.global_position_int_encode(boot_ms, int(lat * 1e7), int(lon * 1e7),
                                                   int((ORIGIN[2] + p.position.z) * 1000),
                                                   int(p.position.z * 1000), 0, 0, 0, hdg).pack(link)
            out += link.attitude_encode(boot_ms, 0.0, 0.0, math.radians((90.0 - math.degrees(yaw))),
                                        0.0, 0.0, 0.0).pack(link)
        if now - last_hb > 1.0:
            last_hb = now
        try:
            client.sendall(out)
            client.setblocking(False)
            try:
                if client.recv(4096) == b'':   # discard what QGroundControl sends; b'' = closed
                    raise ConnectionResetError
            except BlockingIOError:
                pass
            client.setblocking(True)
        except (BrokenPipeError, ConnectionResetError):
            print('QGroundControl disconnected; waiting again', flush=True)
            client = None
        time.sleep(0.1)


if __name__ == '__main__':
    main()
