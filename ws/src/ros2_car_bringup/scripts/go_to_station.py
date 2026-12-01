#!/usr/bin/env python3
"""Send the car to one or more stations of the world through Nav2.

Small stand-in for the "go to station" action of step 301. Stations come from
worlds/<world>.yaml. Prints PASS or FAIL per goal and at the end; exit code 0
only when every goal passes (same rules as drive_test.py).

  go_to_station.py dock desk
  go_to_station.py dock desk --box-on desk   # drop a box in the aisle on the way to desk
Run with nav.launch.py already started.
"""
import argparse
import math
import subprocess
import sys
import time

import rclpy
from drive_test import DriveTest
from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile

BOX_NAME = 'surprise_box'
# Same box as scripts/add_box.sh (that one runs on the host; this runs in the container).
BOX_SDF = ("<sdf version='1.9'><model name='%s'><static>true</static><pose>%s %s 0.5 0 0 0</pose>"
           "<link name='l'><collision name='c'><geometry><box><size>0.6 0.6 1.0</size></box></geometry>"
           "</collision><visual name='v'><geometry><box><size>0.6 0.6 1.0</size></box></geometry>"
           "<material><ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material>"
           "</visual></link></model></sdf>")


class GoToStation(DriveTest):
    def __init__(self, names, box_on, world, trigger):
        super().__init__()
        unknown = [n for n in names if n not in self.stations]
        if unknown:
            sys.exit(f'Unknown station {unknown}. Valid: {sorted(self.stations)}')
        self.goals = [(n, self.stations[n]) for n in names]
        self.box_on, self.world, self.trigger = box_on, world, trigger
        self.spot = self.facts['obstacle_spot']
        self.box_dropped = False
        self.closest = float('inf')   # closest the true car got to the box
        self.leg = None
        self.status = self.create_publisher(
            String, '/scenario_status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def say(self, text):
        self.status.publish(String(data=text))
        print(text, flush=True)

    def tick(self):
        if self.leg != self.box_on or self.truth is None:
            return
        d = math.dist(self.truth, (self.spot['x'], self.spot['y']))
        if self.box_dropped:
            self.closest = min(self.closest, d)
        elif d < self.trigger:
            self.drop_box()

    def drop_box(self):
        sdf = BOX_SDF % (BOX_NAME, self.spot['x'], self.spot['y'])
        out = subprocess.run(['gz', 'service', '-s', f'/world/{self.world}/create',
                              '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                              '--timeout', '3000', '--req', f'sdf: "{sdf}"'],
                             capture_output=True, text=True).stdout
        self.box_dropped = 'data: true' in out
        self.say('A box just fell into the aisle')

    def drive(self, g):
        self.leg = next(n for n, v in self.goals if v is g)
        if self.leg != self.box_on:
            self.say(f'Going to station: {self.leg}')
        # The action server shows up before Nav2 is active, and rejects goals until then.
        give_up = time.time() + 120
        while True:
            ok, text = super().drive(g)
            if text != 'goal not accepted' or time.time() > give_up:
                return ok, text
            time.sleep(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('names', nargs='+')
    ap.add_argument('--box-on', default=None, help='station whose leg gets the surprise box')
    ap.add_argument('--trigger', type=float, default=3.5, help='drop the box when the car is this close (m)')
    ap.add_argument('--world', default='garage')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = GoToStation(args.names, args.box_on, args.world, args.trigger)
    if not node.client.wait_for_server(timeout_sec=120.0):
        print('FAIL  Nav2 is not running (no /navigate_to_pose after 120 s)')
        return 1
    failed = 0
    for name, g in node.goals:
        ok, text = node.drive(g)
        print(f"{'PASS' if ok else 'FAIL'}  {name} ({g['x']}, {g['y']}): {text}", flush=True)
        failed += not ok
    if args.box_on:
        ok = node.box_dropped and node.closest > 0.5
        print(f"{'PASS' if ok else 'FAIL'}  box dropped: {node.box_dropped}, "
              f"closest the car came to it: {node.closest:.2f} m (needs more than 0.5)")
        failed += not ok
    node.say('Done' if not failed else 'Something failed')
    print(f'{"PASS" if not failed else "FAIL"}  {len(node.goals) - failed} of {len(node.goals)} checks passed')
    return 1 if failed else 0


if __name__ == '__main__':
    code = main()
    rclpy.try_shutdown()
    sys.exit(code)
