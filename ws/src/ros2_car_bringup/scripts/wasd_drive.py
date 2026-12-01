#!/usr/bin/env python3
"""Drive the car like a game, with the same keys as the old real car.

Hold the keys, let go to stop. A small window opens: click it, then
  W        forward             S        backward
  A / D    spin in place left / right
  W + A/D  curve forward       S + A/D  curve backward
A always turns the nose left, D the nose right.

Run with the simulation already started:
  ros2 run ros2_car_bringup wasd_drive.py
  ros2 run ros2_car_bringup wasd_drive.py --ros-args -p speed:=0.3 -p curve_turn:=0.4
"""
import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class WasdDrive(Node):
    def __init__(self):
        super().__init__('wasd_drive')
        # The car's own limits (ros2_car.urdf.xacro) cut anything above them.
        # Turn speeds picked by Anis from videos in step 205b: a calm spin, a
        # curve of about 0.7 m radius at full speed.
        self.speed = self.declare_parameter('speed', 0.5).value          # m/s
        self.spin = self.declare_parameter('spin', 0.7).value            # rad/s, A or D alone
        self.curve_turn = self.declare_parameter('curve_turn', 0.7).value  # rad/s, with W or S
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.held = set()

    def command(self):
        w, a, s, d = (k in self.held for k in 'wasd')
        forward = (w - s) * self.speed
        turn = (a - d) * (self.curve_turn if forward else self.spin)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(forward), float(turn)
        return cmd


def main():
    rclpy.init()
    node = WasdDrive()
    root = tk.Tk()
    root.title('WASD drive')
    label = tk.Label(root, font=('monospace', 14), width=34, height=6, justify='left')
    label.pack()
    pending = {}  # key -> scheduled release

    # X11 repeats a held key as release + press pairs, so a release only
    # counts if no new press follows within 60 ms.
    def press(e):
        k = e.keysym.lower()
        if k in pending:
            root.after_cancel(pending.pop(k))
        node.held.add(k)

    def release(e):
        k = e.keysym.lower()
        pending[k] = root.after(60, lambda: (node.held.discard(k), pending.pop(k, None)))

    def tick():
        cmd = node.command()
        node.pub.publish(cmd)
        label.config(text=f'Click here, then hold W A S D.\n\n'
                          f'forward {cmd.linear.x:+.2f} m/s\nturn    {cmd.angular.z:+.2f} rad/s\n\n'
                          f'Close the window to quit.')
        root.after(50, tick)  # 20 commands a second

    root.bind('<KeyPress>', press)
    root.bind('<KeyRelease>', release)
    root.bind('<FocusOut>', lambda e: node.held.clear())  # never keep driving unseen
    tick()
    try:
        root.mainloop()
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
