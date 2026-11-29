#!/usr/bin/env python3
"""Measure how far the robot is from the planned path, for any controller.

Prints running statistics every 10 s, split into straight passes and turns,
so different controllers can be compared on the same path.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, Odometry


class TrackingError(Node):
    def __init__(self):
        super().__init__('tracking_error')
        self.label = self.declare_parameter('label', 'controller').value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, 'coverage_path', self.on_path, latched)
        self.create_subscription(Odometry, '/scout_mini/odom', self.on_odom, 10)
        self.create_timer(10.0, self.report)
        self.pts, self.is_turn = [], []
        self.idx = 0
        self.started = False
        self.finished = False
        self.finished = False
        self.stats = {'straight': [], 'turn': []}

    def on_path(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts == self.pts:
            return
        self.pts = pts
        # A point is "turn" if the path heading changes noticeably within 0.5 m.
        hd = [math.atan2(pts[min(i + 1, len(pts) - 1)][1] - pts[max(i - 1, 0)][1],
                         pts[min(i + 1, len(pts) - 1)][0] - pts[max(i - 1, 0)][0])
              for i in range(len(pts))]
        self.is_turn = []
        for i in range(len(pts)):
            a, b = max(0, i - 5), min(len(pts) - 1, i + 5)
            d = math.atan2(math.sin(hd[b] - hd[a]), math.cos(hd[b] - hd[a]))
            self.is_turn.append(abs(d) > 0.2)
        self.idx = 0
        self.started = False
        self.finished = False

    def on_odom(self, msg):
        if not self.pts:
            return
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        # Search only near the last match, so a neighbouring pass isn't picked.
        lo, hi = max(0, self.idx - 10), min(len(self.pts), self.idx + 60)
        i = min(range(lo, hi),
                key=lambda k: (self.pts[k][0] - x) ** 2 + (self.pts[k][1] - y) ** 2)
        self.idx = i
        if i >= len(self.pts) - 3:
            self.finished = True      # reached the end: stop counting
        if self.finished:
            return
        if not self.started:
            # Start measuring when the robot reaches the start of the first
            # row (before that it is still driving the lead-in from its spawn).
            sx, sy = self.pts[0]
            if math.hypot(sx - x, sy - y) > 0.4:
                return
            self.started = True
            self.get_logger().info('Robot reached the first row; measuring drift.')
        err = math.hypot(self.pts[i][0] - x, self.pts[i][1] - y)
        self.stats['turn' if self.is_turn[i] else 'straight'].append(err)

    def report(self):
        if not self.pts:
            return
        pct = 100.0 * self.idx / max(1, len(self.pts) - 1)
        parts = []
        for k in ('straight', 'turn'):
            e = self.stats[k]
            if e:
                parts.append(f'{k}: mean {sum(e) / len(e) * 100:4.1f} cm, '
                             f'max {max(e) * 100:4.1f} cm')
        self.get_logger().info(f'[{self.label}] {pct:3.0f}% | ' + ' | '.join(parts))


def main():
    rclpy.init()
    node = TrackingError()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
