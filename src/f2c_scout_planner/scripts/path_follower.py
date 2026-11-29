#!/usr/bin/env python3
"""Pure Pursuit path follower for the Scout Mini (skid-steer).

Subscribes to the Fields2Cover path and the robot's odometry, and publishes
velocity commands so the robot drives along the path. Works directly in the
odom frame, so no TF is needed.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist, PointStamped


class PurePursuit:
    """Steering logic only (no ROS), so it can be tested on its own."""

    def __init__(self, lookahead=0.6, max_v=0.5, max_w=1.2,
                 rotate_thresh=1.0, goal_tol=0.2, search_window=40,
                 turn_lookahead=0.35, turn_v=0.25, turn_detect_dist=1.0,
                 turn_angle=0.25):
        self.L_straight = lookahead
        self.v_straight = max_v
        # On curved parts of the path (the U-turns) drive slower and aim
        # closer, so the robot can hug the tight curve.
        self.L_turn = turn_lookahead
        self.v_turn = turn_v
        self.turn_detect_dist = turn_detect_dist  # m of path to look ahead
        self.turn_angle = turn_angle              # rad of heading change = turn
        self.L = lookahead
        self.max_v = max_v
        self.max_w = max_w
        self.rotate_thresh = rotate_thresh  # rad: turn in place above this
        self.goal_tol = goal_tol
        self.window = search_window          # points ahead to search
        self.pts = []
        self.idx = 0                         # progress along the path
        self.done = False

    def set_path(self, pts):
        self.pts = pts
        self.idx = 0
        self.done = False
        # Path heading at each point, and cumulative distance along the path.
        self.heading, self.dist = [], [0.0]
        for i in range(len(pts)):
            j = min(i + 1, len(pts) - 1)
            k = j - 1 if j == i else i
            self.heading.append(math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0]))
            if i > 0:
                self.dist.append(self.dist[-1] + math.hypot(
                    pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))

    def in_turn(self, i):
        """True if the path bends within the next turn_detect_dist metres."""
        h0 = self.heading[i]
        j = i
        while j < len(self.pts) - 1 and self.dist[j] - self.dist[i] < self.turn_detect_dist:
            j += 1
            d = math.atan2(math.sin(self.heading[j] - h0), math.cos(self.heading[j] - h0))
            if abs(d) > self.turn_angle:
                return True
        return False

    def step(self, x, y, yaw):
        """Return (v, w, target) for the current robot pose."""
        if self.done or not self.pts:
            return 0.0, 0.0, None
        n = len(self.pts)

        # Nearest point, searched only a little ahead of the current progress.
        # This stops the robot jumping to a neighbouring swath where the
        # path crosses itself.
        end = min(n, self.idx + self.window)
        best = min(range(self.idx, end),
                   key=lambda i: (self.pts[i][0] - x) ** 2 + (self.pts[i][1] - y) ** 2)
        self.idx = best

        # Finished?
        gx, gy = self.pts[-1]
        if self.idx >= n - 2 and math.hypot(gx - x, gy - y) < self.goal_tol:
            self.done = True
            return 0.0, 0.0, None

        # Slow down and aim closer on the curved parts of the path.
        if self.in_turn(self.idx):
            self.L, self.max_v = self.L_turn, self.v_turn
        else:
            self.L, self.max_v = self.L_straight, self.v_straight

        # Lookahead point: first path point at least L away from the robot.
        t = self.idx
        while t < n - 1 and math.hypot(self.pts[t][0] - x, self.pts[t][1] - y) < self.L:
            t += 1
        tx, ty = self.pts[t]

        # Target in the robot frame.
        dx, dy = tx - x, ty - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(ly, lx)
        dist = math.hypot(lx, ly)

        if abs(alpha) > self.rotate_thresh:
            # Target is far off to the side: turn on the spot (skid-steer can).
            v = 0.0
            w = math.copysign(self.max_w * 0.6, alpha)
        else:
            v = self.max_v
            if t == n - 1:                   # slow down for the final point
                v = min(v, max(0.1, dist))
            curvature = 2.0 * ly / max(dist * dist, 1e-6)
            w = v * curvature
            if abs(w) > self.max_w:          # too sharp: slow down to keep the turn
                v *= self.max_w / abs(w)
                w = math.copysign(self.max_w, w)
        return v, w, (tx, ty)


def _line(a, b, step):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            for i in range(n)]


def lead_in_points(robot_xy, path_pts, approach=3.0, step=0.1):
    """Robot -> a point up to `approach` m before the first row -> row start.

    So the robot enters the first row already lined up with it. If the robot
    is already standing behind the row (e.g. spawned lined up in the
    headland), the line-up point is never placed behind the robot, so the
    lead-in is simply a straight drive into the row.
    """
    sx, sy = path_pts[0]
    k = min(5, len(path_pts) - 1)
    dx, dy = path_pts[k][0] - sx, path_pts[k][1] - sy
    norm = math.hypot(dx, dy) or 1.0
    ux, uy = dx / norm, dy / norm
    # How far the robot is behind the row start, measured along the row.
    behind = (sx - robot_xy[0]) * ux + (sy - robot_xy[1]) * uy
    d = min(approach, max(0.0, behind))
    pre = (sx - d * ux, sy - d * uy)
    return _line(robot_xy, pre, step) + _line(pre, (sx, sy), step)


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__('path_follower')
        p = self.declare_parameter
        self.ctrl = PurePursuit(
            lookahead=p('lookahead', 0.6).value,
            max_v=p('max_linear_vel', 0.5).value,
            max_w=p('max_angular_vel', 1.2).value,
            goal_tol=p('goal_tolerance', 0.2).value,
            turn_lookahead=p('turn_lookahead', 0.35).value,
            turn_v=p('turn_linear_vel', 0.25).value,
        )
        odom_topic = p('odom_topic', '/scout_mini/odom').value
        cmd_topic = p('cmd_vel_topic', '/scout_mini/cmd_vel').value

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, 'coverage_path', self.on_path, latched)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.target_pub = self.create_publisher(PointStamped, 'lookahead_point', 10)

        self.pose = None
        self.raw_path = []
        self.lead_added = False
        self.frame = 'odom'
        self.create_timer(0.05, self.control)        # 20 Hz
        self.create_timer(5.0, self.report)

    def on_path(self, msg):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if pts == self.raw_path:
            return          # same path re-sent by the planner: keep progress
        self.frame = msg.header.frame_id or 'odom'
        self.raw_path = pts
        self.lead_added = False   # lead-in is added once the robot pose is known
        self.get_logger().info(f'Got path with {len(pts)} points.')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def control(self):
        if self.pose is None or not self.raw_path:
            return
        if not self.lead_added:
            lead = lead_in_points(self.pose[:2], self.raw_path)
            self.ctrl.set_path(lead + self.raw_path)
            self.lead_added = True
            self.get_logger().info(
                f'Added lead-in ({len(lead)} points): robot -> up to 3 m before the first row '
                '-> straight in. Following.')
        was_done = self.ctrl.done
        v, w, target = self.ctrl.step(*self.pose)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        if target is not None:
            pt = PointStamped()
            pt.header.frame_id = self.frame
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.point.x, pt.point.y = target
            self.target_pub.publish(pt)
        if self.ctrl.done and not was_done:
            self.get_logger().info('Coverage path complete. Robot stopped.')

    def report(self):
        if self.ctrl.pts and not self.ctrl.done:
            pct = 100.0 * self.ctrl.idx / max(1, len(self.ctrl.pts) - 1)
            self.get_logger().info(f'Progress: {pct:.0f}%')


def main():
    rclpy.init()
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())   # stop the robot on exit
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
