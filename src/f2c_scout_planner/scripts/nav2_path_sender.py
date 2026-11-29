#!/usr/bin/env python3
"""Send the Fields2Cover path to Nav2's controller server (FollowPath action).

Nav2 then drives the robot along it with the chosen controller (RPP or MPPI).
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
import copy
import math

from nav_msgs.msg import Path, Odometry
from nav2_msgs.action import FollowPath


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


class Nav2PathSender(Node):
    def __init__(self):
        super().__init__('nav2_path_sender')
        self.controller_id = self.declare_parameter('controller_id', 'RPP').value
        self.client = ActionClient(self, FollowPath, 'follow_path')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, 'coverage_path', self.on_path, latched)
        self.create_subscription(Odometry, '/scout_mini/odom', self.on_odom, 10)
        self.robot_xy = None
        self.sent = False
        self.last_report = None

    def on_odom(self, msg):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def lead_in(self, msg, approach=3.0):
        """Path from the robot onto the first row.

        Nav2 controllers only see the path within their local costmap (~3 m),
        so the path must start where the robot is. The lead-in first goes to a
        point `approach` metres before the row (in the empty headland), then
        straight into the row, so the robot enters the row already lined up.
        """
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        xy = lead_in_points(self.robot_xy, pts, approach)
        start = msg.poses[0]
        poses = []
        for i, (x, y) in enumerate(xy):
            nx, ny = xy[i + 1] if i + 1 < len(xy) else pts[0]
            yaw = math.atan2(ny - y, nx - x)
            p = copy.deepcopy(start)
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z = math.sin(yaw / 2.0)
            p.pose.orientation.w = math.cos(yaw / 2.0)
            poses.append(p)
        dist = sum(math.hypot(xy[i + 1][0] - xy[i][0], xy[i + 1][1] - xy[i][1])
                   for i in range(len(xy) - 1))
        return poses, dist

    def on_path(self, msg):
        if self.sent:
            return  # planner re-sends every second; send to Nav2 only once
        if self.robot_xy is None:
            self.get_logger().info('Waiting for robot odometry...',
                                   throttle_duration_sec=5.0)
            return
        if not self.client.wait_for_server(timeout_sec=0.5):
            self.get_logger().info('Waiting for Nav2 controller server...',
                                   throttle_duration_sec=5.0)
            return
        lead, dist = self.lead_in(msg)
        msg.poses = lead + list(msg.poses)
        self.get_logger().info(
            f'Added a {dist:.1f} m lead-in: robot -> up to 3 m before the first row -> straight in.')
        # Stamp 0 = "use the latest transform", avoids sim/wall clock mismatch.
        msg.header.stamp = Time().to_msg()
        for p in msg.poses:
            p.header.stamp = msg.header.stamp
            p.header.frame_id = msg.header.frame_id
        goal = FollowPath.Goal()
        goal.path = msg
        goal.controller_id = self.controller_id
        self.sent = True
        self.get_logger().info(
            f'Sending path ({len(msg.poses)} poses) to Nav2 controller "{self.controller_id}".')
        fut = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(self.on_accepted)

    def on_accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            # Usually Nav2 is still starting up; the planner re-sends the path
            # every second, so just try again then.
            self.get_logger().warn('Nav2 not ready yet, retrying...')
            self.sent = False
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, fb):
        d = fb.feedback.distance_to_goal
        bucket = int(d // 10)
        if bucket != self.last_report:
            self.last_report = bucket
            self.get_logger().info(f'{d:.0f} m to go, speed {fb.feedback.speed:.2f} m/s')

    def on_result(self, fut):
        status = fut.result().status
        if status == 4:  # SUCCEEDED
            self.get_logger().info('Coverage path complete (Nav2).')
        else:
            self.get_logger().error(f'Nav2 stopped before the end (status {status}).')


def main():
    rclpy.init()
    node = Nav2PathSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
