#!/usr/bin/env python3
"""Walks to a point on the SLAM map.

  map_goal.py                      the planner node (started by nav.launch.py with slam:=true)
  map_goal.py send 3.5 1.2 [90]    x and y in metres on the map, heading in degrees if it matters
  map_goal.py cancel

The goal is a geometry_msgs/PoseStamped on `goal_pose`, which is what the 2D goal button of
rviz and Foxglove sends. Every second it plans a way over `map` (slam_toolbox) plus what the
camera and the ToF sensors see (obstacles/grid), publishes it as `plan` and drives cmd_vel
along it. Unseen parts of the map may be crossed. It stops and waits when the position or
the lidar goes stale, and gives up after give_up_s without a way. Progress goes to
mission/status, mission/cancel stops it, the same as the GPS waypoint follower.
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from vector_nav.follower import Follower, Limits, clamp, wrap
from vector_nav.planner import CostMap, plan

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MapGoal(Node):
    def __init__(self):
        super().__init__('map_goal')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.follower = Follower(Limits(max_v=p('max_v', 0.10), max_w=p('max_w', 0.4), arrive=p('arrive_m', 0.12),
                                        stop=p('stop_m', 0.40), sidestep_after=p('sidestep_after', 4.0)))
        self.radius, self.soft = p('radius', 0.30), p('soft', 0.25)
        self.turn_tol = math.radians(p('turn_tol_deg', 6.0))
        self.give_up_s = p('give_up_s', 30.0)
        self.map = self.near = self.goal = self.mode = None
        self.status, self.waiting = '', False
        self.scan_t = self.planned_t = self.way_t = 0.0
        self.free, self.side, self.free_t = math.inf, 1, 0.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'mission/status', LATCHED)
        self.plan_pub = self.create_publisher(Path, 'plan', LATCHED)
        self.create_subscription(OccupancyGrid, 'map', lambda m: setattr(self, 'map', m), LATCHED)
        self.create_subscription(OccupancyGrid, 'obstacles/grid', lambda m: setattr(self, 'near', m), 2)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, 'obstacles/clearance', self.on_clearance, 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(String, 'gait_node/mode', self.on_mode, LATCHED)
        self.create_service(Trigger, 'mission/cancel', self.on_cancel)
        self.create_timer(0.1, self.tick)
        self.set_status('idle')

    def set_status(self, text):
        if text != self.status:
            self.status = text
            self.status_pub.publish(String(data=text))
            self.get_logger().info(text)

    def on_scan(self, _):
        self.scan_t = time.monotonic()

    def on_clearance(self, msg):
        if len(msg.data) >= 2:
            self.free, self.side, self.free_t = msg.data[0], 1 if msg.data[1] >= 0 else -1, time.monotonic()

    def on_mode(self, msg):
        # sitting down, an e-stop or a dropped leg ends it: it mustn't walk on after a wake
        self.mode = msg.data
        if self.mode != 'walk' and self.goal:
            self.stop(f'cancelled: robot is {self.mode}')

    def on_cancel(self, req, res):
        self.stop('cancelled')
        res.success = True
        return res

    def stop(self, status):
        if self.goal:
            self.cmd.publish(Twist())
            self.plan_pub.publish(Path(header=self.map.header))
        self.goal = None
        self.follower.cancel()
        self.set_status(status)

    def on_goal(self, msg):
        self.status = ''  # every goal gets an answer
        if self.goal:
            self.stop('')
        if self.mode not in (None, 'walk'):
            return self.set_status(f'rejected: robot is {self.mode}')
        if self.map is None:
            return self.set_status('rejected: no map yet')
        frame = msg.header.frame_id or 'map'
        p, yaw = msg.pose.position, yaw_of(msg.pose.orientation)
        if not all(map(math.isfinite, (p.x, p.y, yaw))):
            return self.set_status('rejected: not a position')
        x, y = p.x, p.y
        if frame != 'map':
            tf = self.pose(frame, 1e9)
            if tf is None:
                return self.set_status(f'rejected: unknown frame {frame}')
            c, s = math.cos(tf[2]), math.sin(tf[2])
            x, y, yaw = tf[0] + c * x - s * y, tf[1] + s * x + c * y, wrap(yaw + tf[2])
        q = msg.pose.orientation
        self.goal = (x, y, yaw if q.x or q.y or q.z or q.w else None)
        self.follower.cancel()
        self.follower.blocked_since = None
        self.planned_t, self.way_t = 0.0, time.monotonic()
        self.set_status('planning')

    def pose(self, frame, max_age=1.0):
        """(x, y, yaw) of a frame on the map, None if it isn't known or older than max_age."""
        try:
            tf = self.tf.lookup_transform('map', frame, Time())
        except TransformException:
            return None
        if (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9 > max_age:
            return None
        return tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)

    def near_points(self):
        """obstacles/grid as points on the map, () when there's none or it's old."""
        g, odom = self.near, self.pose('odom')
        if g is None or odom is None or (self.get_clock().now() - Time.from_msg(g.header.stamp)).nanoseconds > 2e9:
            return ()
        i, j = np.nonzero(np.asarray(g.data, np.int8).reshape(g.info.height, g.info.width) > 50)
        x = g.info.origin.position.x + (j + 0.5) * g.info.resolution
        y = g.info.origin.position.y + (i + 0.5) * g.info.resolution
        c, s = math.cos(odom[2]), math.sin(odom[2])
        return np.stack([odom[0] + c * x - s * y, odom[1] + s * x + c * y], axis=1)

    def find_way(self, at):
        m = self.map
        grid = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        corner = (m.info.origin.position.x, m.info.origin.position.y)
        costs = CostMap(grid, m.info.resolution, corner, self.near_points(), self.radius, self.soft)
        points = plan(costs, at[:2], self.goal[:2])
        path = Path(header=m.header)
        for x, y in [at[:2]] + (points or []):
            s = PoseStamped(header=m.header)
            s.pose.position.x, s.pose.position.y, s.pose.orientation.w = float(x), float(y), 1.0
            path.poses.append(s)
        self.plan_pub.publish(path)
        return points

    def tick(self):
        if not self.goal:
            return
        now, at = time.monotonic(), self.pose('base_link')
        if at is None or now - self.scan_t > 1.5:
            if not self.waiting:
                self.cmd.publish(Twist())
                self.waiting = True
            self.way_t = now
            return self.set_status('waiting for position' if at is None else 'waiting for the lidar')
        self.waiting = False
        arrived = self.follower.points and not self.follower.active
        if not arrived and now - self.planned_t > 1.0:
            self.planned_t = now
            points = self.find_way(at)
            if points:
                self.way_t = now
                self.follower.reroute(points)
            else:
                self.follower.cancel()
                self.cmd.publish(Twist())
                if now - self.way_t > self.give_up_s:
                    return self.stop('failed: no way there')
                return self.set_status('no way there, looking again')
        if not self.follower.points:
            return
        t = Twist()
        if not arrived:
            free = self.free if now - self.free_t < 1.0 else math.inf
            t.linear.x, t.linear.y, t.angular.z, status = self.follower.update(*at, t=now, free=free, side=self.side)
            if self.follower.active:
                self.cmd.publish(t)
                left = math.dist(at[:2], self.follower.points[self.follower.index]) + sum(
                    math.dist(a, b) for a, b in zip(self.follower.points[self.follower.index:],
                                                    self.follower.points[self.follower.index + 1:]))
                doing = status.split(', ')[2:]
                return self.set_status(', '.join([f'to the goal, {left:.1f} m'] + doing))
        err = 0.0 if self.goal[2] is None else wrap(self.goal[2] - at[2])
        if abs(err) < self.turn_tol:
            return self.stop('done')
        t.angular.z = clamp(err, self.follower.lim.max_w)
        self.cmd.publish(t)
        self.set_status('at the goal, turning')


def send(args):
    rclpy.init()
    node = rclpy.create_node('map_goal_send')
    if args == ['cancel']:
        client = node.create_client(Trigger, 'mission/cancel')
        client.wait_for_service(timeout_sec=5.0)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        return print('cancelled' if future.done() else 'no planner running')
    g = PoseStamped()
    g.header.frame_id = 'map'
    g.pose.position.x, g.pose.position.y = float(args[0]), float(args[1])
    if len(args) > 2:
        yaw = math.radians(float(args[2]))
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    else:
        g.pose.orientation.w = 0.0  # no heading asked for
    pub = node.create_publisher(PoseStamped, 'goal_pose', 10)
    end = time.time() + 5
    while pub.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(g)
    rclpy.spin_once(node, timeout_sec=0.5)
    print('sent' if pub.get_subscription_count() else 'no planner running')


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ('send', 'cancel'):
        return send(sys.argv[2:] if sys.argv[1] == 'send' else ['cancel'])
    rclpy.init()
    rclpy.spin(MapGoal())


if __name__ == '__main__':
    main()
