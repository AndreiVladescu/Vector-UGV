"""SLAM in Gazebo: with no GNSS the robot maps two rooms with the lidar, goes through the door
to a goal in the other room and around a crate that's put in its way after it set off."""
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(__file__))
from gz_helpers import gazebo_launch, GazeboTest  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
GOAL = (4.8, -0.6)
CRATE = (0.9, 0.75, 0.3)  # x, y, side
SDF = ("<sdf version='1.9'><model name='late'><static>true</static><pose>{} {} 0.2 0 0 0</pose><link name='l'>"
       "<collision name='c'><geometry><box><size>{s} {s} 0.4</size></box></geometry></collision>"
       "<visual name='v'><geometry><box><size>{s} {s} 0.4</size></box></geometry></visual></link></model></sdf>")


def boxes():
    """(x, y, w, h) of everything standing in rooms.sdf, and the late crate."""
    world = ET.parse(os.path.join(get_package_share_directory('vector_bringup'), 'worlds', 'rooms.sdf'))
    out = [(CRATE[0], CRATE[1], CRATE[2], CRATE[2])]
    for c in world.findall(".//model[@name='rooms']/link/collision"):
        x, y = map(float, c.find('pose').text.split()[:2])
        w, h = map(float, c.find('.//size').text.split()[:2])
        out.append((x, y, w, h))
    return out


def outside(p, b):
    """Distance from points p (n, 2) to the box, 0 inside."""
    d = np.abs(p - np.array(b[:2])) - np.array(b[2:]) / 2
    return np.hypot(*np.maximum(d, 0).T)


@pytest.mark.launch_test
def generate_test_description():
    return gazebo_launch(world='rooms', nav='true', slam='true')


class TestSlam(GazeboTest):

    def test_maps_and_walks_to_a_goal(self):
        status, maps, legs, track = [], [], [], []
        self.node.create_subscription(String, '/mission/status', lambda m: status.append(m.data), LATCHED)
        self.node.create_subscription(OccupancyGrid, '/map', maps.append, LATCHED)
        self.node.create_subscription(Odometry, '/odometry/local', legs.append, 10)
        self.node.create_subscription(
            Odometry, '/ground_truth', lambda m: track.append((m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        tf = Buffer()
        TransformListener(tf, self.node)
        self.wait_for_sim()
        end = time.time() + 30
        while time.time() < end and not maps:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(maps, 'no /map from slam_toolbox')
        self.spin_for(2.0)

        send = subprocess.run(['ros2', 'run', 'vector_nav', 'map_goal.py', 'send', str(GOAL[0]), str(GOAL[1]), '-90'],
                              capture_output=True, text=True, timeout=30)
        self.assertIn('sent', send.stdout, send.stdout + send.stderr)
        self.spin_for(3.0)
        env = dict(os.environ, GZ_PARTITION=f'vector_test_{os.getpid()}')
        r = subprocess.run(['gz', 'service', '-s', '/world/rooms/create', '--reqtype', 'gz.msgs.EntityFactory',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req',
                            f'sdf: "{SDF.format(CRATE[0], CRATE[1], s=CRATE[2])}"'],
                           env=env, capture_output=True, text=True, timeout=20)
        self.assertIn('true', r.stdout, r.stdout + r.stderr)

        end = time.time() + 300
        while time.time() < end and not (status and (status[-1] == 'done' or 'failed' in status[-1])):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.spin_for(3.0)

        p = self.odom.pose.pose
        yaw = math.atan2(2 * (p.orientation.w * p.orientation.z), 1 - 2 * p.orientation.z ** 2)
        t = tf.lookup_transform('map', 'base_link', Time()).transform.translation
        slam_err = math.hypot(t.x - p.position.x, t.y - p.position.y)
        o = legs[-1].pose.pose.position
        legs_err = math.hypot(o.x - p.position.x, o.y - p.position.y)
        goal_err = math.hypot(p.position.x - GOAL[0], p.position.y - GOAL[1])
        track = np.array(track)
        walked = np.hypot(*np.diff(track[::20], axis=0).T).sum()
        closest = min(outside(track, b).min() for b in boxes())

        m = maps[-1]
        grid = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        i, j = np.nonzero(grid > 60)
        cells = np.stack([m.info.origin.position.x + (j + 0.5) * m.info.resolution,
                          m.info.origin.position.y + (i + 0.5) * m.info.resolution], axis=1)
        off = np.min([outside(cells, b) for b in boxes()], axis=0)
        seen = (grid >= 0).sum() * m.info.resolution ** 2
        print(f'\n--- slam: {status[-1] if status else None}, walked {walked:.1f} m, ended {goal_err:.2f} m from the '
              f'goal facing {math.degrees(yaw):.0f} deg\nposition error: slam {slam_err:.3f} m, legs and gyro alone '
              f'{legs_err:.3f} m\nnearest to anything: {closest:.2f} m from the body centre\nmap: {seen:.0f} m2 seen, '
              f'{len(cells)} wall cells, {np.mean(off < 0.1) * 100:.0f} % within 10 cm of a real wall ---')
        print('status: ' + ' | '.join(dict.fromkeys(s.split(',')[0] + (',' + s.split(',')[2] if s.count(',') > 1 else '')
                                                    for s in status)))
        self.assertEqual(status[-1] if status else None, 'done')
        self.assertLess(goal_err, 0.3)
        self.assertLess(abs(math.degrees(yaw) + 90), 15)
        self.assertLess(slam_err, 0.15)
        self.assertGreater(closest, 0.2)
        self.assertGreater(np.mean(off < 0.1), 0.9)
        self.assertGreater(seen, 25)
