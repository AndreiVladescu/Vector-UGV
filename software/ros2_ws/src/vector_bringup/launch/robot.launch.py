"""Robot bring-up without Gazebo: ros2_control, gait node, optional rviz.

  ros2 launch vector_bringup robot.launch.py                       # mock joints (kinematic sim)
  ros2 launch vector_bringup robot.launch.py hardware:=can          # leg nodes on can0
  ros2 launch vector_bringup robot.launch.py hardware:=can can_interface:=vcan0   # sim_legs
  gnss_port:=/dev/ttyAMA0 [gnss_baud:=115200]   NMEA GNSS on a UART: gnss/fix, gnss/vel
  io_port:=/dev/ttyAMA2                         the carrier's IO MCU: scan, gnss/fix, lora/rx, io/crsf
                                                (with elrs_port:=io for the radio behind it)
      [lidar_model:=ld19]                       lds02rr (default), or ld06 / ld19 on J-LIDAR
  imu:=true [imu_bus:=/dev/i2c-1]               LSM6DSV16X and the nose compass: imu, mag
  nav:=true                                     EKFs, navsat_transform, waypoint follower
      [slam:=true]                              lidar SLAM and goals on its map instead of GNSS
  links:=true [elrs_port:=/dev/ttyAMA2] [lte_at_port:=/dev/ttyUSB2]
      the link manager owns cmd_vel (radio > cmd_vel/teleop > cmd_vel/nav) and sits the robot
      down when every link is gone; teleop then goes to cmd_vel/teleop
  blackbox_dir:=~/.ros/blackbox                 where the black box saves (always running)

Drive it with: ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from common import geometry_params  # noqa: E402


def generate_launch_description():
    desc = get_package_share_directory('vector_description')
    bringup = get_package_share_directory('vector_bringup')
    gait = get_package_share_directory('vector_gait')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'vector.urdf.xacro'),
                 ' hardware:=', LaunchConfiguration('hardware'),
                 ' can_interface:=', LaunchConfiguration('can_interface')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='mock', description='mock or can'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('slam', default_value='false', description='with nav: lidar SLAM instead of GNSS'),
        DeclareLaunchArgument('gnss_port', default_value='', description='serial port of an NMEA receiver'),
        DeclareLaunchArgument('gnss_baud', default_value='115200'),
        DeclareLaunchArgument('io_port', default_value='', description="UART of the carrier's IO MCU"),
        DeclareLaunchArgument('lidar_model', default_value='lds02rr', description='lds02rr, ld06 or ld19'),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('imu_bus', default_value='/dev/i2c-1'),
        DeclareLaunchArgument('links', default_value='false'),
        DeclareLaunchArgument('blackbox_dir', default_value='~/.ros/blackbox'),
        DeclareLaunchArgument('elrs_port', default_value='', description='UART of the ExpressLRS receiver'),
        DeclareLaunchArgument('lte_at_port', default_value='', description='AT port of the LTE modem'),
        DeclareLaunchArgument('page_key', default_value='', description='?key= the operator page asks for'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}]),

        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[os.path.join(bringup, 'config', 'controllers.yaml')],
            remappings=[('~/robot_description', '/robot_description')],
            # nothing works without it, so start over as a whole (docker restarts the container)
            on_exit=[Shutdown(reason='ros2_control_node is gone')]),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', 'leg_controller', 'leg_power']),

        Node(
            package='vector_gait',
            executable='gait_node',
            parameters=[
                os.path.join(gait, 'config', 'gait.yaml'),
                geometry_params(os.path.join(desc, 'config', 'legs.yaml')),
                {'start_down': ParameterValue(PythonExpression(["'", LaunchConfiguration('hardware'), "' == 'can'"]), value_type=bool)},
                # with operators around, someone wakes it
                {'stand_at_start': ParameterValue(PythonExpression(["'", LaunchConfiguration('links'), "' != 'true'"]), value_type=bool)},
                # the link manager streams while someone drives: silence means stop
                {'cmd_timeout': ParameterValue(PythonExpression(["0.5 if '", LaunchConfiguration('links'), "' == 'true' else 0.0"]), value_type=float)},
                # with nav, odom -> base_link comes from the EKF instead
                {'publish_odom_tf': ParameterValue(PythonExpression(["'", LaunchConfiguration('nav'), "' != 'true'"]), value_type=bool)}]),

        Node(
            package='nmea_navsat_driver',
            executable='nmea_serial_driver',
            name='gnss',
            parameters=[{'port': LaunchConfiguration('gnss_port'),
                         'baud': ParameterValue(LaunchConfiguration('gnss_baud'), value_type=int),
                         'frame_id': 'gnss'}],
            remappings=[('fix', 'gnss/fix'), ('vel', 'gnss/vel'), ('heading', 'gnss/heading'),
                        ('time_reference', 'gnss/time')],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('gnss_port'), "' != ''"]))),

        # the IO MCU: lidar, GNSS (through nmea_topic_driver), LoRa, ELRS frames, housekeeping
        Node(
            package='vector_io',
            executable='io_bridge.py',
            parameters=[{'port': LaunchConfiguration('io_port'), 'lidar_model': LaunchConfiguration('lidar_model')}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('io_port'), "' != ''"]))),
        Node(
            package='nmea_navsat_driver',
            executable='nmea_topic_driver',
            name='gnss',
            parameters=[{'frame_id': 'gnss'}],
            remappings=[('nmea_sentence', 'gnss/nmea_sentence'), ('fix', 'gnss/fix'), ('vel', 'gnss/vel'),
                        ('heading', 'gnss/heading'), ('time_reference', 'gnss/time')],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('io_port'), "' != ''"]))),

        Node(
            package='vector_imu',
            executable='imu_node.py',
            name='imu',
            parameters=[os.path.join(get_package_share_directory('vector_imu'), 'config', 'imu.yaml'),
                        {'bus': LaunchConfiguration('imu_bus')}],
            condition=IfCondition(LaunchConfiguration('imu'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'nav.launch.py')),
            launch_arguments={'slam': LaunchConfiguration('slam'), 'cmd_topic': PythonExpression(
                ["'cmd_vel/nav' if '", LaunchConfiguration('links'), "' == 'true' else 'cmd_vel'"])}.items(),
            condition=IfCondition(LaunchConfiguration('nav'))),

        # the last two minutes, saved on an e-stop, a leg fault, a fall or ~/save
        Node(
            package='vector_link',
            executable='blackbox.py',
            parameters=[{'dir': LaunchConfiguration('blackbox_dir')}]),
        Node(
            package='vector_link',
            executable='link_manager.py',
            respawn=True, respawn_delay=1.0,
            parameters=[{'lte_at_port': LaunchConfiguration('lte_at_port')}],
            condition=IfCondition(LaunchConfiguration('links'))),
        # obstacles around the robot, for the follower and the operator page's parking HUD
        Node(
            package='vector_nav',
            executable='obstacles.py',
            name='obstacles',
            parameters=[os.path.join(get_package_share_directory('vector_nav'), 'config', 'localization.yaml')],
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('nav'), "' == 'true' or '", LaunchConfiguration('links'), "' == 'true'"]))),

        # the operator page, http://<robot>:8080
        Node(
            package='vector_link',
            executable='operator_page.py',
            parameters=[{'token': ParameterValue(LaunchConfiguration('page_key'), value_type=str),
                         'can_interface': LaunchConfiguration('can_interface')}],
            condition=IfCondition(LaunchConfiguration('links'))),
        Node(
            package='vector_link',
            executable='elrs.py',
            respawn=True, respawn_delay=1.0,
            parameters=[{'port': LaunchConfiguration('elrs_port')}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('elrs_port'), "' != ''"]))),

        # faults, supplies and ToF from the legs: /diagnostics and legs/<leg>/tof
        Node(
            package='vector_hw',
            executable='leg_monitor',
            parameters=[{'can_interface': LaunchConfiguration('can_interface')}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('hardware'), "' == 'can'"]))),

        # VL53L8CX on the nose board: nose/tof/points and nose/tof/depth
        Node(
            package='vector_tof',
            executable='tof_front',
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('hardware'), "' == 'can'"]))),

        Node(
            package='vector_hw',
            executable='power_monitor',
            parameters=[{'can_interface': LaunchConfiguration('can_interface')}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('hardware'), "' == 'can'"]))),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(bringup, 'rviz', 'sim.rviz'),
                       '-f', PythonExpression(["'map' if '", LaunchConfiguration('slam'), "' == 'true' else 'odom'"])],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
