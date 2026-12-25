"""Where the robot is and how it gets somewhere, one of two ways:
  slam:=false  GNSS, compass and the GPS waypoint follower (vector_nav/config/localization.yaml)
  slam:=true   the lidar: slam_toolbox maps the surroundings, map_goal.py walks to a point on the
               map (vector_nav/config/slam.yaml). Needs scan, imu and odom/legs, no GNSS or compass
The obstacle node the follower listens to is started by robot.launch.py / sim_gazebo.launch.py.

Included by robot.launch.py and sim_gazebo.launch.py with nav:=true. GNSS needs gnss/fix,
imu (with an absolute heading) and odom/legs from gait_node. Send it somewhere with:
  ros2 run vector_nav waypoints.py send 44.43510,26.10310 44.43520,26.10290
  ros2 run vector_nav map_goal.py send 3.5 1.2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('vector_nav'), 'config', 'localization.yaml')
    slam_config = os.path.join(get_package_share_directory('vector_nav'), 'config', 'slam.yaml')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    params = [config, sim_time]
    slam = LaunchConfiguration('slam')
    declination = {'magnetic_declination_radians':
                   ParameterValue(LaunchConfiguration('declination'), value_type=float)}

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('slam', default_value='false', description='lidar SLAM instead of GNSS'),
        DeclareLaunchArgument('cmd_topic', default_value='cmd_vel',
                              description='cmd_vel/nav when the link manager runs (links:=true)'),
        DeclareLaunchArgument('declination', default_value='0.0',
                              description='rad, east positive; 0 because imu_node already turns its heading '
                                          'to true north (declination_deg), as Gazebo\'s IMU gives it'),

        Node(package='robot_localization', executable='ekf_node', name='ekf_odom', parameters=params,
             remappings=[('odometry/filtered', 'odometry/local')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_map', parameters=params,
             remappings=[('odometry/filtered', 'odometry/global')], condition=UnlessCondition(slam)),
        Node(package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
             parameters=params + [declination],
             remappings=[('gps/fix', 'gnss/fix'), ('gps/filtered', 'gnss/filtered'),
                         ('odometry/filtered', 'odometry/global')],
             condition=UnlessCondition(slam)),
        Node(package='vector_nav', executable='waypoints.py', name='waypoint_follower', parameters=params,
             remappings=[('cmd_vel', LaunchConfiguration('cmd_topic'))], condition=UnlessCondition(slam)),

        # their launch file also configures and activates it (a lifecycle node)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': slam_config,
                              'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
            condition=IfCondition(slam)),
        Node(package='vector_nav', executable='map_goal.py', name='map_goal', parameters=[slam_config, sim_time],
             remappings=[('cmd_vel', LaunchConfiguration('cmd_topic'))], condition=IfCondition(slam)),
    ])
