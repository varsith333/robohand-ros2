"""Launch the RoboHand manual/remote-control mode system.

Starts the mode supervisor (mode_manager, latched /robot_mode) together
with the web dashboard (rc_web, http://0.0.0.0:8080/).

Both default to use_sim_time:=FALSE on purpose: rc_web owns the dead-man
stop, and a safety timer that follows the Gazebo clock would freeze
whenever the sim pauses or dies — exactly when a stop matters most.

Usage:
    ros2 launch robohand_control rc.launch.py
    ros2 launch robohand_control rc.launch.py use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Wall clock by default: the dead-man stop must '
                        'keep ticking even if the sim pauses/dies'),

        Node(
            package='robohand_control',
            executable='mode_manager.py',
            name='mode_manager',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='robohand_control',
            executable='rc_web.py',
            name='rc_web',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='robohand_control',
            executable='manip_server.py',
            name='manip_server',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
