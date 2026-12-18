import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def generate_launch_description():
    gazebo_share = get_package_share_directory('robohand_gazebo')
    desc_share = get_package_share_directory('robohand_description')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    use_rviz = LaunchConfiguration('use_rviz')

    xacro_file = os.path.join(desc_share, 'urdf', 'robohand.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # Controller parameters. gz_ros2_control hands this file to the
    # controller_manager (for update_rate / controller types), but the
    # per-controller sections must be passed explicitly to each spawner
    # in ros2_control >= 2.x — otherwise controllers load with empty params.
    ctrl_yaml = os.path.join(gazebo_share, 'config', 'controllers.yaml')

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager',
                       '--param-file', ctrl_yaml],
            output='screen',
        )

    # Gazebo server + client
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world], 'on_exit_shutdown': 'true'}.items(),
    )

    # Spawn the robot at the origin
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robohand',
            '-topic', 'robot_description',
            '-z', '0.2',
        ],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    # Bridge: /clock, LiDAR scan and IMU into ROS 2.
    # dynamic_pose/info (gz Pose_V -> TFMessage) streams ground-truth poses
    # of every non-static entity: used by auto_initial_pose and by the
    # pick_carry_demo's closed-loop grasp alignment (AMCL alone is ~7 cm
    # off, the gripper needs ~1 cm).
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/world/robohand_warehouse/dynamic_pose/info'
            '@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        output='screen',
    )

    # EKF sensor fusion: wheel odometry + IMU -> /odometry/filtered + TF.
    # ekf_node is a LIFECYCLE node in modern robot_localization: it must be
    # launched as a LifecycleNode with autostart, otherwise it stays
    # unconfigured and never publishes the odom -> base_footprint TF.
    ekf = LifecycleNode(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace='',
        output='screen',
        autostart=True,
        parameters=[
            os.path.join(gazebo_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
    )

    # Start controllers once the robot is spawned
    spawn_spawner = RegisterEventHandler(
        OnProcessStart(
            target_action=spawn,
            on_start=[
                TimerAction(
                    period=3.0,
                    actions=[
                        spawner('joint_state_broadcaster'),
                        spawner('diff_drive_controller'),
                        spawner('arm_controller'),
                        spawner('gripper_controller'),
                    ],
                )
            ],
        )
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(desc_share, 'rviz', 'robohand.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(gazebo_share, 'worlds', 'warehouse.sdf'),
            description='Full path to the world file',
        ),
        DeclareLaunchArgument('use_rviz', default_value='false'),

        gazebo,
        robot_state_publisher,
        spawn,
        bridge,
        ekf,
        spawn_spawner,
        rviz,
    ])
