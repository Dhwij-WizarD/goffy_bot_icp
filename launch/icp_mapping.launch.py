from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('goffy_bot_icp')

    robot_description_file = PathJoinSubstitution([
        pkg_share,
        'urdf',
        'goffy_bot.urdf.xacro',
    ])

    robot_description_content = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', robot_description_file]),
        value_type=str,
    )

    world_file = PathJoinSubstitution([
        pkg_share,
        'worlds',
        'custom_world.sdf',
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            ])
        ),
        launch_arguments={'gz_args': ['-r -v 4 ', world_file]}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content},
                    {'use_sim_time': True}],
        output='screen',
    )

    # LiDAR + clock only (no IMU, no wheel odom fusion)
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_lidar_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'goffy_bot',
            '-x', '-8.0',
            '-y', '5.0',
            '-z', '0.1',
        ],
        output='screen',
    )

    spawn_robot = TimerAction(period=5.0, actions=[spawn_robot_node])

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_base_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    start_joint_state_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_node,
            on_exit=[joint_state_spawner],
        )
    )

    start_diff_drive_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    rviz_file = PathJoinSubstitution([
        pkg_share,
        'rviz',
        'icp_mapping.rviz',
    ])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    icp_mapper_node = Node(
        package='goffy_bot_icp',
        executable='icp_mapper_node',
        name='icp_mapper',
        sigterm_timeout='60',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        gz_bridge,
        start_joint_state_controller,
        start_diff_drive_controller,
        spawn_robot,
        rviz_node,
        icp_mapper_node,
    ])
