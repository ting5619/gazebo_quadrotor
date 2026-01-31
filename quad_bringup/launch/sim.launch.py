import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_quad_bringup = get_package_share_directory("quad_bringup")
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    enable_wrench_input_pub = LaunchConfiguration("enable_wrench_input_pub")

    enable_wrench_test = LaunchConfiguration("enable_wrench_test")
    wrench_force_z = LaunchConfiguration("wrench_force_z")
    wrench_rate = LaunchConfiguration("wrench_rate")
    wrench_start_delay = LaunchConfiguration("wrench_start_delay")
    wrench_sine = LaunchConfiguration("wrench_sine")
    wrench_sine_freq = LaunchConfiguration("wrench_sine_freq")
    wrench_sine_amp = LaunchConfiguration("wrench_sine_amp")
    wrench_entity_id = LaunchConfiguration("wrench_entity_id")
    wrench_use_gz_transport = LaunchConfiguration("wrench_use_gz_transport")

    wrench_use_ros_input = LaunchConfiguration("wrench_use_ros_input")
    wrench_ros_input_topic = LaunchConfiguration("wrench_ros_input_topic")

    enable_wrench_verify = LaunchConfiguration("enable_wrench_verify")

    # Robot descriptions
    # - spawn_description: 给 Gazebo 的模型（不要 floating_joint）
    # - control_description: 给 ros2_control / robot_state_publisher（需要 floating_joint）
    spawn_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        ' ',
        PathJoinSubstitution(
            [FindPackageShare("quad_description"), "urdf", "quad_spawn.urdf.xacro"]
        ),
    ])
    control_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        ' ',
        PathJoinSubstitution(
            [FindPackageShare("quad_description"), "urdf", "quad_control.urdf.xacro"]
        ),
    ])

    control_robot_description = {
        "robot_description": ParameterValue(control_description_content, value_type=str)
    }

    # Gazebo Sim
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': PathJoinSubstitution([
            pkg_quad_bringup,
            'worlds',
            'empty.world'
        ])}.items()
    )

    # Spawn entity
    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
    arguments=['-string', spawn_description_content,
                   '-name', 'quadrotor',
                   '-allow_renaming', 'true'],
    )

    # Robot state publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
    parameters=[control_robot_description, {'use_sim_time': True}],
    )

    # ros2_control node
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
    parameters=[control_robot_description, os.path.join(pkg_quad_bringup, "config", "controllers.yaml")],
        output="both",
    )

    # Parameter bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={pkg_quad_bringup}/config/gz_bridge.yaml'],
        output='screen'
    )

    # Spawners
    adrc_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
    arguments=["adrc_controller", "--controller-manager", "/controller_manager"],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Delay controller spawners until gz_spawn_entity is finished.
    # IMPORTANT: spawn joint_state_broadcaster first, then spawn adrc_controller.
    # Spawning both in parallel can lead to confusing states ("already loaded" yet
    # "no controller exists"), especially when controller_manager is still coming up.
    delay_joint_state_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    delay_adrc_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[adrc_controller_spawner],
        )
    )

    wrench_smoke_test = Node(
        package="quad_bringup",
    executable="wrench_smoke_test",
        name="wrench_smoke_test",
        output="screen",
        parameters=[
            {"topic": "/world/empty/wrench/persistent"},
            {"entity_id": wrench_entity_id},
            {"use_gz_transport": wrench_use_gz_transport},
            {"use_ros_input": wrench_use_ros_input},
            {"ros_input_topic": wrench_ros_input_topic},
            {"start_delay": wrench_start_delay},
            {"rate": wrench_rate},
            {"force_z": wrench_force_z},
            {"sine": wrench_sine},
            {"sine_freq": wrench_sine_freq},
            {"sine_amp": wrench_sine_amp},
        ],
    condition=IfCondition(enable_wrench_test),
    )

    wrench_input_pub = Node(
        package="quad_bringup",
        executable="wrench_input_pub",
        name="wrench_input_pub",
        output="screen",
        parameters=[
            {"topic": wrench_ros_input_topic},
            {"rate": wrench_rate},
            {"force_z": wrench_force_z},
            {"sine": wrench_sine},
            {"sine_freq": wrench_sine_freq},
            {"sine_amp": wrench_sine_amp},
        ],
        condition=IfCondition(enable_wrench_input_pub),
    )

    wrench_verify = Node(
        package="quad_bringup",
        executable="wrench_verify",
        name="wrench_verify",
        output="screen",
        parameters=[
            # Prefer Gazebo pose stream (bridged from /world/empty/pose/info)
            # because /quad/odom might be missing or unreliable in this setup.
            {"mode": "pose_tf"},
            # 等桥和模型起来后再判断
            {"wait_topic_timeout": 20.0},
            # 从收到第一帧 odom 开始采样 N 秒
            {"sample_duration": 6.0},
            # 阈值稍宽松，先只要能动
            {"min_dz": 0.02},
            {"min_vz": 0.02},
        ],
        condition=IfCondition(enable_wrench_verify),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_wrench_input_pub",
            default_value="false",
            description="Whether to run a minimal ROS WrenchStamped publisher (wrench_input_pub).",
        ),
        DeclareLaunchArgument(
            "enable_wrench_test",
            default_value="false",
            description="Whether to run the wrench smoke test publisher.",
        ),
        DeclareLaunchArgument(
            "wrench_force_z",
            default_value="8.0",
            description="Constant Z force to apply (N).",
        ),
        DeclareLaunchArgument(
            "wrench_rate",
            default_value="50.0",
            description="Publish rate for wrench (Hz).",
        ),
        DeclareLaunchArgument(
            "wrench_start_delay",
            default_value="3.0",
            description="Delay before starting wrench publishing (s).",
        ),
        DeclareLaunchArgument(
            "wrench_sine",
            default_value="false",
            description="If true, modulate force_z with a sine wave.",
        ),
        DeclareLaunchArgument(
            "wrench_sine_freq",
            default_value="0.5",
            description="Sine modulation frequency (Hz).",
        ),
        DeclareLaunchArgument(
            "wrench_sine_amp",
            default_value="2.0",
            description="Sine modulation amplitude (N).",
        ),
        DeclareLaunchArgument(
            "wrench_entity_id",
            default_value="11",
            description="Target Gazebo entity id for ApplyLinkWrench (base_link_virtual_link is 11 in this world).",
        ),
        DeclareLaunchArgument(
            "wrench_use_ros_input",
            default_value="false",
            description="If true, wrench_smoke_test subscribes ROS WrenchStamped and forwards it to gz transport.",
        ),
        DeclareLaunchArgument(
            "wrench_ros_input_topic",
            default_value="/quad/control/wrench",
            description="ROS wrench input topic for wrench_smoke_test / wrench_input_pub.",
        ),
        DeclareLaunchArgument(
            "wrench_use_gz_transport",
            default_value="true",
            description="If true, wrench_smoke_test publishes EntityWrench via gz-transport (most reliable).",
        ),
        DeclareLaunchArgument(
            "enable_wrench_verify",
            default_value="true",
            description="Whether to run odom-based wrench effectiveness verification.",
        ),
        gz_sim,
        gz_spawn_entity,
        bridge,
        robot_state_publisher_node,
        ros2_control_node,
    delay_joint_state_spawner,
    delay_adrc_spawner,
    wrench_input_pub,
        wrench_smoke_test,
        wrench_verify,
    ])