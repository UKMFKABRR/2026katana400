"""Start Gazebo (Fortress on Humble, Harmonic on Jazzy), spawn the Katana 400 and its ros2_control controllers.

    ros2 launch katana400_ros2 katana400_gazebo.launch.py
    ros2 launch katana400_ros2 katana400_gazebo.launch.py gz_args:="-s -r -v 1 empty.sdf"   # no GUI
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gz_args = LaunchConfiguration('gz_args')
    xacro_file = PathJoinSubstitution([FindPackageShare('katana400_ros2'), 'urdf', 'katana400.urdf.xacro'])
    controllers_file = PathJoinSubstitution([FindPackageShare('katana400_ros2'), 'config', 'katana400_controllers.yaml'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args}.items(),
    )
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'katana400', '-allow_renaming', 'true'],
    )
    joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster'],
    )
    arm_controller = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['arm_controller', '--param-file', controllers_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gz_args', default_value='-r -v 1 empty.sdf',
                              description='Arguments for gz sim (add -s for no GUI)'),
        gazebo,
        clock_bridge,
        robot_state_publisher,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_state_broadcaster, on_exit=[arm_controller])),
    ])
