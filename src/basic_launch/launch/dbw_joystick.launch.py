import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():
    launch_driver = LaunchConfiguration('launch_driver')
    use_socketcan = LaunchConfiguration('use_socketcan')
    pacmod_can_hardware_id = LaunchConfiguration('pacmod_can_hardware_id')
    pacmod_can_circuit_id = LaunchConfiguration('pacmod_can_circuit_id')
    pacmod_socketcan_device = LaunchConfiguration('pacmod_socketcan_device')
    pacmod_vehicle_type = LaunchConfiguration('pacmod_vehicle_type')
    controller_type = LaunchConfiguration('controller_type')
    steering_max_speed = LaunchConfiguration('steering_max_speed')
    accel_scale_val = LaunchConfiguration('accel_scale_val')
    brake_scale_val = LaunchConfiguration('brake_scale_val')
    max_veh_speed = LaunchConfiguration('max_veh_speed')

    declare_args = [
        # Driver args
        DeclareLaunchArgument('launch_driver', default_value='true'),
        DeclareLaunchArgument('use_socketcan', default_value='true'),
        DeclareLaunchArgument('pacmod_can_hardware_id', default_value='43029'),
        DeclareLaunchArgument('pacmod_can_circuit_id', default_value='0'),
        DeclareLaunchArgument('pacmod_socketcan_device', default_value='can0'),
        DeclareLaunchArgument(
            'pacmod_vehicle_type', default_value='POLARIS_GEM',
            description='PACMod vehicle type: POLARIS_GEM (also covers eLXD)'),
        DeclareLaunchArgument(
            'controller_type', default_value='LOGITECH_F310',
            description='LOGITECH_F310, XBOX_ONE, HRI_SAFE_REMOTE, or LOGITECH_G29'),
        DeclareLaunchArgument(
            'steering_max_speed', default_value='3.3',
            description='Steering speed in rad/s (4.71239 is fast but jerky)'),
        DeclareLaunchArgument(
            'accel_scale_val', default_value='1.0',
            description='Scales accel commands, useful for decreasing sensitivity'),
        DeclareLaunchArgument(
            'brake_scale_val', default_value='1.0',
            description='Scales brake commands, useful for decreasing sensitivity'),
        DeclareLaunchArgument(
            'max_veh_speed', default_value='11.176',
            description='Max vehicle speed in m/s (GEM: 11.176)'),
    ]

    pacmod_driver = GroupAction(
        condition=IfCondition(launch_driver),
        actions=[
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('basic_launch'),
                        'launch',
                        'pacmod2.launch.xml'
                    )
                ),
                launch_arguments={
                    'use_kvaser': PythonExpression(
                        ["'", use_socketcan, "'.lower() == 'false'"]),
                    'kvaser_hardware_id': pacmod_can_hardware_id,
                    'kvaser_circuit_id': pacmod_can_circuit_id,
                    'use_socketcan': PythonExpression(
                        ["'", use_socketcan, "'.lower() == 'true'"]),
                    'socketcan_device': pacmod_socketcan_device,
                }.items(),
            )
        ],
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy',
        parameters=[{
            'coalesce_interval': 0.02,
            'default_trig_val': True,
            'deadzone': 0.0,
        }],
    )

    game_control_node = Node(
        package='pacmod2_game_control',
        executable='pacmod2_game_control_exec',
        name='pacmod2_game_control',
        output='screen',
        parameters=[{
            'pacmod_vehicle_type': pacmod_vehicle_type,
            'controller_type': controller_type,
            'steering_max_speed': ParameterValue(steering_max_speed, value_type=float),
            'accel_scale_val': ParameterValue(accel_scale_val, value_type=float),
            'brake_scale_val': ParameterValue(brake_scale_val, value_type=float),
            'max_veh_speed': ParameterValue(max_veh_speed, value_type=float),
        }],
    )

    return LaunchDescription(declare_args + [
        pacmod_driver,
        joy_node,
        game_control_node,
    ])
