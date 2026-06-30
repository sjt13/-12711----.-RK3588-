from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    fcu_url = LaunchConfiguration('fcu_url')
    gcs_url = LaunchConfiguration('gcs_url')
    fcu_protocol = LaunchConfiguration('fcu_protocol')
    start_mavros = LaunchConfiguration('start_mavros')
    start_state = LaunchConfiguration('start_state')
    start_action = LaunchConfiguration('start_action')

    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='serial:///dev/ttyS9:921600'),
        DeclareLaunchArgument('gcs_url', default_value=''),
        DeclareLaunchArgument('fcu_protocol', default_value='v1.0'),
        DeclareLaunchArgument('start_mavros', default_value='true'),
        DeclareLaunchArgument('start_state', default_value='true'),
        DeclareLaunchArgument('start_action', default_value='true'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('mavros'), 'launch', 'px4.launch'])
            ),
            condition=IfCondition(start_mavros),
            launch_arguments={
                'fcu_url': fcu_url,
                'gcs_url': gcs_url,
                'fcu_protocol': fcu_protocol,
                'tgt_system': '1',
                'tgt_component': '1',
                'respawn_mavros': 'false',
                'namespace': 'mavros',
            }.items(),
        ),
        Node(
            package='uav_state_node',
            executable='state_node',
            name='uav_state_node',
            output='screen',
            condition=IfCondition(start_state),
            parameters=[{
                'autopilot_name': 'PX4',
                'vehicle_type': 'QUADROTOR',
                'publish_rate_hz': 2.0,
                'state_topic': '/mavros/state',
                'battery_topic': '/mavros/battery',
                'global_fix_topic': '/mavros/global_position/global',
                'gps_raw_topic': '/mavros/gpsstatus/gps1/raw',
                'gps_required_for_ready': False,
            }],
        ),
        Node(
            package='uav_action_node',
            executable='action_node',
            name='uav_action_node',
            output='screen',
            condition=IfCondition(start_action),
            parameters=[{
                'action_backend': 'mavros',
                'arming_service': '/mavros/cmd/arming',
                'set_mode_service': '/mavros/set_mode',
                'takeoff_service': '/mavros/cmd/takeoff',
                'global_fix_topic': '/mavros/global_position/global',
            }],
        ),
    ])
