from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('uav_bringup')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([package_share, 'launch', 'sensors_t265.launch.py'])
        )),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([package_share, 'launch', 'sensors_astra.launch.py'])
        )),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([package_share, 'launch', 'sensors_usb_rgb.launch.py'])
        )),
    ])
