from setuptools import setup
from glob import glob

package_name = 'uav_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/uav_platform.launch.py',
            'launch/sensors_t265.launch.py',
            'launch/sensors_astra.launch.py',
            'launch/sensors_usb_rgb.launch.py',
            'launch/uav_sensors_bringup.launch.py',
            'launch/uav_coop_bringup.launch.py',
            'launch/uav_fcu_bringup.launch.py',
            'launch/uav_lidar_safety.launch.py',
            'launch/uav_autonomy_mapping.launch.py',
            'launch/uav_takeoff_hold.launch.py',
        ]),
        ('share/' + package_name + '/config', [
            'config/platform.yaml',
            'config/manual_anchor.yaml',
            'config/uav_coop_tf.env',
            'config/uav_bluesea_uart.yaml',
        ]),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
        ('share/' + package_name + '/rviz', ['rviz/uav_sensors_bringup.rviz']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='todo',
    maintainer_email='todo@example.com',
    description='Bringup package for UAV platform.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'device_preflight = uav_bringup.device_preflight:main',
            'coop_health_check = uav_bringup.coop_health_check:main',
        ],
    },
)
