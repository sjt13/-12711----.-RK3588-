from setuptools import setup

package_name = 'uav_autonomy_core'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='todo',
    maintainer_email='todo@example.com',
    description='Deterministic autonomy core for UAV platform.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'lidar_safety_node = uav_autonomy_core.lidar_safety_node:main',
        'slam_rgbd_relay_node = uav_autonomy_core.slam_rgbd_relay_node:main',
    ]},
)
