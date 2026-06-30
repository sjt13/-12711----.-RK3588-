from setuptools import setup

package_name = 'uav_state_node'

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
    description='UAV state aggregation node.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_node = uav_state_node.state_node:main',
            't265_odom_bridge_node = uav_state_node.t265_odom_bridge_node:main',
        ],
    },
)
