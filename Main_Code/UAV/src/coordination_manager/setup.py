from setuptools import setup

package_name = 'coordination_manager'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/coordination_manager']),
        ('share/coordination_manager', ['package.xml']),
        ('share/coordination_manager/launch', [
            'launch/shared_map_demo.launch.py',
            'launch/shared_map_rviz.launch.py',
            'launch/uav_rgbd_target_pipeline.launch.py',
        ]),
        ('share/coordination_manager/rviz', [
            'rviz/uav_shared_map.rviz',
            'rviz/uav_shared_map_light.rviz',
            'rviz/uav_shared_map_detailed.rviz',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='todo',
    maintainer_email='todo@example.com',
    description='Shared map alignment and target projection coordination nodes.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'global_alignment_node = coordination_manager.global_alignment_node:main',
            'target_projection_node = coordination_manager.target_projection_node:main',
            'rgbd_target_projection_node = coordination_manager.rgbd_target_projection_node:main',
            'shared_uav_pose_node = coordination_manager.shared_uav_pose_node:main',
            'rviz_status_marker_node = coordination_manager.rviz_status_marker_node:main',
            'target_manager_node = coordination_manager.target_manager_node:main',
        ],
    },
)
