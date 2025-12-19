from setuptools import find_packages, setup

package_name = 'ads_perception_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'rclpy', 'vision_msgs', 'visualization_msgs'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Bridge node converting MarkerArray to Detection3DArray',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'perception_bridge_node = ads_perception_bridge.perception_bridge_node:main',
            'logical_camera_to_marker = ads_perception_bridge.logical_camera_to_marker:main',
            'lidar_cone_detector = ads_perception_bridge.lidar_cone_detector:main',
        ],
    },
)
