from setuptools import find_packages, setup

package_name = 'port_bot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='PortBot Team',
    maintainer_email='team@portbot.dev',
    description='LiDAR processing and obstacle detection for the AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lidar_processor = port_bot_perception.lidar_processor:main',
            'obstacle_detector = port_bot_perception.obstacle_detector:main',
        ],
    },
)
