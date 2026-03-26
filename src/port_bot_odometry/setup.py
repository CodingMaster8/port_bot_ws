from setuptools import find_packages, setup

package_name = 'port_bot_odometry'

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
    description='Odometry estimation and error characterization for the AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'encoder_reader = port_bot_odometry.encoder_reader:main',
            'odometry_node = port_bot_odometry.odometry_node:main',
            'error_analysis = port_bot_odometry.error_analysis:main',
        ],
    },
)
