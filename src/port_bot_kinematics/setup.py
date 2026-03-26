from setuptools import find_packages, setup

package_name = 'port_bot_kinematics'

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
    description='Kinematic model and motion controller for the AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'kinematic_model = port_bot_kinematics.kinematic_model:main',
            'motion_controller = port_bot_kinematics.motion_controller:main',
        ],
    },
)
