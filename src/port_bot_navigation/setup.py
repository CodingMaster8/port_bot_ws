from setuptools import find_packages, setup

package_name = 'port_bot_navigation'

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
    description='Waypoint navigation and basic path planning for the AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'waypoint_navigator = port_bot_navigation.waypoint_navigator:main',
            'basic_planner = port_bot_navigation.basic_planner:main',
        ],
    },
)
