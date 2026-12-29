from glob import glob

from setuptools import setup

name = 'obstacle_avoidance'
setup(
    name=name,
    version='0.2.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*')),
        ('share/' + name + '/config', glob('config/*')),
        ('share/' + name + '/worlds', glob('worlds/*')),
        ('share/' + name + '/models/iris_lidar', glob('models/iris_lidar/*')),
    ],
    install_requires=['setuptools'],
    maintainer='Sidharth Mohan Nair',
    license='MIT',
    entry_points={'console_scripts': [
        'lidar_to_ardupilot = obstacle_avoidance.lidar_to_ardupilot:main',
        'fly_to_goal = obstacle_avoidance.fly_to_goal:main',
        'fly_with_map = obstacle_avoidance.fly_with_map:main',
        'land_if_silent = obstacle_avoidance.land_if_silent:main',
    ]},
)
