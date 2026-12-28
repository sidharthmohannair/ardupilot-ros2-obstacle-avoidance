from glob import glob

from setuptools import setup

name = 'obstacle_avoidance'
setup(
    name=name,
    version='0.1.0',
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
    ]},
)
