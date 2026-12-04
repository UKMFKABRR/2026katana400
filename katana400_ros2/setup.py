from glob import glob

from setuptools import find_packages, setup

package_name = 'katana400_ros2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/meshes/katana', glob('meshes/katana/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rizauddinramli',
    maintainer_email='rizauddinramli@todo.todo',
    description='Katana 400 for ROS 2 (Humble/Jazzy) + Gazebo with closed-form inverse kinematics',
    license='BSD-3-Clause AND GPL',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ik_move = katana400_ros2.ik_move:main',
            'ik_demo = katana400_ros2.ik_demo:main',
            'fk_monitor = katana400_ros2.fk_monitor:main',
            'katana_gui = katana400_ros2.katana_gui:main',
            'network_setup = katana400_ros2.network_setup:main',
        ],
    },
)
