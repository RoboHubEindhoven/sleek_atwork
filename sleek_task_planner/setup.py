from setuptools import setup
from glob import glob

package_name = 'sleek_task_planner'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/debug_yaml', glob('include/debug_yaml/*.yaml')),
        ('share/' + package_name + '/rosbags', glob('include/rosbags/*.bag')),
        ('share/' + package_name + '/text', glob('include/text/*.txt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Irven',
    maintainer_email='irvenvandaal05@gmail.com',
    description='Task planner for RoboHub Sleek robot',
    license='GPLv2',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'task_planner_node = sleek_task_planner.task_planner_node:main',
            'demo_teleop_node = sleek_task_planner.demo_teleop_node:main',
            'rosbag_converter = sleek_task_planner.rosbag_to_text_converter:main',
            'distance_matrix_builder = sleek_task_planner.distance_matrix_builder:main',
            'auto_task_execution = sleek_task_planner.auto_task_execution:main',
        ],
    },
)
