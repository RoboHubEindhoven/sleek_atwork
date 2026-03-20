from setuptools import find_packages, setup
from glob import glob
from os import path

package_name = 'sleek_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
        ('share/' + package_name + '/assets', 
            [f for f in glob('assets/**', recursive=True) if path.isfile(f)]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robohub',
    maintainer_email='remmer.mit+githubthrowaway@gmail.com',
    description='Sleek Vision Package',
    license='GPLv2',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'service = sleek_vision.service:main',
            'client = sleek_vision.client_example:main',
            'get_objects = sleek_vision.client_example:main_get_objects',
            'model = sleek_vision.model:main',
        ],
    },
)
