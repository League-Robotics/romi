import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'romi_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Busboom',
    maintainer_email='eric.busboom@jointheleague.org',
    description='Romi base node: planner and link client behind the ROS interface',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'romi_base = romi_base.node:main',
        ],
    },
)
