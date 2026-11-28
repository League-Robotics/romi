from setuptools import find_packages, setup

package_name = 'romi_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/firmware',
            ['firmware/romi_ros_fw.hex', 'firmware/romi-flash-firmware']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eric Busboom',
    maintainer_email='eric.busboom@jointheleague.org',
    description='ROS 2 driver for the Pololu Romi 32U4 (replaces WPILib).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'romi_base = romi_base.driver:main',
            'romi_drive = romi_base.drive:main',
        ],
    },
)
