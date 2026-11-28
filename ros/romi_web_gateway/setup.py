from setuptools import find_packages, setup

package_name = 'romi_web_gateway'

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
    maintainer='Eric Busboom',
    maintainer_email='eric.busboom@jointheleague.org',
    description='HTTP/WebSocket gateway to the romi_base ROS interface',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'romi_web_gateway = romi_web_gateway.node:main',
        ],
    },
)
