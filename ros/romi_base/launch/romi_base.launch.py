"""Launch the romi_base node. Arguments: link_mode (usb|uart|auto), usb_port,
uart_port, params_file."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('romi_base'),
                                  'config', 'romi_base.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('link_mode', default_value='auto'),
        DeclareLaunchArgument('usb_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('uart_port', default_value='/dev/ttyAMA0'),
        Node(package='romi_base', executable='romi_base', name='romi_base', output='screen',
             parameters=[LaunchConfiguration('params_file'), {
                 'link_mode': LaunchConfiguration('link_mode'),
                 'usb_port': LaunchConfiguration('usb_port'),
                 'uart_port': LaunchConfiguration('uart_port'),
             }]),
    ])
