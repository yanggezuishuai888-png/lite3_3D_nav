from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

"""
启动底盘/RGBD 传感器发送节点和控制接收节点
source /opt/ros/foxy/setup.bash
source /home/ysc/workspace/lite3_ws/install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 launch lite3_sensor_gateway sender.launch.py
"""
def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('lite3_sensor_gateway'), 'config')
    cyclone_config = os.path.join(config_dir, 'cyclonedds_sender.xml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(config_dir, 'sender.yaml')),
        DeclareLaunchArgument('command_config', default_value=os.path.join(config_dir, 'command_receiver.yaml')),
        DeclareLaunchArgument('image_trace_file', default_value=''),
        DeclareLaunchArgument('log_udp_socket_buffers', default_value='false'),
        Node(package='lite3_sensor_gateway', executable='sender',
             name='lite3_gateway_sender', output='screen',
             parameters=[LaunchConfiguration('config'),
                         {'image_trace_file': LaunchConfiguration('image_trace_file'),
                          'log_udp_socket_buffers': LaunchConfiguration('log_udp_socket_buffers')}],
             additional_env={'CYCLONEDDS_URI': 'file://' + cyclone_config}),
        Node(package='lite3_sensor_gateway', executable='command_receiver',
             name='lite3_command_receiver', output='screen',
             parameters=[LaunchConfiguration('command_config')]),
    ])
