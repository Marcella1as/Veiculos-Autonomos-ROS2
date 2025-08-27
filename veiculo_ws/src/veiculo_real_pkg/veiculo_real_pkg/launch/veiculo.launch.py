from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='veiculo_real', executable='encoder_node', name='encoder_node'),
        Node(package='veiculo_real', executable='camera_node', name='camera_node'),
        Node(package='veiculo_real', executable='servos_node', name='servos_node'),
        Node(package='veiculo_real', executable='mission_node', name='mission_node'),
    ])
