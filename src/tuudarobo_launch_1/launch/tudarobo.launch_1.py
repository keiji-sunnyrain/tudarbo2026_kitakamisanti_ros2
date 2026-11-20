from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='pscon_node',
            executable='pscon_node',
            name='pscon_node'
        ),

        Node(
            package='can_node',
            executable='can_node',
            name='can_manu_node'
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node'
        ),

        # Node(
        #     package='lider_scan_node',
        #     executable='lider_scan_node',
        #     name='lider_scan_node'
        # ),

    ])