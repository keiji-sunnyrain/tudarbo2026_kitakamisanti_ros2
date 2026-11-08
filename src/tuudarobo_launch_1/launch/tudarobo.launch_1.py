from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='ps4con_node',
            executable='ps4con_node',
            name='ps4con_node'
        ),

        Node(
            package='can_ps4_node',
            executable='can_ps4_node',
            name='can_ps4_node'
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