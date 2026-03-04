from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_node',
            parameters=['/home/cyy/rm_shaobing_vision-master/src/yq_dart_aim/config/params.yaml'],
            output='screen'
        )
    ])
