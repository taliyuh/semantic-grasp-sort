import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    # declare the prompts
    prompt_arg = DeclareLaunchArgument(
        'prompt',
        default_value="white heart, white cube, white star , yellow circle", 
        description='text prompt for SAM segmentation (comma-separated).'
    )

    # declare the camera topic
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic',
        default_value='/azure/image_raw',
        description='Compressed camera image topic to subscribe to'
    )

    # define the node
    segmentation_node = Node(
        package='robot40_sam',
        executable='segmentation_node',
        name='segmentation_node',
        output='screen',
        parameters=[
            {'text_prompt': LaunchConfiguration('prompt')},
            {'camera_topic': LaunchConfiguration('camera_topic')}
        ]
    )

    return LaunchDescription([
        prompt_arg,
        camera_topic_arg,
        segmentation_node
    ])