#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # launch icp node
        Node(
            package='robot40_icp',
            executable='c_node',
            name='icp_node',
            output='screen',
            parameters=[{
                'fixed_frame': 'camera_depth_optical_frame',
                'mesh_path': '/robot40human_ws/src/robot40_description/meshes/'
            }]
        ),
        
        # wait 1 second, then launch sam
        TimerAction(
            period=1.0,
            actions=[
                Node(
                    package='robot40_sam',
                    executable='segmentation_node',
                    name='sam_node',
                    output='screen',
                )
            ]
        ),
        
        # TimerAction(
        #     period=30.0,
        #     actions=[
        #         ExecuteProcess(
        #             cmd=['pkill', '-SIGINT', '-f', 'segmentation_node'],
        #             output='screen',
        #         )
        #     ]
        # ),
    ])
