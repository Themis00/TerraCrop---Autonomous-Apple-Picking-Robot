from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir
import os

def generate_launch_description():
    return LaunchDescription([
        # FSM Node
        Node(
            package='fsm',
            executable='fsm_node',
            name='fsm_node',
            parameters=['install/fsm/share/fsm/config/fsm_params.yaml'],
            output='screen'
        ),

        Node(
            package='task_gui',
            executable='gui_node',
            name='gui_node',
            output='screen'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('mirte_navigation'),
                    'launch',
                    'robot_navigation.launch.py'
                )
            )
        ),

        Node(
            package='ik_solver',
            executable='ik_solver',
            name='ik_solver',
            output='screen'
        ),

        Node(
            package='sinple_arn_pkg',
            executable='simple_arm_node',
            name='simple_arm_node',
            output='screen'
        ),

        Node(
            package='detection_3d_apples',
            executable='detection_node',
            name='detection_node',
            output='screen'
        ),

        Node(
            package='proj_pts_location',
            executable='point_locator',
            name='point_locator',
            parameters=[{'image_transport': 'compressedDepth'}],
            output='screen'
        ),
    ])
