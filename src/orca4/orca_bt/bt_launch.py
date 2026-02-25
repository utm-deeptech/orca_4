

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    orca_bt_dir = get_package_share_directory('orca_bt')

    default_tree_file = os.path.join(orca_bt_dir, 'trees', 'main_tree.xml')
    default_params_file = os.path.join(orca_bt_dir, 'config', 'bt_params.yaml')

    #arguments

    declare_tree_file = DeclareLaunchArgument(
        'tree_file',
        default_value=default_tree_file,
        description='Full path to the BehaviorTree XML file to load.',
    )

    declare_tick_rate = DeclareLaunchArgument(
        'tick_rate_hz',
        default_value='10.0',
        description='Rate at which the behavior tree is ticked (Hz).',
    )

    declare_node_models_output = DeclareLaunchArgument(
        'node_models_output_file',
        default_value='/tmp/orca_bt_node_models.xml',
        description='Path to write the Groot2 node palette XML file.',
    )

    declare_cout_logger = DeclareLaunchArgument(
        'enable_cout_logger',
        default_value='true',
        description='Print BT tick results to terminal.',
    )

    #Executor Node
  
    bt_executor_node = Node(
        package='orca_bt',
        executable='bt_executor_node',
        name='bt_executor_node',
        output='screen',
        parameters=[
            default_params_file,            
            {                               
                'tree_file': LaunchConfiguration('tree_file'),
                'tick_rate_hz': LaunchConfiguration('tick_rate_hz'),
                'node_models_output_file': LaunchConfiguration('node_models_output_file'),
                'enable_cout_logger': LaunchConfiguration('enable_cout_logger'),
                'use_sim_time': False,      
            }
        ],
    )

    return LaunchDescription([
        declare_tree_file,
        declare_tick_rate,
        declare_node_models_output,
        declare_cout_logger,
        bt_executor_node,
    ])
