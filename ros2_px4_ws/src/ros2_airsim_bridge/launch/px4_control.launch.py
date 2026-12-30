# launch/drone.launch.py

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration, Command
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
# from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_share_directory
import os
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
        
    pkg_share = get_package_share_directory('ros2_airsim_bridge')
    wp_file = os.path.join(pkg_share, 'config', 'waypoints.yaml')
    
    config_file = PathJoinSubstitution([
        FindPackageShare('ros2_airsim_bridge'),
        'config',
        'collect_data_by_px4.yaml'
    ])

    # 找到配置文件路径
    urdf_file = PathJoinSubstitution([
        FindPackageShare('ros2_airsim_bridge'),
        'urdf',
        'uav01.urdf'
    ])
    robot_description_content = ParameterValue(
        Command(['cat ', urdf_file]),  # Linux/macOS
        value_type=str
    )
    
    rviz_cfg_file = PathJoinSubstitution([
        FindPackageShare('ros2_airsim_bridge'),
        'rviz',
        'uavformer.rviz'
    ])   
    
    # 机器人状态发布节点定义
    state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}]
    )

    # 数据集采集节点定义
    dataset_node = Node(
        package='ros2_airsim_bridge',
        executable='get_dataset',
        name='uavformer_dataset',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
        prefix='xterm -fa "Symbola" -fs 12 -hold -e',
    )
  
    # px4控制节点
    px4_control_start = Node(
        package='ros2_airsim_bridge',
        executable='px4_control',
        name='waypoint_follower',
        parameters=[
            config_file,
            {'waypoints_file': wp_file}
        ],
        output='screen',
        emulate_tty=True,
        prefix='xterm -fa "Symbola" -fs 12 -hold -e',
    )

    # 全局定位发布
    map_loc_node = Node(
        package='ros2_airsim_bridge',
        executable='map_local',
        name='virtual_localizer'
    )

    # 感知节点定义(发布odom)
    perception_node = Node(
        package='ros2_airsim_bridge',
        executable='single_perception', # 注意这里应是setup.py里定义的可执行名
        name='perception_core',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
        prefix='xterm -fa "Symbola" -fs 12 -hold -e'
    )

    rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg_file],  # ← 关键：-d 指定配置文件
            output='screen'
    )
    
    return LaunchDescription([
        state_pub_node,
        map_loc_node,
        dataset_node,
        perception_node,
        px4_control_start,
        rviz_node                
    ])