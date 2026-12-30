# launch/drone.launch.py

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration, Command
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
# from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # 声明参数
    dataset_mode_arg = DeclareLaunchArgument('get_dataset', default_value='true')
    
    # 参数获取
    dataset_mode = LaunchConfiguration('get_dataset')
    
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
        
    config_file = PathJoinSubstitution([
        FindPackageShare('ros2_airsim_bridge'),
        'config',
        'drone_airsim_cfg.yaml'
    ])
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
        condition = IfCondition(dataset_mode)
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
    # 决策节点定义
    decision_node = Node(
            package='ros2_airsim_bridge',
            executable='single_decision',
            name='single_decision',
            parameters=[config_file],
            output='screen',
            emulate_tty=True,
            prefix='xterm -fa "Symbola" -fs 12 -hold -e'
        )
    # 执行节点定义
    execution_node = Node(
            package='ros2_airsim_bridge',
            executable='single_executor',
            name='airsim_executor',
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
        dataset_mode_arg,
        state_pub_node,
        map_loc_node,
        dataset_node,
        perception_node,
        decision_node,
        execution_node,
        rviz_node
    ])