import os
from pathlib import Path
from tempfile import TemporaryDirectory
import yaml

import launch
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, GroupAction, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory


def resolve_bt_xml_paths(params, package_share):
    """Resolve package-relative BT XML paths so sim and real launches use the exact same trees."""
    bt_params = params.get('bt_navigator', {}).get('ros__parameters', {})
    changed = False
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        value = bt_params.get(key)
        if isinstance(value, str) and value and not os.path.isabs(value):
            resolved = (Path(package_share) / value).resolve()
            if not resolved.is_file():
                raise RuntimeError(f'Behavior Tree XML not found: {resolved}')
            bt_params[key] = str(resolved)
            changed = True
    return changed


def launch_nav2_bringup(context):
    fishbot_navigation2_dir = get_package_share_directory('fishbot_navigation2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    use_sim_time = launch.substitutions.LaunchConfiguration('use_sim_time')
    map_yaml_path = launch.substitutions.LaunchConfiguration('map')
    raw_params_path = launch.substitutions.LaunchConfiguration('params_file').perform(context)

    effective_params_path = raw_params_path
    cleanup_handlers = []
    with open(raw_params_path, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)
    if isinstance(params, dict) and resolve_bt_xml_paths(params, fishbot_navigation2_dir):
        temp_dir = TemporaryDirectory(prefix='fishbot-nav2-params-')
        effective_params = Path(temp_dir.name) / 'nav2_params.yaml'
        effective_params.write_text(yaml.safe_dump(params, sort_keys=False), encoding='utf-8')
        effective_params_path = str(effective_params)
        cleanup_handlers.append(
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
                function=lambda _context: temp_dir.cleanup())]))
        )

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
        launch_arguments={
            'map': map_yaml_path,
            'use_sim_time': use_sim_time,
            'params_file': effective_params_path}.items(),
    )
    return [*cleanup_handlers, bringup]


def generate_launch_description():
    # 获取默认路径
    fishbot_navigation2_dir = get_package_share_directory('fishbot_navigation2')
    rviz_config_dir = os.path.join(fishbot_navigation2_dir, 'rviz', 'navigation.rviz')
    robot_urdf_path = os.path.join(
        fishbot_navigation2_dir, 'urdf', 'navigation_footprint.urdf')
    with open(robot_urdf_path, encoding='utf-8') as robot_urdf_file:
        robot_description = robot_urdf_file.read()

    # 创建 Launch 配置
    use_sim_time = launch.substitutions.LaunchConfiguration('use_sim_time', default='false')
    map_yaml_path = launch.substitutions.LaunchConfiguration('map', default=os.path.join(fishbot_navigation2_dir, 'maps', 'pcb_map222.yaml'))
    nav2_param_path = launch.substitutions.LaunchConfiguration('params_file', default=os.path.join(fishbot_navigation2_dir, 'config', 'nav2_params.yaml'))

    nav2_group = GroupAction([
        # 🟢 核心修正：在这里进行话题重映射
        SetRemap(src='/cmd_vel', dst='/command/cmd_twist'),
        # 显式覆盖 Nav2 的默认输出映射，由 keep_zero 独占最终 /cmd_vel。
        SetRemap(src='/cmd_vel_smoothed', dst='/command/cmd_twist_smoothed'),
        OpaqueFunction(function=launch_nav2_bringup),
    ])

    return LaunchDescription([
        # 声明 Launch 参数
        launch.actions.DeclareLaunchArgument('use_sim_time', default_value=use_sim_time,
                                             description='Use simulation (Gazebo) clock if true'),
        launch.actions.DeclareLaunchArgument('map', default_value=map_yaml_path,
                                             description='Full path to map file to load'),
        launch.actions.DeclareLaunchArgument('params_file', default_value=nav2_param_path,
                                             description='Full path to param file to load'),

        # 加载 Nav2 组（包含重映射与共享 BT 路径解析）
        nav2_group,

        # 为 RViz 提供与 Nav2 footprint 一致的简化机器人方框。
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='navigation_footprint_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
            remappings=[
                ('robot_description', '/navigation_footprint/robot_description'),
            ],
            output='screen'),

        # 启动 Rviz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'),
    ])
