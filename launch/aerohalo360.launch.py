"""
AeroHalo360 一键启动文件。

用法:
  # 默认配置
  ros2 launch aerohalo360 aerohalo360.launch.py

  # 自定义配置
  ros2 launch aerohalo360 aerohalo360.launch.py config_path:=/path/to/params.yaml

  # 调试模式 (发布过滤后点云)
  ros2 launch aerohalo360 aerohalo360.launch.py debug:=true

启动顺序:
  1. ProcessorNode (等待点云)
  2. MavlinkNode  (等待 Processor 输出)
  3. PlannerNode  (全局路径规划)
  4. WatchdogNode (监控全部)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 参数声明
    config_path = LaunchConfiguration('config_path')
    debug = LaunchConfiguration('debug')

    config_arg = DeclareLaunchArgument(
        'config_path',
        default_value='',
        description='Path to params.yaml (empty = use default)',
    )

    debug_arg = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Enable debug mode (publish filtered cloud)',
    )

    # 节点
    processor_node = Node(
        package='aerohalo360',
        executable='processor_node',
        name='aerohalo_processor',
        output='screen',
        parameters=[{'config_path': config_path}],
        # 用 lifecycle 管理启动顺序会更好，但简单起见直接启动
    )

    mavlink_node = Node(
        package='aerohalo360',
        executable='mavlink_node',
        name='aerohalo_mavlink',
        output='screen',
        parameters=[{'config_path': config_path}],
    )

    planner_node = Node(
        package='aerohalo360',
        executable='planner_node',
        name='aerohalo_planner',
        output='screen',
    )

    watchdog_node = Node(
        package='aerohalo360',
        executable='watchdog_node',
        name='aerohalo_watchdog',
        output='screen',
        parameters=[{'config_path': config_path}],
    )

    # 启动日志
    startup_msg = LogInfo(msg=[
        'AeroHalo360 starting...',
        ' config=', config_path,
        ' debug=', debug,
    ])

    return LaunchDescription([
        config_arg,
        debug_arg,
        startup_msg,
        processor_node,
        mavlink_node,
        planner_node,
        watchdog_node,
    ])
