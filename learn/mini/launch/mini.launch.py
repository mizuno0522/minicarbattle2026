# 3 つのノードをまとめて起こす。fault で、わざとこわれた車も作れる
#   fault:=name … /guard が、送り手のいない /scan_front を待っている
#   fault:=slow … LiDAR の値が 2.5 秒に 1 回しか流れない
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    fault = LaunchConfiguration('fault').perform(context)
    speed = float(LaunchConfiguration('speed').perform(context))
    return [
        Node(package='mini', executable='car', name='car', output='screen',
             parameters=[{'box': fault != 'none', 'scan_rate': 0.4 if fault == 'slow' else 10.0}]),
        Node(package='mini', executable='follower', name='follower', output='screen',
             parameters=[{'speed': speed}]),
        Node(package='mini', executable='guard', name='guard', output='screen',
             remappings=[('/scan', '/scan_front')] if fault == 'name' else []),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fault', default_value='none', description='none / name / slow'),
        DeclareLaunchArgument('speed', default_value='1.2', description='最高速 m/s'),
        OpaqueFunction(function=nodes),
    ])
