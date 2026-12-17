import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_demo = LaunchConfiguration("map_demo")
    fixed_frame = IfElseSubstitution(map_demo, "map", "base_link")
    config = PathJoinSubstitution([
        FindPackageShare("cod_behavior"), "launch", "base_link_marker.rviz"
    ])
    # 演示使用独立的 TF 话题，避免与机器人已有的坐标树互相影响。
    demo_tf = [
        ("/tf", "/base_link_marker_demo/tf"),
        ("/tf_static", "/base_link_marker_demo/tf_static"),
    ]
    return LaunchDescription([
        DeclareLaunchArgument(
            "map_demo", default_value="false",
            description="Show the fixed marker in the isolated example map.",
        ),
        Node(
            condition=IfCondition(map_demo),
            package="tf2_ros",
            executable="static_transform_publisher",
            name="marker_demo_map",
            arguments=[
                "--frame-id", "map", "--child-frame-id", "base_link",
                "--x", "0.5", "--yaw", str(math.pi / 2),
            ],
            remappings=demo_tf,
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="marker_demo_grid",
            arguments=["--frame-id", "base_link", "--child-frame-id", "demo_grid"],
            remappings=demo_tf,
        ),
        Node(
            package="cod_behavior",
            executable="vision_test_publisher",
            parameters=[{"rviz_marker": True}],
            output="screen",
        ),
        Node(
            condition=IfCondition(map_demo),
            package="cod_behavior",
            executable="vision_communication_test",
            parameters=[{"rviz_marker": True}],
            remappings=demo_tf,
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", config, "-f", fixed_frame],
            remappings=demo_tf,
            on_exit=Shutdown(),
        ),
    ])
