from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_pursuit(context):
    # 在执行时引入决策入口，避免在演示的 --show-args 中显示内部的巡逻选项。
    decision = PathJoinSubstitution([
        FindPackageShare("cod_behavior"), "launch", "decision.launch.py"
    ]).perform(context)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(decision),
        launch_arguments={"mode": "pursuit", "params_file": ""}.items(),
    )]


def generate_launch_description():
    share = FindPackageShare("cod_behavior")
    # 在此启动入口内隔离整棵树的输入和输出，尤其是导航目标与串口命令。
    topics = ("goal_pose", "debug_attack_pose", "tracker/target", "SerialReceiveData",
              "SerialCommand", "global_costmap/costmap", "global_costmap/costmap_updates",
              "tf", "tf_static", "clicked_point")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="启动 RViz 显示追击目标"),
        DeclareLaunchArgument("external_inputs", default_value="false",
                              description="从 cod_mock 接收裁判和目标消息"),
        *[SetRemap(src=f"/{topic}", dst=f"/pursuit_demo/{topic}") for topic in topics],
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "map", "--child-frame-id", "base_link"]),
        Node(package="cod_behavior", executable="pursuit_demo", on_exit=Shutdown(),
             parameters=[{"external_inputs": ParameterValue(
                 LaunchConfiguration("external_inputs"), value_type=bool)}]),
        OpaqueFunction(function=launch_pursuit),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([share, "rviz", "pursuit_demo.rviz"])],
             on_exit=Shutdown()),
    ])
