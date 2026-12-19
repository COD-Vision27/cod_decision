from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_decision(context):
    mode = LaunchConfiguration("mode").perform(context)
    override = LaunchConfiguration("params_file").perform(context)
    config = Path(FindPackageShare("cod_behavior").perform(context)) / "config"
    default = "test_pose.yaml" if mode == "test" else "cod_pose_front.yaml"
    base = Path(override).expanduser() if override else config / default
    if not base.is_file():
        raise FileNotFoundError(f"找不到决策参数文件 {base}")

    parameters = [str(base)]
    if mode == "pursuit":
        # 追击配置覆盖基础文件中的树路径，保留场地的回家点与中心点。
        parameters.append(str(config / "pursuit.yaml"))
    return [Node(package="cod_behavior", executable="tree_1", name="cod_behavior",
                 output="screen", parameters=parameters)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="patrol",
                              choices=["patrol", "test", "pursuit"],
                              description="选择常规巡逻、测试点位或追击"),
        DeclareLaunchArgument("params_file", default_value="",
                              description="覆盖基础点位参数文件，追击模式仍会叠加 pursuit.yaml"),
        OpaqueFunction(function=launch_decision),
    ])
