"""两视图缺陷定位启动文件：Gazebo + 带缺陷圆柱 + 单目相机 + 两视图定位 + RViz。

启动时序：
    0s   gzserver + 世界
    6s   生成带缺陷圆柱 my_cylinder
    12s  生成单目相机 orbit_camera（先放在全景位姿）
    16s  two_view_locator（全景预拍 → 两位姿近拍 → 三角测量 → 发布轮廓）
    24s  RViz2（显示圆柱模型 + 缺陷轮廓 + 轮廓叠加图）

用法：
    ros2 launch defect_new_localizer simulation.launch.py
    ros2 launch defect_new_localizer simulation.launch.py gui:=false rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("defect_new_localizer")
    models_dir = os.path.join(pkg_share, "models")
    sdf_file = os.path.join(models_dir, "defect_cylinder", "model.sdf")
    rig_sdf = os.path.join(models_dir, "camera_rig", "model.sdf")
    world_file = os.path.join(pkg_share, "worlds", "empty.world")
    rviz_cfg = os.path.join(pkg_share, "rviz", "defect.rviz")

    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")
    out = LaunchConfiguration("out")

    declared = [
        DeclareLaunchArgument("gui", default_value="true",
                              description="是否显示 Gazebo 图形界面"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="是否启动 RViz2"),
        DeclareLaunchArgument("out", default_value=os.path.expanduser("~/captures/two_view"),
                              description="图像与结果输出目录"),
        DeclareLaunchArgument("overview_r", default_value="0.50",
                              description="全景预拍的半径 (m)"),
        DeclareLaunchArgument("view_r", default_value="0.28",
                              description="两张近拍的半径 (m)"),
        DeclareLaunchArgument("sep_deg", default_value="20.0",
                              description="两张近拍之间的方位角差 (度)"),
        DeclareLaunchArgument("spawn_delay", default_value="6.0"),
        DeclareLaunchArgument("node_delay", default_value="16.0"),
        DeclareLaunchArgument("hold", default_value="90.0",
                              description="定位完成后节点保持的秒数（供 RViz 接收）"),
    ]

    env_model_path = SetEnvironmentVariable(
        "GAZEBO_MODEL_PATH",
        os.pathsep.join([models_dir, "/usr/share/gazebo-11/models",
                         os.environ.get("GAZEBO_MODEL_PATH", "")]))
    env_no_db = SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", "")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"),
                         "launch", "gazebo.launch.py")),
        launch_arguments={"world": world_file, "verbose": "true", "gui": gui}.items())

    spawn_cylinder = Node(
        package="gazebo_ros", executable="spawn_entity.py",
        arguments=["-entity", "my_cylinder", "-file", sdf_file,
                   "-x", "0", "-y", "0", "-z", "0.02", "-timeout", "90"],
        output="screen")

    spawn_camera = Node(
        package="gazebo_ros", executable="spawn_entity.py",
        arguments=["-entity", "orbit_camera", "-file", rig_sdf,
                   "-x", "0.5", "-y", "0.0", "-z", "0.12",
                   "-R", "0", "-P", "0", "-Y", "3.14159",
                   "-timeout", "90"],
        output="screen")

    locator = Node(
        package="defect_new_localizer", executable="two_view_locator",
        arguments=["--out", out,
                   "--overview-r", LaunchConfiguration("overview_r"),
                   "--view-r", LaunchConfiguration("view_r"),
                   "--sep-deg", LaunchConfiguration("sep_deg"),
                   "--hold", LaunchConfiguration("hold")],
        output="screen",
        parameters=[])

    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", rviz_cfg],
        output="screen",
        condition=IfCondition(use_rviz))

    actions = declared + [
        LogInfo(msg="[two_view] 启动 Gazebo 仿真..."),
        env_model_path,
        env_no_db,
        gazebo,
        TimerAction(period=LaunchConfiguration("spawn_delay"),
                    actions=[spawn_cylinder]),
        TimerAction(period=PythonExpression(["float('", LaunchConfiguration("spawn_delay"),
                                            "') + 6.0"]),
                    actions=[spawn_camera]),
        TimerAction(period=LaunchConfiguration("node_delay"),
                    actions=[LogInfo(msg="[two_view] 启动两视图缺陷定位..."), locator]),
        TimerAction(period=PythonExpression(["float('", LaunchConfiguration("node_delay"),
                                            "') + 8.0"]),
                    actions=[rviz]),
    ]
    return LaunchDescription(actions)
