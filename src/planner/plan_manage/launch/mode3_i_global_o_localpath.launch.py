"""模式3入口：加载唯一 YAML，并按配置启动规划节点与本机 RViz。"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def _read_bool_parameter(config_file, parameter_name, default):
    with open(config_file, encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}

    parameters = (
        document.get("scan_planner_node", {}).get("ros__parameters", {})
    )
    value = parameters.get(parameter_name, default)
    if not isinstance(value, bool):
        raise RuntimeError(
            f"{config_file}: parameter '{parameter_name}' must be true or false"
        )
    return value


def _read_string_parameter(config_file, parameter_name, default):
    with open(config_file, encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}

    parameters = (
        document.get("scan_planner_node", {}).get("ros__parameters", {})
    )
    value = parameters.get(parameter_name, default)
    if not isinstance(value, str) or not value.strip():
        raise RuntimeError(
            f"{config_file}: parameter '{parameter_name}' must be a non-empty string"
        )
    return value


def generate_launch_description():
    package_share = get_package_share_directory("scan_planner")
    planner_config = os.path.join(
        package_share,
        "config",
        "planner_params.yaml",
    )
    rviz_config = os.path.join(package_share, "rviz", "mode3.rviz")

    requested_rviz = _read_bool_parameter(
        planner_config, "visualization.use_rviz", False
    )
    republish_point_cloud_for_rviz = _read_bool_parameter(
        planner_config, "visualization.republish_point_cloud_for_rviz", False
    )
    rviz_point_cloud_topic = _read_string_parameter(
        planner_config,
        "visualization.rviz_point_cloud_topic",
        "/lidar_points_rviz",
    )
    rviz_point_cloud_frame = _read_string_parameter(
        planner_config, "visualization.rviz_point_cloud_frame", "lidar_frame"
    )
    point_cloud_topic = _read_string_parameter(
        planner_config, "topics.point_cloud", "/lidar_points"
    )
    configured_use_sim_time = _read_bool_parameter(
        planner_config, "use_sim_time", False
    )
    visualization_use_sim_time = _read_bool_parameter(
        planner_config,
        "visualization.use_sim_time",
        configured_use_sim_time,
    )
    running_on_dog = os.environ.get("WHEELDOG_PLATFORM") == "dog"
    # PC端是否使用bag时间与“是否打开RViz”是两件事。即使临时关闭RViz，
    # rosbag --loop仍必须让规划器使用/clock，才能自动识别时间回跳并重置。
    # dog3通过平台环境变量继续强制使用真机时间，无需人工改YAML。
    runtime_use_sim_time = (
        configured_use_sim_time
        if running_on_dog
        else visualization_use_sim_time
    )

    actions = [
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            parameters=[planner_config, {"use_sim_time": runtime_use_sim_time}],
        )
    ]

    if requested_rviz and running_on_dog:
        actions.append(
            LogInfo(
                msg=(
                    "visualization.use_rviz=true, but RViz is disabled on dog3 "
                    "(WHEELDOG_PLATFORM=dog)."
                )
            )
        )
    elif requested_rviz:
        if not os.path.isfile(rviz_config):
            raise RuntimeError(f"RViz config not found: {rviz_config}")
        if republish_point_cloud_for_rviz:
            actions.extend(
                [
                    LogInfo(
                        msg=(
                            "Republishing point cloud for RViz: "
                            f"{point_cloud_topic} -> {rviz_point_cloud_topic} "
                            f"(frame={rviz_point_cloud_frame})"
                        )
                    ),
                    Node(
                        package="scan_planner",
                        executable="pointcloud_frame_alias.py",
                        name="rviz_pointcloud_frame_alias",
                        output="screen",
                        parameters=[
                            {
                                "input_topic": point_cloud_topic,
                                "output_topic": rviz_point_cloud_topic,
                                "output_frame": rviz_point_cloud_frame,
                            }
                        ],
                    ),
                ]
            )
        actions.extend(
            [
                LogInfo(msg=f"Starting RViz with mode3 config: {rviz_config}"),
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="rviz2",
                    output="screen",
                    arguments=["-d", rviz_config],
                    parameters=[{"use_sim_time": runtime_use_sim_time}],
                ),
            ]
        )
    else:
        actions.append(
            LogInfo(msg="visualization.use_rviz=false; starting planner only.")
        )

    return LaunchDescription(actions)
