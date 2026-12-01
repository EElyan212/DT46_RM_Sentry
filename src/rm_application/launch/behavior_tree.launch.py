import os

import yaml

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory("rm_application"),
        "config",
    )
    behavior_tree_config = os.path.join(config_dir, "behavior_tree_params.yaml")
    chase_config = os.path.join(config_dir, "chase_params.yaml")

    # 复用过洞检测节点的洞矩形，避免两边分别维护一组边界
    hole_config = os.path.join(config_dir, "hole_params.yaml")
    with open(hole_config, encoding="utf-8") as config_file:
        hole_params = yaml.safe_load(config_file)

    detector_params = hole_params["hole_detector"]["ros__parameters"]
    hole_geometry_params = {
        "hole_rect": [
            detector_params["hole_x_min"],
            detector_params["hole_x_max"],
            detector_params["hole_y_min"],
            detector_params["hole_y_max"],
        ],
    }

    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="rm_application",
            executable="behavior_tree_node",
            output="screen",
            # 加载策略、视觉配置，并复用已有洞矩形
            parameters=[
                behavior_tree_config,
                chase_config,
                hole_geometry_params,
            ],
        ),
    ])
