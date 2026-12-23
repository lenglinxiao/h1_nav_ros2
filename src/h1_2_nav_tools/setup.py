from glob import glob
from os.path import isfile
from setuptools import find_packages, setup

package_name = "h1_2_nav_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/config", glob("config/*.json")),
        (f"share/{package_name}/behavior_trees", glob("behavior_trees/*.xml")),
        (f"share/{package_name}/rviz", glob("rviz/*.rviz")),
        (f"share/{package_name}/urdf", glob("urdf/*.urdf")),
        (f"share/{package_name}/assets", [path for path in glob("assets/*") if isfile(path)]),
        (f"share/{package_name}/assets/arm_preview", [
            "assets/arm_preview/editor.js", "assets/arm_preview/viewer.js", "assets/arm_preview/check-action-path.mjs",
        ]),
        (f"share/{package_name}/assets/arm_preview/vendor", [
            "assets/arm_preview/vendor/three.module.js", "assets/arm_preview/vendor/STLLoader.js",
            "assets/arm_preview/vendor/OrbitControls.js", "assets/arm_preview/vendor/LICENSE",
            "assets/arm_preview/vendor/three-mesh-bvh.module.js",
            "assets/arm_preview/vendor/THREE_MESH_BVH_LICENSE",
        ]),
        (f"share/{package_name}/assets/arm_preview/model", ["../h1_2_description/h1_2.urdf"]),
        (f"share/{package_name}/assets/arm_preview/model/meshes", [
            f"../h1_2_description/meshes/{name}" for name in (
                "torso_link.STL", "right_shoulder_pitch_link.STL", "right_shoulder_roll_link.STL",
                "right_shoulder_yaw_link.STL", "right_elbow_link.STL", "right_wrist_roll_link.STL",
                "right_wrist_pitch_link.STL", "left_shoulder_pitch_link.STL", "left_shoulder_roll_link.STL",
                "left_shoulder_yaw_link.STL", "left_elbow_link.STL", "left_wrist_roll_link.STL",
                "left_wrist_pitch_link.STL", "wrist_yaw_link.STL",
            )
        ]),
        (f"share/{package_name}/path", glob("path/*.txt")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="ROS2 navigation helper nodes migrated from H1-2Nav2D.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "path_to_waypoint = h1_2_nav_tools.path_to_waypoint:main",
            "play_teaching_path = h1_2_nav_tools.play_teaching_path:main",
            "record_teaching_path = h1_2_nav_tools.record_teaching_path:main",
            "local2map_odom = h1_2_nav_tools.local2map_odom:main",
            "fastlio_odom_adapter = h1_2_nav_tools.fastlio_odom_adapter:main",
            "pointcloud_frame_adapter = h1_2_nav_tools.pointcloud_frame_adapter:main",
            "goal_pose_to_nav2 = h1_2_nav_tools.goal_pose_to_nav2:main",
            "velocity_smoother_ema = h1_2_nav_tools.velocity_smoother_ema:main",
            "costmap_clear_on_initialpose = h1_2_nav_tools.costmap_clear_on_initialpose:main",
            "pointcloud_to_occupancy_grid = h1_2_nav_tools.pointcloud_to_occupancy_grid:main",
            "simple_pointcloud_to_laserscan = h1_2_nav_tools.simple_pointcloud_to_laserscan:main",
            "initialpose_time_adapter = h1_2_nav_tools.initialpose_time_adapter:main",
            "odometry_z_offset = h1_2_nav_tools.odometry_z_offset:main",
            "auto_initial_pose = h1_2_nav_tools.auto_initial_pose:main",
            "simple_grid_navigator = h1_2_nav_tools.simple_grid_navigator:main",
            "slam_grid_navigator = h1_2_nav_tools.slam_grid_navigator:main",
            "cmd_vel_to_sport_mode = h1_2_nav_tools.cmd_vel_to_sport_mode:main",
            "memory_point_markers = h1_2_nav_tools.memory_point_markers:main",
            "memory_point_manager = h1_2_nav_tools.memory_point_manager:main",
            "memory_route_runner = h1_2_nav_tools.memory_route_runner:main",
            "teaching_route_runner = h1_2_nav_tools.teaching_route_runner:main",
            "memory_point_cli = h1_2_nav_tools.memory_point_cli:main",
            "route_runner_cli = h1_2_nav_tools.route_runner_cli:main",
            "h1_2_nav_gui = h1_2_nav_tools.h1_2_nav_gui:main",
            "h1_2_nav_web_gui = h1_2_nav_tools.h1_2_nav_web_gui:main",
        ],
    },
)
