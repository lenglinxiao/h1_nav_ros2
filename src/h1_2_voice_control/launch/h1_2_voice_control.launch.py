"""Launch M260C speech without starting navigation or motion."""
import os
from pathlib import Path
import stat

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def account_environment(path):
    # Parse data only. Never source shell commands or put secrets in ROS parameters.
    keys = {"AIUI_APPID", "AIUI_APP_KEY", "AIUI_API_SECRET"}
    if not path.exists():
        return {}
    values = {}
    with path.open(encoding="utf-8") as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise PermissionError(f"Use a private file owned by this account (chmod 600): {path}")
        for i, line in enumerate(stream, 1):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            key, sep, value = line.partition("=")
            if not sep or key not in keys or key in values:
                raise ValueError(f"Invalid AIUI entry at {path}, line {i}")
            values[key] = value.strip()
    return values


def generate_launch_description():
    package = "h1_2_voice_control"
    default = PathJoinSubstitution([FindPackageShare(package), "config", "voice.yaml"])
    credentials = account_environment(Path.home() / ".config/h1-2/voice.env")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        Node(package=package, executable=package, name=package, output="screen",
             additional_env=credentials, parameters=[LaunchConfiguration("config")]),
    ])
