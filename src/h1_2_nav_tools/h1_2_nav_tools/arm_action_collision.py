"""Validate an action against the installed H1-2 right-arm/torso meshes."""

import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from .arm_action_tasks import ArmActionError, joint_order_for, task_arm

_RIGHT_LINKS = (
    "torso_link", "right_shoulder_pitch_link", "right_shoulder_roll_link",
    "right_shoulder_yaw_link", "right_elbow_link", "right_wrist_roll_link",
    "right_wrist_pitch_link", "right_wrist_yaw_link",
)
_LEFT_LINKS = tuple(name.replace("right_", "left_") for name in _RIGHT_LINKS)


def _vector(text, default):
    values = [float(word) for word in (text or default).split()]
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError("invalid URDF vector")
    return values


def _origin(node):
    origin = node.find("origin")
    attributes = {} if origin is None else origin.attrib
    return {
        "xyz": _vector(attributes.get("xyz"), "0 0 0"),
        "rpy": _vector(attributes.get("rpy"), "0 0 0"),
    }


def _model(root, arm="right"):
    model = ET.parse(root / "model" / "h1_2.urdf").getroot()
    geometry, joints = [], []
    links = _LEFT_LINKS if arm == "left" else _RIGHT_LINKS
    order = joint_order_for(arm)
    for index, name in enumerate(links):
        link = model.find(f"./link[@name='{name}']")
        collisions = link.findall("collision")
        if index == len(links) - 1 and not collisions:
            collisions = link.findall("visual")
        if len(collisions) != 1:
            raise ValueError("ambiguous collision geometry")
        collision = collisions[0]
        mesh = collision.find("geometry/mesh")
        filename = mesh.attrib["filename"]
        candidate = Path(filename)
        if candidate.parent != Path("meshes") or candidate.suffix.lower() != ".stl":
            raise ValueError("unexpected collision mesh")
        geometry.append({
            **_origin(collision), "mesh": str(root / "model" / candidate),
            "scale": _vector(mesh.get("scale"), "1 1 1"),
            "name": name,
        })
        if index:
            joint = model.find(f"./joint[@name='{order[index - 1]}']")
            if (joint.get("type") != "revolute" or joint.find("parent").get("link") != links[index - 1]
                    or joint.find("child").get("link") != name):
                raise ValueError("invalid joint chain")
            axis = _vector(joint.find("axis").get("xyz"), "1 0 0")
            if not any(axis):
                raise ValueError("invalid joint axis")
            joints.append({**_origin(joint), "axis": axis})
    return {"geometry": geometry, "joints": joints}


def check_action_path(start, points, *, actual=None, asset_root=None, arm="right"):
    """Reject a sampled model collision or unavailable validator; no robot access."""
    if asset_root is None:
        from ament_index_python.packages import get_package_share_directory
        try:
            asset_root = Path(get_package_share_directory("h1_2_nav_tools")) / "assets" / "arm_preview"
        except LookupError as exc:
            raise ArmActionError("未找到实机路径检查的模型资源。", 503) from exc
    root = Path(asset_root).resolve()
    try:
        model = _model(root, task_arm(arm))
        poses = [list(start), *(point["joints"] for point in points)]
        if actual is not None:
            poses.insert(0, list(actual))
        result = subprocess.run(
            ["node", "--experimental-default-type=module", str(root / "check-action-path.mjs")],
            input=json.dumps({**model, "poses": poses}, allow_nan=False),
            text=True, capture_output=True, timeout=20, check=True,
        )
        outcome = json.loads(result.stdout)
        if "collision" in outcome:
            segment, first, second = outcome["collision"]
            raise ArmActionError(f"实机路径检查发现碰撞（第 {segment} 段）：{first} / {second}。", 422)
        if outcome.get("clear") is not True:
            raise ValueError("unrecognized path check")
    except (OSError, subprocess.SubprocessError, ValueError, TypeError, KeyError, AttributeError, ET.ParseError) as exc:
        raise ArmActionError("实机路径检查不可用，未执行任务。", 503) from exc
