"""Source-level integration checks. Runtime tests live in the voice package."""
from pathlib import Path
import runpy
import sys
import types
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
VOICE = ROOT / "src/h1_2_voice_control"


def test_voice_defaults_and_topic_boundary():
    params = yaml.safe_load((VOICE / "config/voice.yaml").read_text())["h1_2_voice_control"]["ros__parameters"]
    assert params["tts"]["enabled"] is True
    assert params["asr"]["enabled"] is params["wakeup"]["enabled"] is False
    assert "CARD=Device," in params["device"]["speaker"]
    assert "CARD=XFMDPV0018," in params["device"]["microphone"]
    code = (VOICE / "src/voice_node.cpp").read_text()
    for name in ("speak", "stop", "status", "listen", "recognized", "wakeup", "direction"):
        assert f'"/h1_2/voice/{name}"' in code
    for removed in ("/cmd_vel", "/h1_2/voice_command", "/dev/myspeech", "execute_gesture"):
        assert removed not in code
    manifest = ET.parse(VOICE / "package.xml")
    assert manifest.findtext("export/build_type") == "ament_cmake"
    assert not (ROOT / "src/h1_2_nav_tools/h1_2_nav_tools/h1_2_voice_action_bridge.py").exists()


def test_private_credentials_are_not_shell_commands(tmp_path, monkeypatch):
    # Permit source tests on hosts without a sourced ROS environment.
    for module, names in {
        "launch": ["LaunchDescription"], "launch.actions": ["DeclareLaunchArgument"],
        "launch.substitutions": ["LaunchConfiguration", "PathJoinSubstitution"],
        "launch_ros.actions": ["Node"], "launch_ros.substitutions": ["FindPackageShare"],
    }.items():
        stub = types.ModuleType(module)
        for name in names:
            setattr(stub, name, object)
        monkeypatch.setitem(sys.modules, module, stub)
    read = runpy.run_path(str(VOICE / "launch/h1_2_voice_control.launch.py"))["account_environment"]
    path = tmp_path / "voice.env"
    assert read(path) == {}
    path.write_text("AIUI_APPID=example\nAIUI_APP_KEY=placeholder\n")
    path.chmod(0o644)
    with pytest.raises(PermissionError):
        read(path)
    path.chmod(0o600)
    assert read(path)["AIUI_APPID"] == "example"
    path.write_text("export AIUI_APP_KEY=private-value")
    with pytest.raises(ValueError) as exc:
        read(path)
    assert "private-value" not in str(exc.value)
