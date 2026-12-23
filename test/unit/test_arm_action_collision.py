from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/h1_2_nav_tools"))
from h1_2_nav_tools.arm_action_collision import check_action_path
from h1_2_nav_tools.arm_action_tasks import ArmActionError


@pytest.mark.skipif(not shutil.which("node"), reason="server path checker needs Node.js")
def test_checks_installed_geometry_and_fails_closed(tmp_path):
    assets = ROOT / "src/h1_2_nav_tools/assets/arm_preview"
    robot = ROOT / "src/h1_2_description"
    (tmp_path / "model").mkdir()
    (tmp_path / "model/h1_2.urdf").symlink_to(robot / "h1_2.urdf")
    (tmp_path / "model/meshes").symlink_to(robot / "meshes")
    (tmp_path / "check-action-path.mjs").symlink_to(assets / "check-action-path.mjs")
    zero = [0.0] * 7
    check_action_path(zero, [{"joints": [0, 0, 0, 0.05, 0, 0, 0]}], asset_root=tmp_path)
    with pytest.raises(ArmActionError) as failure:
        check_action_path(zero, [{"joints": [0, 0, 0.75, 0, 0, 0, 0]}], actual=zero, asset_root=tmp_path)
    assert failure.value.status == 422
    assert "torso_link / right_elbow_link" in str(failure.value)
    (tmp_path / "model/meshes").unlink()
    with pytest.raises(ArmActionError) as failure:
        check_action_path(zero, [{"joints": zero}], asset_root=tmp_path)
    assert failure.value.status == 503
