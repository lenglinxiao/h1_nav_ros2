import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/h1_2_nav_tools"))
from h1_2_nav_tools.online_map_points import (
    export_path, map_artifact_signature, resolve_map_points, write_map_points,
)


def test_export_preserves_points_and_binds_map_revision(tmp_path):
    paths = tuple(tmp_path / name for name in ("map.yaml", "map.pgm", "map.pcd"))
    for path in paths:
        path.write_text("map data")
    signature = map_artifact_signature(paths)
    target = export_path(tmp_path, "task/一", paths)
    document = {"frame_id": "camera_init", "points": {"A": {"position": {"x": 1.25}}},
                "updated_at": "original"}
    write_map_points(target, signature, document)
    saved = json.loads(target.read_text())
    assert document["frame_id"] == "camera_init"
    assert saved["points"] == document["points"] and saved["updated_at"] == "original"
    assert resolve_map_points(target, signature)
    paths[1].write_text("new map data")
    assert export_path(tmp_path, "task/一", paths) == target
    assert not resolve_map_points(target, map_artifact_signature(paths))
    assert export_path(tmp_path, "other", paths) != target


def test_signature_rejects_missing_empty_and_directory(tmp_path):
    empty = tmp_path / "empty"
    empty.touch()
    for path in (empty, tmp_path, tmp_path / "missing"):
        with pytest.raises(OSError):
            map_artifact_signature((path,))


def test_resolve_rejects_missing_corrupt_wrong_frame_or_empty_points(tmp_path):
    target = tmp_path / "points.json"
    signature = (("/map", 1, 2, 3, 4, 5),)
    assert not resolve_map_points(target, signature)
    target.write_text("{")
    assert not resolve_map_points(target, signature)
    for document in ({"frame_id": "camera_init", "points": {"A": {}}},
                     {"frame_id": "map", "points": {}},
                     {"frame_id": "map", "points": []}):
        document["online_map_artifacts"] = [list(signature[0])]
        target.write_text(json.dumps(document))
        assert not resolve_map_points(target, signature)
