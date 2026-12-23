"""Bind exported online points to the map artifacts from the same session."""

import hashlib
import json
import os
import stat
import tempfile
from pathlib import Path


def map_artifact_signature(paths):
    signatures = []
    for path in paths:
        canonical = Path(path).resolve(strict=True)
        info = canonical.stat()
        if not stat.S_ISREG(info.st_mode) or info.st_size == 0:
            raise OSError(f"Map artifact is not a nonempty regular file: {canonical}")
        signatures.append((str(canonical), info.st_dev, info.st_ino, info.st_size,
                           info.st_mtime_ns, info.st_ctime_ns))
    return tuple(signatures)


def export_path(workspace, task_id, map_paths):
    identity = [task_id, *(str(Path(path).resolve()) for path in map_paths)]
    digest = hashlib.sha256(json.dumps(identity, ensure_ascii=False).encode("utf-8")).hexdigest()
    return Path(workspace) / "maps" / "tasks" / ".offline" / f"{digest}.json"


def write_map_points(path, signatures, document):
    path = Path(path)
    payload = {**document, "frame_id": "map", "online_map_artifacts": signatures}
    path.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                         prefix=f".{path.name}.", delete=False) as temp:
            temp_path = Path(temp.name)
            json.dump(payload, temp, ensure_ascii=False, indent=2)
            temp.write("\n")
        os.replace(temp_path, path)
    finally:
        if temp_path is not None:
            temp_path.unlink(missing_ok=True)


def resolve_map_points(path, signatures):
    try:
        document = json.loads(Path(path).read_text(encoding="utf-8"))
        return (isinstance(document, dict) and document.get("frame_id") == "map"
                and isinstance(document.get("points"), dict) and bool(document["points"])
                and document.get("online_map_artifacts") == [list(item) for item in signatures])
    except (OSError, UnicodeError, ValueError, TypeError):
        return False
