#!/usr/bin/env python3
"""Extract only the locally supplied WHEELTEC V6.0 ROS 2 x64 ABI, never credentials."""
import argparse
import hashlib
from pathlib import Path
from zipfile import ZipFile

ARCHIVE_SHA256 = "37744c65f89300b4f49b66af5b6eeae28029897ac7decc9e369d7160b5792b60"
ROOT = Path(__file__).resolve().parent
HEADERS = ["AIUI.h", "AIUICommon.h", "AIUIConstant.h", "AIUIErrorCode.h", "AIUIType.h"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zipfile", type=Path, nargs="?")
    path = parser.parse_args().zipfile
    if path is None:
        files = list((Path.home() / "语音模块客户资料").glob(
            "*V6*/3.*/ROS*/ROS2/*不依赖小车版/wheeltec_mic_aiui.zip"))
        if len(files) != 1:
            parser.error("Specify the manufacturer's V6.0 non-car ROS 2 wheeltec_mic_aiui.zip")
        path = files[0]
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        if digest.hexdigest() != ARCHIVE_SHA256:
            parser.error("Unknown SDK archive. Check ABI and license before updating the allowlist.")
        with ZipFile(stream) as sdk:
            paths = {f"include/aiui/{h}": f"include/aiui/{h}" for h in HEADERS}
            paths["lib/x64/libaiui.so"] = "libs/x64/libaiui.so"
            for dest, src in paths.items():
                target = ROOT / dest
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(sdk.read("wheeltec_mic_aiui/" + src))
    print(f"Extracted x86_64 headers and libaiui.so to {ROOT} for local use only.")


if __name__ == "__main__":
    main()
