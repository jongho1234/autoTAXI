#!/usr/bin/env python3
"""Fetch a pinned, COCO-pretrained YOLOv5s ONNX into ignored session data."""

import argparse
import hashlib
import os
import shutil
import tempfile
import urllib.request
from pathlib import Path


MODEL_URL = "https://github.com/ultralytics/yolov5/releases/download/v7.0/yolov5s.onnx"
MODEL_SHA256 = "8bc25a47abdbe2fd23e30eb948746bf856b031ea3cc815166687f52db9f8c659"
LOCAL_SOURCE = Path("/project/external/experimental_perception/yolov5s-v7.0.onnx")


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as model_file:
        for chunk in iter(lambda: model_file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def ensure_model(destination):
    """Reuse a verified asset or download and atomically install it."""
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.is_file() and sha256(destination) == MODEL_SHA256:
        print(f"YOLOv5s model already verified: {destination}")
        return

    descriptor, temporary_name = tempfile.mkstemp(
        prefix="yolov5s-", suffix=".download", dir=destination.parent
    )
    os.close(descriptor)
    temporary = Path(temporary_name)
    try:
        if LOCAL_SOURCE.is_file() and sha256(LOCAL_SOURCE) == MODEL_SHA256:
            print(f"Using verified local YOLOv5s model: {LOCAL_SOURCE}")
            shutil.copyfile(LOCAL_SOURCE, temporary)
        else:
            print(f"Downloading YOLOv5s model to {destination}")
            urllib.request.urlretrieve(MODEL_URL, temporary)
        actual_hash = sha256(temporary)
        if actual_hash != MODEL_SHA256:
            raise RuntimeError(
                f"YOLOv5s checksum mismatch: expected {MODEL_SHA256}, got {actual_hash}"
            )
        os.replace(temporary, destination)
    finally:
        if temporary.exists():
            temporary.unlink()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    ensure_model(args.output)


if __name__ == "__main__":
    main()
