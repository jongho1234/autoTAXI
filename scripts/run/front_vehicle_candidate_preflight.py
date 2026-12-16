#!/usr/bin/env python3
"""Validate and record the explicit, non-actuating CenterPoint V4 candidate."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def prepare(root):
    import yaml

    root = Path(root).resolve()
    candidate_path = root / "config/candidates/front_vehicle_centerpoint_execution_candidate.yaml"
    model_dir = root / "assets/models/centerpoint_tiny"
    bpp_candidate = root / "config/candidates/town03_bpp_front_vehicle_candidate.param.yaml"
    bpp_base = root / "config/maps/town03_behavior_path_planner.param.yaml"
    default_policy = yaml.safe_load((root / "config/front_vehicle_response.yaml").read_text())
    candidate = yaml.safe_load(candidate_path.read_text())
    bpp = yaml.safe_load(bpp_candidate.read_text())["/**"]["ros__parameters"]
    base = yaml.safe_load(bpp_base.read_text())["/**"]["ros__parameters"]

    if candidate.get("status") != "PREPARED_NOT_ACTIVE":
        raise ValueError("candidate must remain PREPARED_NOT_ACTIVE")
    defaults = candidate["current_defaults"]
    if defaults != {
        "lidar_detection_model": "clustering",
        "front_vehicle_response_enabled": False,
        "bpp_lane_change_enabled": False,
    }:
        raise ValueError("default clustering/policy-off contract changed")
    if default_policy.get("enabled") is not False or default_policy.get("enable_bpp_lane_change") is not False:
        raise ValueError("live front vehicle behavior config must remain OFF")
    if candidate["candidate_session"]["lidar_detection_model"] != "centerpoint/centerpoint_tiny":
        raise ValueError("unexpected detector selection")
    if not all(bpp.get(key) == value for key, value in base.items()):
        raise ValueError("candidate BPP configuration changed baseline values")
    expected = candidate["candidate_session"]["bpp_collision_parameters"]
    actual = bpp["lane_change"]
    if actual.get("target_object", {}).get("unknown") is not expected["target_object_unknown"]:
        raise ValueError("UNKNOWN collision setting mismatch")
    if actual.get("collision_check", {}).get("use_all_predicted_paths") is not expected["use_all_predicted_paths"]:
        raise ValueError("predicted-path collision setting mismatch")
    if actual.get("collision_check", {}).get("check_current_lanes") is not expected["check_current_lanes"]:
        raise ValueError("current-lane collision setting mismatch")
    if bpp.get("refine_goal_search_radius_range") != 0.0:
        raise ValueError("Town03 goal connector policy changed")

    checksum_file = model_dir / "SHA256SUMS"
    if not checksum_file.is_file():
        raise FileNotFoundError(checksum_file)
    verified = subprocess.run(
        ["sha256sum", "-c", "SHA256SUMS"], cwd=model_dir,
        text=True, capture_output=True, check=False,
    )
    if verified.returncode:
        raise ValueError("CenterPoint model checksum verification failed: " + verified.stderr.strip())
    files = {}
    for line in checksum_file.read_text().splitlines():
        digest, name = line.split(None, 1)
        name = name.lstrip(" *")
        path = model_dir / name
        if not path.is_file():
            raise FileNotFoundError(path)
        files[name] = {"sha256": digest, "bytes": path.stat().st_size}
    required = {
        "centerpoint_tiny_ml_package.param.yaml",
        "detection_class_remapper.param.yaml",
        "pts_voxel_encoder_centerpoint_tiny.onnx",
        "pts_backbone_neck_head_centerpoint_tiny.onnx",
        "pts_voxel_encoder_centerpoint_tiny.engine",
        "pts_backbone_neck_head_centerpoint_tiny.engine",
    }
    missing = sorted(required - files.keys())
    if missing:
        raise ValueError("CenterPoint Tiny bundle missing required assets: " + ", ".join(missing))
    return {
        "schema": "front_vehicle_centerpoint_start_manifest/v1",
        "status": "CANDIDATE_VALIDATED_NOT_ACTIVE",
        "default_model": "clustering",
        "candidate_model": candidate["candidate_session"]["lidar_detection_model"],
        "model_source": str(model_dir),
        "model_container_mount": candidate["candidate_session"]["model_container_mount"],
        "model_sha256_manifest": sha256(checksum_file),
        "model_files": files,
        "bpp_candidate_source": str(bpp_candidate),
        "bpp_candidate_sha256": sha256(bpp_candidate),
        "bpp_baseline_source": str(bpp_base),
        "bpp_baseline_sha256": sha256(bpp_base),
        "bpp_mount_target": expected["mount_target"],
        "bpp_parameters_expected": {
            "lane_change.target_object.unknown": True,
            "lane_change.collision_check.use_all_predicted_paths": True,
            "lane_change.collision_check.check_current_lanes": True,
            "refine_goal_search_radius_range": 0.0,
        },
        "front_vehicle_behavior_enabled": False,
        "bpp_lane_change_enabled": False,
        "launch_arguments": {
            "lidar_detection_model_type": "centerpoint",
            "lidar_detection_model_name": "centerpoint_tiny",
            "lidar_detection_model": "centerpoint/centerpoint_tiny",
            "data_path": candidate["candidate_session"]["model_data_root"],
        },
        "topic_chain": candidate["candidate_session"]["output_chain"],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.root)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    temporary.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    temporary.replace(args.output)
    print(json.dumps({"result": "PASS", "output": str(args.output),
                      "model_assets": len(result["model_files"]),
                      "front_vehicle_behavior_enabled": False,
                      "bpp_lane_change_enabled": False}, sort_keys=True))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"candidate preflight failed: {type(error).__name__}: {error}", file=sys.stderr)
        raise SystemExit(2)
