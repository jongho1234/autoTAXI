#!/usr/bin/env python3
"""Verify that a running ROS component has mapped the Frenet-fix BPP library."""

import argparse
import hashlib
import json
from pathlib import Path
import sys


LIBRARY = "libautoware_behavior_path_lane_change_module.so"
DEFAULT_OVERLAY = Path("/tmp/autoware-lane-change-frenet-kink-0.52.0/install")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def verify(proc_root: Path, overlay: Path, library: str = LIBRARY) -> dict:
    expected_candidates = list(overlay.rglob(library))
    if len(expected_candidates) != 1:
        raise RuntimeError(f"expected one patched library under {overlay}, found {len(expected_candidates)}")
    expected = expected_candidates[0].resolve()
    loaded = []
    for maps in proc_root.glob("[0-9]*/maps"):
        try:
            cmdline = (maps.parent / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            for line in maps.read_text(errors="replace").splitlines():
                fields = line.split(maxsplit=5)
                if len(fields) != 6:
                    continue
                mapped = fields[5].removesuffix(" (deleted)")
                if Path(mapped).name != library:
                    continue
                loaded.append({"pid": int(maps.parent.name), "cmdline": cmdline.strip(), "path": mapped})
        except (OSError, ValueError):
            continue
    if not loaded:
        raise RuntimeError(f"no running process has {library} mapped")
    matching = [entry for entry in loaded if Path(entry["path"]).resolve() == expected]
    if not matching:
        paths = sorted({entry["path"] for entry in loaded})
        raise RuntimeError(f"BPP loaded from unexpected path(s): {paths}; expected {expected}")
    return {
        "result": "PASS",
        "library": library,
        "loaded_by": matching,
        "resolved_path": str(expected),
        "sha256": sha256(expected),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--proc-root", type=Path, default=Path("/proc"))
    parser.add_argument("--overlay", type=Path, default=DEFAULT_OVERLAY)
    parser.add_argument("--library", default=LIBRARY)
    args = parser.parse_args()
    try:
        result = verify(args.proc_root, args.overlay, args.library)
    except (OSError, RuntimeError) as exc:
        print(json.dumps({"result": "FAIL", "reason": str(exc)}, sort_keys=True))
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
