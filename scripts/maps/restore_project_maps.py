#!/usr/bin/env python3
"""Verify the versioned map bundle and safely install its Town03 base assets.

No running Docker container, simulator, source map or mismatching destination
is modified. corrected_v2 is selected by the existing audited startup pipeline.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify-only', action='store_true')
    parser.add_argument('--map-root', type=Path, default=Path.home()/'autoware_data/maps')
    args = parser.parse_args()
    manifest = json.loads((ROOT/'maps/manifest.json').read_text())
    for row in manifest['files']:
        source = ROOT/row['path']
        if not source.is_file() or source.stat().st_size != row['bytes'] or sha256(source) != row['sha256']:
            raise RuntimeError(f"Map missing or checksum mismatch: {row['path']}; run git lfs pull first")
    inputs = ['lanelet2_map.osm', 'pointcloud_map.pcd', 'map_projector_info.yaml']
    target = args.map_root.expanduser()/'Town03'
    if not args.verify_only:
        # Validate all existing destinations BEFORE writing any file.
        for name in inputs:
            source = ROOT/'maps/Town03'/name
            dest = target/name
            if dest.exists() and (not dest.is_file() or sha256(dest) != sha256(source)):
                raise RuntimeError(f"Different destination left unchanged: {dest}; choose another --map-root")
            if dest.is_symlink() and not dest.exists():
                raise RuntimeError(f"Broken destination symlink left unchanged: {dest}")
        target.mkdir(parents=True, exist_ok=True)
        for name in inputs:
            source = ROOT/'maps/Town03'/name
            dest = target/name
            if dest.exists():
                continue
            fd, temporary = tempfile.mkstemp(prefix=name+'.', dir=target)
            try:
                with os.fdopen(fd, 'wb') as stream, source.open('rb') as incoming:
                    shutil.copyfileobj(incoming, stream)
                    stream.flush(); os.fsync(stream.fileno())
                os.replace(temporary, dest)
            finally:
                if os.path.exists(temporary): os.unlink(temporary)
    print(json.dumps(dict(verified_files=len(manifest['files']),
        bytes=sum(r['bytes'] for r in manifest['files']),
        map_version=manifest['map_version'],
        installed_to=None if args.verify_only else str(target))))


if __name__ == '__main__':
    main()
