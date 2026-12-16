#!/usr/bin/env python3
"""Explicit build of the Passenger read-only Autoware geometry adapter. No startup hook."""
import hashlib,json,subprocess
from pathlib import Path


def sources():
    here=Path(__file__).resolve().parent
    return [here/'map_geometry.cpp',here/'map_geometry_build/CMakeLists.txt']


def source_hashes():return {str(p.name):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources()}


def build_directory():
    digest=hashlib.sha256(json.dumps(source_hashes(),sort_keys=True).encode()).hexdigest()[:20]
    return Path('/tmp')/('passenger-native-map-'+digest)


if __name__=='__main__':
    target=build_directory();here=Path(__file__).resolve().parent
    subprocess.run(['cmake','-S',str(here/'map_geometry_build'),'-B',str(target)],check=True)
    subprocess.run(['cmake','--build',str(target),'-j2'],check=True)
    binary=target/'passenger_native_map_geometry'
    manifest=dict(sources=source_hashes(),binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
    binary.with_suffix('.build.json').write_text(json.dumps(manifest,indent=2))
    print(str(binary))
