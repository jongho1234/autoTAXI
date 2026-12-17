# Sources and third-party notices

## CARLA-derived maps

Town03 base OSM and PCD originate from the CARLA simulator project's
[autoware-contents](https://bitbucket.org/carla-simulator/autoware-contents/)
repository, local source revision `062f94b5322e679ee0430e2daa6995dca9f7f0ea`.
The original README describes this repository as CARLA/Autoware map and
configuration data; it contains no separate LICENSE file at that revision.

The CARLA 0.9.15 project's [license notice](https://github.com/carla-simulator/carla/tree/0.9.15#licenses)
identifies CARLA-specific assets as CC-BY and CARLA-specific software as MIT.
The notice does not specify a Creative Commons version, so none is invented here.
Attribution: CARLA Simulator contributors / Computer Vision Center (CVC),
Universitat Autònoma de Barcelona (UAB). See also
[CARLA](https://carla.org/) and the upstream
[software LICENSE](https://github.com/carla-simulator/carla/blob/0.9.15/LICENSE),
preserved in `licenses/CARLA-0.9.15-LICENSE.txt`.

The packaged PCD is byte-identical to the official contents source copy.
Lanelet maps have project modifications: connectivity, signal references,
parking/shoulder Lanelets and audited corrected_v2 lane changes. These modified
maps retain the upstream CARLA asset attribution. Exact files, hashes and source
roles are listed in `maps/manifest.json`. This is map data, not Unreal Engine
source, CARLA executables or editable vehicle/building asset packages.

## Software and optional models

Autoware/ROS/Lanelet2 are external dependencies installed through their images
and packages; their own notices and licenses remain applicable. No installed
Autoware/CARLA distribution is bundled here. Source files with upstream notices
retain those notices. The RViz package declares its existing Apache-2.0 license.

Optional YOLO/Roboflow model weights and datasets are excluded. The existing
download tools identify pinned model URLs/checksums; users must review the
upstream Ultralytics/Roboflow terms before enabling optional camera experiments.
No repository-wide relicensing of other contributors' source is asserted.

## CenterPoint Tiny model sources

Official distributor: Autoware Foundation.
Official model repository: https://huggingface.co/AutowareFoundation/lidar_centerpoint
Model version: `v3.0` (revision `4ccd240d715bfd06ca0bc12daf12ae77a39ad5b9`).
Versioned distribution: https://huggingface.co/AutowareFoundation/lidar_centerpoint/tree/v3.0

The following unmodified ONNX files are covered by the upstream Apache-2.0 declaration:

- `assets/models/centerpoint_tiny/pts_voxel_encoder_centerpoint_tiny.onnx`
- `assets/models/centerpoint_tiny/pts_backbone_neck_head_centerpoint_tiny.onnx`

Both files match the SHA256 values in the official versioned distribution.
A complete copy of Apache License 2.0 is included in
`licenses/CenterPoint-Apache-2.0-LICENSE.txt`.
License source: https://www.apache.org/licenses/LICENSE-2.0.txt

The upstream model README and deployment metadata are preserved in
`assets/models/centerpoint_tiny/`. Retain the training-data and legal notices
in that README; this entry does not replace or remove them.

The official `v3.0` distribution has no separate NOTICE file in its file listing.
No replacement upstream NOTICE has been invented.

TensorRT engines are generated locally for the target GPU and are not versioned.

## V4 Behavior Path overlays

The packages under `third_party/v4_overlays/` are based on Autoware Universe
0.52.0, revision `6e477c645efec33f7909095eea684474e97f5e3d`. The package
manifests and source files retain the upstream Apache 2.0 notices. See the
[Apache 2.0 license text](licenses/CenterPoint-Apache-2.0-LICENSE.txt).

## EKF localizer library

`runtime-libs/libautoware_ekf_localizer.so` is a locally built, modified copy of
the Autoware EKF localizer (Apache 2.0). `scripts/run/interactive_persistent_demo_v4.sh`
checks its SHA256 before use. The change is published as
`third_party/v4_overlays/ekf-localizer/ekf_localizer.patch` against Autoware Core
1.9.0, revision `f25f83c632c1984ec276c894c41857d4abc0dad8`, and
`scripts/run/build_ekf_localizer.sh` rebuilds the identical file. Set `TOWN03_EKF_LOCALIZER_LIBRARY=` (empty) to run
with the library of the Autoware image instead.
