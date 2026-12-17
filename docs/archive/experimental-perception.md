# Experimental Perception Baselines

**EXPERIMENTAL BASELINE — not a safety function and not enabled by default.**
These small ROS 2 nodes are intended to be read and changed by the project team.
They publish only under `/experimental/perception/...`; they do not replace or
feed Autoware planning/control inputs.

Town03 can instead use the separate [CARLA OpenDRIVE ID signal adapter](town03-carla-signals.md)
for Autoware planning while camera signal recognition is being improved. That
adapter is explicitly a simulator ground-truth source, not camera perception.

## Data flow

```text
CARLA front camera -> ROS bridge -> COCO YOLOv5s + HSV signal-color rule
                                             -> JSON detections + annotated debug image
                                   -> optional CARLA-trained YOLOv5s color model
CARLA LiDAR -> ROS bridge -> Autoware clustering/shape estimation -> box-rule baseline
                                                           -> candidates + RViz markers
```

The CARLA bridge input topics were checked in the Autoware 1.9.0 image:
`/sensing/camera/CAM_FRONT/image_raw` (`sensor_msgs/msg/Image`) and
`/sensing/lidar/top/pointcloud_before_sync` (`sensor_msgs/msg/PointCloud2`). The
interactive launch selects Autoware's clustering detector. Its shape-estimated
cluster output is `/perception/object_recognition/detection/clustering/objects`
(`autoware_perception_msgs/msg/DetectedObjects`). This baseline consumes those
actual LiDAR-derived boxes, not CARLA actor state. Point count is not available on
that simple output, so this first version uses the upstream cluster shape and
existence score rather than pretending to apply a point-count threshold.

## Run

First start the normal interactive simulation, then launch the optional nodes:

```bash
./scripts/run/interactive_demo.sh start
./scripts/run/experimental_perception.sh start
./scripts/run/experimental_perception.sh status
```

On first start, the wrapper verifies the local model at
`external/experimental_perception/yolov5s-v7.0.onnx`, or downloads the approximately
15 MB official YOLOv5s ONNX release if that file is absent. It verifies SHA-256
and installs pinned ONNX Runtime into an isolated session directory. Internet may
be needed for that first preparation; model binaries are not committed to Git. RViz's
existing `RecognitionResultOnImage` display is configured to show the annotated
camera feed. RViz's **2D Dummy Pedestrian** tool now places one real CARLA walker
at the selected map position and uses its **Velocity** Tool Property; see
[RViz pedestrian tool](rviz-pedestrian-tool.md). The panel's **Experimental
Pedestrian Candidates** MarkerArray display shows geometry-rule candidates
when the perception node is running. The tool never calls `world.tick()` or
controls the Ego. Press **Remove test pedestrians** when the test is finished.

Stop only these experiments with `./scripts/run/experimental_perception.sh stop`.
Stop the complete CARLA/Autoware/RViz session separately with
`./scripts/run/interactive_demo.sh stop`.

## Pedestrian candidate baseline

- Method: reuse Autoware's LiDAR Euclidean clusters and shape boxes, then apply
  simple height/width/length bounds.
- Outputs: compatible `DetectedObjects` at
  `/experimental/perception/pedestrian/objects` and green box/text markers at
  `/experimental/perception/pedestrian/markers`.
- Logs: per-frame candidate count, approximate distance (only when object and
  localization frames match), dimensions, sensor timestamp, and rule score in
  `logs/interactive-persistent-*/experimental-perception/pedestrian.jsonl`.
- `rule_score` is a pass/fail heuristic score, not a calibrated probability.

Known limits: Autoware clustering errors propagate; pedestrians may have too few
LiDAR returns; box geometry cannot reliably distinguish a pedestrian from a
small prop. The cluster output has no raw point count. This node is not connected
to Autoware's planner or controller.

## Traffic-light camera baseline

- Method: OpenCV HSV threshold masks in a configured image ROI, contour area and
  circularity checks; highest-scoring color wins.
- Input: actual CARLA camera image, not CARLA traffic-light actor state.
- Outputs: JSON `std_msgs/msg/String` at
  `/experimental/perception/traffic_light/result` and annotated BGR image at
  `/experimental/perception/traffic_light/debug_image`.
- JSONL includes sensor timestamp, state, heuristic confidence, processing time,
  candidate box and a `ground_truth_state: null` slot for later evaluation.

Known limits: HSV thresholds are lighting-sensitive; ROI is fixed; multiple
lamps/signs can be confused; no temporal filtering, map association or direction
reasoning exists. This prediction does not control Autoware.

## Camera object detection baseline

- Model: COCO-pretrained YOLOv5s ONNX, executed by ONNX Runtime on CPU. Selected
  COCO classes: person, car, bus, truck and traffic light.
- OpenCV still performs image resize, HSV processing and debug annotation.
- Signal state: OpenCV HSV/contour classification is restricted to a YOLOv5s
  traffic-light object box to reduce false color detections on roadside objects.
  The YAML can disable this requirement to compare plain color-threshold behavior.
- Outputs: JSON `std_msgs/msg/String` at
  `/experimental/perception/camera/detections` and annotated BGR image at
  `/experimental/perception/camera/debug_image`. The RViz
  `RecognitionResultOnImage` display shows this combined camera result.
- The model asset comes from the [official Ultralytics YOLOv5 v7.0 release](https://github.com/ultralytics/yolov5/releases/tag/v7.0).
  Check YOLOv5 licensing before redistributing the model; the binary is not committed.
- Logs: one JSONL record per processed image at
  `logs/interactive-persistent-*/experimental-perception/camera-objects.jsonl`.

This is an experimental starting point, not an automotive-grade detector. Small
or distant traffic lights can be missed; the upstream COCO evaluation reports
lower AP for traffic lights than for people. Lighting, weather, camera resolution
and CPU load affect results. There is no tracking, distance estimation, lane
association or connection to Autoware planning/control.

The local [Traffic Light Carla v1 Roboflow export](https://universe.roboflow.com/-m90zh/traffic-light-carla-zofrs)
has 65 labeled images (train 45, validation 13, test 7) and exactly three classes
in this order: Green, Red, Yellow. It has no person/car labels. The downloaded ZIP
contained three identical `data.yaml` entries and one unusually small 47x6 image;
the untouched ZIP remains in `~/Downloads`. An extracted, path-corrected local
copy is in `external/roboflow/traffic_light_carla_v1/` (Git-ignored).

A separate YOLOv5s v7.0 transfer-learning run used 20 CPU epochs at 640 pixels,
batch 8, freeze 10. Its fixed held-out 7-image test scored mAP@0.5 = 0.00115
(recall 0.0351). This is too weak to enable by default. The exported ONNX model
is retained locally at `external/experimental_perception/traffic_light_carla_v1.onnx`
with its training checkpoint `traffic_light_carla_v1.pt` (both Git-ignored).
The epoch metrics are in `logs/experimental-perception-yolov5s-carla-v1/results.csv`.
Set `camera_objects.signal_model_path` to
`/project/external/experimental_perception/traffic_light_carla_v1.onnx` only for
opt-in experiments; then `traffic_light.source` in the camera JSON is
`roboflow_yolov5s` on a model detection, or `hsv_fallback` otherwise. This model
does not replace the COCO model, so person/car detection stays available. The
separate `/experimental/perception/traffic_light/result` topic remains the
original HSV baseline; the optional model appears in the combined camera topic.

## Student edit points

- Change pedestrian dimensions/topics in `config/experimental_perception.yaml`;
  change its rule in `src/experimental_perception/pedestrian_baseline.py`.
- Change ROI/HSV/area thresholds in the same YAML; change candidate ranking and
  debug annotation in `src/experimental_perception/traffic_light_baseline.py`.
- Change camera classes/confidence/FPS in `camera_objects`; modify its detector and
  annotation in `src/experimental_perception/camera_object_baseline.py`.
- `launch/experimental_perception.launch.py` starts only isolated experimental nodes.

Suggested improvements: better LiDAR clustering, point-count features, semantic
classification, tracking/prediction and camera-LiDAR fusion; map-based light ROI,
temporal filtering, CNN/YOLO, and night/rain tests.

## Minimal test procedure

1. Start both nodes and confirm image/objects input callbacks are live with
   `ros2 topic hz` inside the Autoware container.
2. Confirm `/experimental/perception/camera/debug_image` is publishing and visible
   in RViz; look for `person`, `car`/`bus`/`truck` boxes and the signal color overlay.
3. With the Ego stopped, use the RViz panel to spawn one test walker; inspect
   LiDAR candidate markers and JSONL, then remove it before driving.
4. Observe a mapped light from the front camera in red and green; compare prediction
   with the simulator UI manually. Ground truth may be added by a separate evaluator
   using CARLA APIs, but must never be passed to either perception callback.
5. Review JSON detections and processing time in camera-object JSONL.

False positives and misses are expected and should be recorded as experiment
results, not hidden.
