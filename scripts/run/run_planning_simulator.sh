#!/usr/bin/env bash

set -e

PROJECT="$HOME/self_driving_car"
IMAGE="ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy-1.9.0"
MAP_DIR="$HOME/autoware_data/maps/sample-map-planning"

if [ ! -f "$MAP_DIR/lanelet2_map.osm" ]; then
    echo "ERROR: lanelet2_map.osm not found"
    exit 1
fi

if [ ! -f "$MAP_DIR/pointcloud_map.pcd" ]; then
    echo "ERROR: pointcloud_map.pcd not found"
    exit 1
fi

if [ -z "$DISPLAY" ]; then
    echo "ERROR: DISPLAY is empty"
    exit 1
fi

echo "=========================================="
echo " Autoware Planning Simulator"
echo "=========================================="
echo "Map: $MAP_DIR"
echo "Display: $DISPLAY"
echo

xhost +SI:localuser:"$USER" >/dev/null

cleanup()
{
    echo
    echo "Stopping Planning Simulator..."
    xhost -SI:localuser:"$USER" >/dev/null 2>&1 || true
}

trap cleanup EXIT INT TERM

docker run --rm -it \
    --gpus all \
    --cap-add=NET_ADMIN \
    --network host \
    --name autoware_planning_simulator \
    -e DISPLAY="$DISPLAY" \
    -e QT_X11_NO_MITSHM=1 \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$MAP_DIR:/home/aw/autoware_map:ro" \
    "$IMAGE" \
    bash -lc '

        source /opt/autoware/setup.bash

        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

        mkdir -p /tmp/runtime-aw
        chmod 700 /tmp/runtime-aw
        export XDG_RUNTIME_DIR=/tmp/runtime-aw

        echo
        echo "===== AUTOWARE ====="
        echo "ROS_DISTRO=$ROS_DISTRO"
        echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"

        echo
        echo "===== MAP ====="
        ls -lh /home/aw/autoware_map

        echo
        echo "===== GPU ====="
        nvidia-smi \
            --query-gpu=name,driver_version,memory.total \
            --format=csv,noheader

        echo
        echo "===== START PLANNING SIMULATOR ====="

        ros2 launch autoware_launch \
            planning_simulator.launch.xml \
            map_path:=/home/aw/autoware_map \
            vehicle_model:=sample_vehicle \
            sensor_model:=sample_sensor_kit \
            planning_setting:=rule_based \
            rviz:=true
    '
