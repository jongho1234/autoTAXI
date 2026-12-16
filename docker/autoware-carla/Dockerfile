FROM ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy-1.9.0

USER root

# RViz uses Qt/fontconfig for the integrated Korean Pull Over and Dijkstra UI.
# Keep Korean glyphs in the image so every newly created Autoware container
# has the same fallback fonts (installing into a running container is transient).
RUN apt-get update \
    && apt-get install -y --no-install-recommends fontconfig fonts-noto-cjk \
    && fc-cache -f \
    && rm -rf /var/lib/apt/lists/*

# CARLA 0.9.15 Python 3.12 API
COPY requirements-carla.txt /tmp/requirements-carla.txt

RUN python3 -m pip install \
    --no-cache-dir \
    --break-system-packages \
    --require-hashes \
    -r /tmp/requirements-carla.txt \
    && rm -f /tmp/requirements-carla.txt

# CARLA world readiness + bounded ego spawn patch
COPY patches/patch_carla_interface.py /tmp/patch_carla_interface.py

RUN python3 /tmp/patch_carla_interface.py \
    && rm -f /tmp/patch_carla_interface.py

# Autoware 원본 entrypoint가 aw 사용자 전환을 담당
USER root
