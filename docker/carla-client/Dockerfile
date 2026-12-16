FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3 \
        python3-pip \
        python3-dev \
        libjpeg-turbo8 \
        ca-certificates && \
    rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir \
        --upgrade pip setuptools wheel && \
    python3 -m pip install --no-cache-dir \
        carla==0.9.15 \
        PyYAML==6.0.2

WORKDIR /workspace

CMD ["python3"]
