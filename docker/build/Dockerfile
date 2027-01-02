# syntax=docker/dockerfile:1.7

ARG BASE_IMAGE=ubuntu:22.04
ARG BAZEL_VERSION=8.8.1
ARG BAZEL_DOWNLOAD_BASE=https://releases.bazel.build

FROM --platform=$TARGETPLATFORM ${BASE_IMAGE} AS runtime-base

ARG GEOLOC=cn
ARG TEST_UID=1000
ARG TEST_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

COPY docker/build/rcfiles/sources.list.* /opt/wheelos/rcfiles/
RUN set -eux && \
    arch="$(dpkg --print-architecture)" && \
    case "${GEOLOC}:${arch}" in \
      cn:amd64) cp /opt/wheelos/rcfiles/sources.list.cn.x86_64.ubuntu.22.04 /etc/apt/sources.list ;; \
      cn:arm64) cp /opt/wheelos/rcfiles/sources.list.cn.aarch64.ubuntu.22.04 /etc/apt/sources.list ;; \
      us:amd64) cp /opt/wheelos/rcfiles/sources.list.us.x86_64.ubuntu.22.04 /etc/apt/sources.list ;; \
      us:arm64) cp /opt/wheelos/rcfiles/sources.list.us.aarch64.ubuntu.22.04 /etc/apt/sources.list ;; \
      *) echo "Unsupported GEOLOC/arch: ${GEOLOC}/${arch}" >&2; exit 1 ;; \
    esac && \
    rm -rf /opt/wheelos/rcfiles && \
    if [ ! -s /etc/ssl/certs/ca-certificates.crt ]; then \
      sed -i 's|https://|http://|g' /etc/apt/sources.list && \
      apt-get update && \
      apt-get install -y --no-install-recommends ca-certificates && \
      sed -i 's|http://|https://|g' /etc/apt/sources.list; \
    fi && \
    apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg2 python3 python3-pip python3-venv unzip \
      libatomic1 libgomp1 libpcap0.8 libssl3 libstdc++6 libtinfo6 zlib1g && \
    rm -rf /var/lib/apt/lists/* && \
    groupadd --gid "${TEST_GID}" builder && \
    useradd --uid "${TEST_UID}" --gid "${TEST_GID}" --create-home --shell /bin/bash builder

ENV HOME=/home/builder
USER builder
WORKDIR /workspace

FROM runtime-base AS runtime
USER root
COPY --chmod=0755 docker/entrypoint.sh /usr/local/bin/wheelos-entrypoint
ENTRYPOINT ["/bin/bash", "/usr/local/bin/wheelos-entrypoint"]
CMD ["sleep", "infinity"]

FROM runtime-base AS build-base
USER root
ARG BAZEL_VERSION
ARG BAZEL_DOWNLOAD_BASE
ARG TARGETARCH
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build patchelf pkg-config python3-dev zip \
      libpcap-dev libssl-dev zlib1g-dev && \
    rm -rf /var/lib/apt/lists/*
RUN case "${TARGETARCH}" in arm64) arch=arm64 ;; *) arch=x86_64 ;; esac && \
    ( curl -4 -fsSL --retry 2 --connect-timeout 20 --max-time 300 \
        "${BAZEL_DOWNLOAD_BASE}/${BAZEL_VERSION}/release/bazel-${BAZEL_VERSION}-linux-${arch}" \
        -o /usr/local/bin/bazel || \
      curl -4 -fsSL --retry 2 --connect-timeout 20 --max-time 300 \
        "https://github.com/bazelbuild/bazel/releases/download/${BAZEL_VERSION}/bazel-${BAZEL_VERSION}-linux-${arch}" \
        -o /usr/local/bin/bazel ) && \
    chmod +x /usr/local/bin/bazel
COPY --chmod=0755 docker/entrypoint.sh /usr/local/bin/wheelos-entrypoint
ENTRYPOINT ["/bin/bash", "/usr/local/bin/wheelos-entrypoint"]
CMD ["sleep", "infinity"]

FROM build-base AS dev-cpu

FROM build-base AS test-cpu
ARG TARGETARCH
RUN apt-get update && apt-get install -y --no-install-recommends \
      clang-format-14 git shellcheck valgrind && \
    rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir \
      black==24.4.2 flake8==7.0.0 isort==5.13.2
RUN case "${TARGETARCH}" in \
      amd64) sha=28285fe7e39ed23dc1a3a525dfcdccbc96c0034ff1d4277905d2672a71b38f13 ;; \
      arm64) sha=c22a44eee37b8927167ee6ee67573303f4e31171e7ec3a8ea021a6a660040437 ;; \
      *) echo "Unsupported Buildifier architecture: ${TARGETARCH}" >&2; exit 1 ;; \
    esac && \
    curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 \
      "https://github.com/bazel-contrib/buildtools/releases/download/v7.1.2/buildifier-linux-${TARGETARCH}" \
      -o /usr/local/bin/buildifier && \
    echo "${sha}  /usr/local/bin/buildifier" | sha256sum -c - && \
    chmod +x /usr/local/bin/buildifier
ENV CLANG_FORMAT_CMD=clang-format-14

FROM build-base AS dev-hw-media
RUN apt-get update && apt-get install -y --no-install-recommends \
      ffmpeg libavcodec-dev libavformat-dev libavutil-dev libswscale-dev \
      gstreamer1.0-tools gstreamer1.0-plugins-base \
      gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev && \
    rm -rf /var/lib/apt/lists/*

FROM dev-hw-media AS dev-algo-gpu
ARG LIBTORCH_VERSION=2.10.0
ARG LIBTORCH_CUDA_TAG=cu128
ARG LIBTORCH_SHA256=429aa9fead3cf3d557e7c310442a1fae3879cdc14a469ff452043b39b61666a9
ENV PATH="/usr/local/cuda/bin:${PATH}" \
    CUDNN_INSTALL_PATH="/usr" \
    IPOPT_INCLUDE_DIR="/usr/include"
RUN apt-get update && apt-get install -y --no-install-recommends \
      coinor-libipopt-dev liblapack-dev libopenblas-dev \
      libnvinfer10="10.9.0.34-1+cuda12.8" \
      libnvinfer-plugin10="10.9.0.34-1+cuda12.8" \
      libnvinfer-vc-plugin10="10.9.0.34-1+cuda12.8" \
      libnvinfer-dev="10.9.0.34-1+cuda12.8" \
      libnvinfer-headers-dev="10.9.0.34-1+cuda12.8" \
      libnvinfer-headers-plugin-dev="10.9.0.34-1+cuda12.8" \
      libnvinfer-plugin-dev="10.9.0.34-1+cuda12.8" \
      libnvonnxparsers10="10.9.0.34-1+cuda12.8" \
      libnvonnxparsers-dev="10.9.0.34-1+cuda12.8" \
      python3-libnvinfer="10.9.0.34-1+cuda12.8" && \
    rm -f /usr/lib/x86_64-linux-gnu/libnvinfer_static.a && \
    rm -rf /var/lib/apt/lists/*
RUN set -eux && \
    pkg="libtorch-shared-with-deps-${LIBTORCH_VERSION}+${LIBTORCH_CUDA_TAG}.zip" && \
    curl -fsSL --retry 3 --connect-timeout 20 --max-time 600 \
      "https://download.pytorch.org/libtorch/${LIBTORCH_CUDA_TAG}/${pkg}" \
      -o "/tmp/${pkg}" && \
    echo "${LIBTORCH_SHA256}  /tmp/${pkg}" | sha256sum -c - && \
    unzip -q "/tmp/${pkg}" -d /usr/local && \
    rm -f "/tmp/${pkg}" && \
    echo "/usr/local/libtorch/lib" > /etc/ld.so.conf.d/libtorch.conf && \
    ldconfig

FROM dev-hw-media AS dev-orin-jp621
ARG LOCAL_HTTP_ADDR=""
ARG ORIN_TORCH_WHL="torch-2.6.0a0+git1eba9b3-cp310-cp310-linux_aarch64.whl"
ARG ORIN_TORCH_SHA256="828ffcf5b4185eef382b0f1e9bd479201c4cae1bb16abd84f45195cdb4eed205"
ENV PATH="/usr/local/cuda/bin:${PATH}" \
    CUDNN_INSTALL_PATH="/usr"
COPY docker/build/rcfiles/nvidia-jetson-common-r36.4-main.list \
     /etc/apt/sources.list.d/nvidia-jetson-common-r36.4-main.list
RUN set -eux && \
    curl -fsSL https://repo.download.nvidia.com/jetson/jetson-ota-public.asc \
      -o /etc/apt/trusted.gpg.d/jetson-ota-public.asc && \
    chmod +r /etc/apt/trusted.gpg.d/jetson-ota-public.asc && \
    apt-get update && apt-get install -y --no-install-recommends \
      libcudnn9 libcudnn9-dev liblapack-dev libomp-dev libopenblas-dev libffi-dev && \
    rm -rf /var/lib/apt/lists/*
RUN set -eux && \
    test -n "${LOCAL_HTTP_ADDR}" || { echo "LOCAL_HTTP_ADDR is required for Orin LibTorch wheel" >&2; exit 1; } && \
    curl -fsSL --retry 3 --connect-timeout 20 --max-time 600 \
      "${LOCAL_HTTP_ADDR}/${ORIN_TORCH_WHL}" \
      -o "/tmp/${ORIN_TORCH_WHL}" && \
    echo "${ORIN_TORCH_SHA256}  /tmp/${ORIN_TORCH_WHL}" | sha256sum -c - && \
    python3 -m pip install --no-cache-dir "/tmp/${ORIN_TORCH_WHL}" && \
    rm -f "/tmp/${ORIN_TORCH_WHL}" && \
    site="$(python3 -c 'import os, torch; print(os.path.dirname(torch.__file__))')" && \
    mkdir -p /usr/local/libtorch && \
    cp -r "${site}/include" "${site}/lib" /usr/local/libtorch/ && \
    echo "/usr/local/libtorch/lib" > /etc/ld.so.conf.d/libtorch.conf && \
    ldconfig
