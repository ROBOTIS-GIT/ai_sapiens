#!/usr/bin/env bash
# Build-container dependencies for the TensorRT backend on Jetson Orin with
# L4T R39.2 (JetPack 7). The container uses the host's CUDA 13.2 driver, so only
# TensorRT and the CUDA runtime come from NVIDIA's Jetson repository.
set -euo pipefail
l4t_release=r39.2
tensorrt_version=11.4.1.31-1+cuda13.4  # The TensorRT that NVIDIA ships for this release.
cuda_version=13-2

if [ "$(dpkg --print-architecture)" != arm64 ]; then
  echo "This script installs the Jetson (arm64) TensorRT backend" >&2
  exit 1
fi

key=/usr/share/keyrings/nvidia-jetson.asc
curl -fsSL --retry 3 https://repo.download.nvidia.com/jetson/jetson-ota-public.asc -o "$key"
echo "deb [arch=arm64 signed-by=$key] https://repo.download.nvidia.com/jetson/common $l4t_release main" \
  > /etc/apt/sources.list.d/jetson-tensorrt.list
apt-get update
apt-get install -y --no-install-recommends \
  "libnvinfer11=$tensorrt_version" "libnvinfer-headers-dev=$tensorrt_version" \
  "libnvinfer-safe-headers-dev=$tensorrt_version" "libnvinfer-dev=$tensorrt_version" \
  "libnvonnxparsers11=$tensorrt_version" "libnvonnxparsers-dev=$tensorrt_version" \
  "cuda-cudart-dev-$cuda_version" "cuda-crt-$cuda_version" \
  libonnx-dev libprotobuf-dev libssl-dev
# Keep a later apt upgrade from replacing the validated TensorRT build.
apt-mark hold libnvinfer11 libnvinfer-headers-dev libnvinfer-safe-headers-dev libnvinfer-dev \
  libnvonnxparsers11 libnvonnxparsers-dev

# The CUDA packages install under /usr/local/cuda, which the loader does not search.
echo /usr/local/cuda/lib64 > /etc/ld.so.conf.d/ai-sapiens-cuda.conf
ldconfig
