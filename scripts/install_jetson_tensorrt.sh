#!/usr/bin/env bash
# Build-container dependencies for Jetson Orin NX (L4T R36.3, JetPack 6.0).
set -euo pipefail
key=/usr/share/keyrings/nvidia-jetson.asc
curl -fsSL --retry 3 https://repo.download.nvidia.com/jetson/jetson-ota-public.asc -o "$key"
for repo in common t234; do
  echo "deb [arch=arm64 signed-by=$key] https://repo.download.nvidia.com/jetson/$repo r36.3 main"
done > /etc/apt/sources.list.d/jetson-tensorrt.list
apt-get update
apt-get install -y --no-install-recommends libnvinfer-plugin8 libnvonnxparsers8 libnvinfer-headers-dev \
  cuda-cudart-dev-12-2 cuda-crt-12-2 cuda-nvrtc-12-2 libcudla-12-2 \
  libonnx-dev libprotobuf-dev libssl-dev

# The parser headers and DLA compiler are shipped with packages whose install
# dependencies include the static SDK or the host BSP. Extract their payloads
# in the container without installing a Jetson board-support package.
tmp_dir="$(mktemp -d)"
trap 'rm -rf "$tmp_dir"' EXIT
cd "$tmp_dir"
apt-get download libnvonnxparsers-dev nvidia-l4t-dla-compiler
for package in ./*.deb; do
  dpkg-deb -x "$package" /
done
echo /usr/lib/aarch64-linux-gnu/nvidia > /etc/ld.so.conf.d/jetson-tensorrt.conf
ldconfig
