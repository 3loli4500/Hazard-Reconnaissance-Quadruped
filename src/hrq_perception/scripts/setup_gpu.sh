#!/usr/bin/env bash
# Install the GPU build of ONNX Runtime and NVIDIA cuDNN for the detector (SYS-ENV-05, D-037).
# No sudo and no rebuild: perception.launch.py uses <folder>/lib when it exists. Needs an NVIDIA
# driver and the CUDA 12 runtime libraries. The versions are pinned and checked; ONNX Runtime
# must stay the same version as the ros-jazzy-onnxruntime-vendor package.
# An existing install is never touched: move <folder>/lib away first to install again.
# Usage: ros2 run hrq_perception setup_gpu.sh [folder]   (default ~/hrq_data/onnxruntime-gpu)
set -euo pipefail

ORT_VERSION=1.24.3
ORT_URL=https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/onnxruntime-linux-x64-gpu-${ORT_VERSION}.tgz
ORT_SHA256=87c1cb812688c8f267bf2e3eba6ce6e174df97a323ba2c3c1d59a0a0f9ee140b
CUDNN_URL=https://files.pythonhosted.org/packages/b0/d4/61e0dbc4673928440c8be78293ae2eb8c485889d29e71b09cc3041934c59/nvidia_cudnn_cu12-9.29.0.40-py3-none-manylinux_2_27_x86_64.whl
CUDNN_SHA256=d9b9184290e7f9997bcd7ccaef4e992f7f736e0717755bbd6002afac611e97aa

root=${1:-${HOME:?}/hrq_data/onnxruntime-gpu}
if [ -e "$root/lib" ]; then
  echo "already installed: $root/lib (move it away to install again)"
  exit 0
fi
mkdir -p "$root/download"

fetch() {  # url, file, sha256: download unless the file is already there and correct
  if ! echo "$3  $2" | sha256sum --check --status 2>/dev/null; then
    echo "downloading $(basename "$2")"
    curl -fL --retry 5 --progress-bar -o "$2" "$1"
    echo "$3  $2" | sha256sum --check --quiet
  fi
}

fetch "$ORT_URL" "$root/download/ort-gpu.tgz" "$ORT_SHA256"
fetch "$CUDNN_URL" "$root/download/cudnn.whl" "$CUDNN_SHA256"

# Unpack into a temporary folder and move lib/ into place last, so a failed run leaves no
# half-filled lib/.
unpacked=$(mktemp -d)
trap 'rm -rf "${unpacked:?}"' EXIT
tar -xzf "$root/download/ort-gpu.tgz" -C "$unpacked" --strip-components=1
python3 -I - "$root/download/cudnn.whl" "$unpacked/lib" <<'PY'
import pathlib
import shutil
import sys
import zipfile

wheel, target = sys.argv[1], pathlib.Path(sys.argv[2])
with zipfile.ZipFile(wheel) as archive:
    for name in archive.namelist():
        base = pathlib.PurePosixPath(name).name
        if base.startswith('libcudnn') and '.so' in base:
            with archive.open(name) as source, open(target / base, 'wb') as out:
                shutil.copyfileobj(source, out)
PY
cp "$unpacked/LICENSE" "$unpacked/ThirdPartyNotices.txt" "$root/"
mv "$unpacked/lib" "$root/lib"
echo "done: $root/lib"
