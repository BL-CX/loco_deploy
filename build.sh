#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

backend="${1:-all}"
bash scripts/download_inference_runtime.sh "$backend"
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"

torch=OFF
onnx=OFF
cmake_args=()
if [[ "$backend" == all || "$backend" == torch ]]; then
    torch=ON
    cmake_args+=("-DTorch_DIR=$ROOT/.deps/libtorch/share/cmake/Torch")
fi
if [[ "$backend" == all || "$backend" == onnx ]]; then
    onnx=ON
    cmake_args+=("-DONNXRUNTIME_ROOT=$ROOT/.deps/onnxruntime")
fi
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    "${cmake_args[@]}" -DPOLICY_RUNTIME_WITH_TORCH="$torch" -DPOLICY_RUNTIME_WITH_ONNX="$onnx"
