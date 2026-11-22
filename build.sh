#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

backend="${1:-all}"
case "$backend" in
    -h|--help)
        echo "Usage: ./build.sh [all|torch|onnx|none] [colcon options]"
        echo "Environment: ROS_DISTRO, JOBS=2, BUILD_TYPE=Release, TORCH_ROOT, ONNXRUNTIME_ROOT"
        echo "Downloads: TORCH_VERSION, ONNXRUNTIME_VERSION, TORCH_URL, ONNXRUNTIME_URL"
        echo "Existing SDK roots are reused; archives are cached in .deps/downloads."
        exit 0 ;;
    all|torch|onnx|none) ;;
    *) echo "Unknown backend: $backend (use --help)" >&2; exit 1 ;;
esac
if (($#)); then shift; fi
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
set -u

export TORCH_ROOT="${TORCH_ROOT:-$ROOT/.deps/libtorch}"
export ONNXRUNTIME_ROOT="${ONNXRUNTIME_ROOT:-$ROOT/.deps/onnxruntime}"
bash "$ROOT/scripts/download_inference_runtime.sh" "$backend"

torch=OFF; onnx=OFF
cmake_args=(--no-warn-unused-cli -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Release}")
if [[ "$backend" == all || "$backend" == torch ]]; then
    torch=ON
    cmake_args+=("-DTorch_DIR=$TORCH_ROOT/share/cmake/Torch")
fi
if [[ "$backend" == all || "$backend" == onnx ]]; then
    onnx=ON
    cmake_args+=("-DONNXRUNTIME_ROOT=$ONNXRUNTIME_ROOT"
        "-DONNXRUNTIME_INCLUDE_DIR=$ONNXRUNTIME_ROOT/include"
        "-DONNXRUNTIME_LIBRARY=$ONNXRUNTIME_ROOT/lib/libonnxruntime.so")
fi
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
export MAKEFLAGS="-j${JOBS:-2}"
exec colcon build --symlink-install --executor sequential "$@" --cmake-args \
    "${cmake_args[@]}" -DPOLICY_RUNTIME_WITH_TORCH="$torch" -DPOLICY_RUNTIME_WITH_ONNX="$onnx"
