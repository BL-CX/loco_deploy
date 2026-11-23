#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
backend="${1:-all}"
case "$backend" in
    all|torch|onnx) ;;
    none) exit 0 ;;
    *) echo "Unknown backend: $backend" >&2; exit 1 ;;
esac
mkdir -p "$ROOT/.deps"
cd "$ROOT/.deps"
touch COLCON_IGNORE

if [[ "$backend" == all || "$backend" == torch ]]; then
    if [[ ! -d libtorch ]]; then
        curl -fL 'https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-2.5.0%2Bcpu.zip' -o libtorch.zip
        unzip -q libtorch.zip
    fi
fi
if [[ "$backend" == all || "$backend" == onnx ]]; then
    if [[ ! -d onnxruntime ]]; then
        curl -fL 'https://repo.huaweicloud.com/artifactory/api/nuget/v3/nuget-remote/microsoft.ml.onnxruntime/1.22.0/microsoft.ml.onnxruntime.1.22.0.nupkg' -o onnxruntime.nupkg
        mkdir -p onnxruntime/include onnxruntime/lib
        unzip -jq onnxruntime.nupkg 'build/native/include/*' -d onnxruntime/include
        unzip -jq onnxruntime.nupkg 'runtimes/linux-x64/native/*' -d onnxruntime/lib
        unzip -jq onnxruntime.nupkg LICENSE ThirdPartyNotices.txt -d onnxruntime
        ln -s libonnxruntime.so onnxruntime/lib/libonnxruntime.so.1
    fi
fi
