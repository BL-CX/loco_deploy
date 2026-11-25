#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
backend="${1:-all}"
case "$backend" in
    all|torch|onnx) ;;
    none) exit 0 ;;
    *) echo "Unknown backend: $backend" >&2; exit 1 ;;
esac
arch="$(uname -m)"
case "$arch" in
    x86_64) runtime_id=linux-x64 ;;
    aarch64) runtime_id=linux-arm64 ;;
    *) echo "Unsupported ONNX architecture: $arch" >&2; exit 1 ;;
esac

mkdir -p "$ROOT/.deps"
cd "$ROOT/.deps"
touch COLCON_IGNORE

if [[ "$backend" == all || "$backend" == torch ]]; then
    if [[ ! -d libtorch ]]; then
        if [[ "$runtime_id" == linux-x64 ]]; then
            curl -fL 'https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-2.5.0%2Bcpu.zip' -o libtorch.zip
            unzip -q libtorch.zip
        elif [[ "$runtime_id" == linux-arm64 ]] && { [[ -f /etc/nv_tegra_release ]] || uname -r | grep -qi tegra; }; then
            # Jetson: select the NVIDIA wheel by L4T version.
            l4t_version="$(dpkg-query -W -f='${Version}' nvidia-l4t-core 2>/dev/null || true)"
            case "$l4t_version" in
                36.4.*) wheel_url='https://developer.download.nvidia.com/compute/redist/jp/v61/pytorch/torch-2.5.0a0+872d972e41.nv24.08.17622132-cp310-cp310-linux_aarch64.whl' ;;
                36.3.*) wheel_url='https://developer.download.nvidia.com/compute/redist/jp/v60/pytorch/torch-2.4.0a0+07cecf4168.nv24.05.14710581-cp310-cp310-linux_aarch64.whl' ;;
                35.4.*) wheel_url='https://developer.download.nvidia.com/compute/redist/jp/v512/pytorch/torch-2.1.0a0+41361538.nv23.06-cp38-cp38-linux_aarch64.whl' ;;
                *) echo "Unsupported L4T version: $l4t_version" >&2; exit 1 ;;
            esac
            # Extract the C++ SDK without installing the Python package.
            # CUDA/cuDNN and other NVIDIA library dependencies must be available.
            curl -fL "$wheel_url" -o torch_jetson.whl
            unzip -qo torch_jetson.whl -d torch_jetson
            ln -s torch_jetson/torch libtorch
        else
            echo "PyTorch only supports x86_64 and NVIDIA Jetson." >&2
            exit 1
        fi
    fi
fi
if [[ "$backend" == all || "$backend" == onnx ]]; then
    if [[ ! -d onnxruntime ]]; then
        curl -fL 'https://repo.huaweicloud.com/artifactory/api/nuget/v3/nuget-remote/microsoft.ml.onnxruntime/1.22.0/microsoft.ml.onnxruntime.1.22.0.nupkg' -o onnxruntime.nupkg
        mkdir -p onnxruntime/include onnxruntime/lib
        unzip -jq onnxruntime.nupkg 'build/native/include/*' -d onnxruntime/include
        unzip -jq onnxruntime.nupkg "runtimes/$runtime_id/native/*" -d onnxruntime/lib
        unzip -jq onnxruntime.nupkg LICENSE ThirdPartyNotices.txt -d onnxruntime
        ln -s libonnxruntime.so onnxruntime/lib/libonnxruntime.so.1
    fi
fi
