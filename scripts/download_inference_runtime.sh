#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
backend="${1:-all}"
case "$backend" in
    all|torch|onnx) ;;
    none) exit 0 ;;
    *) echo "Usage: $0 [all|torch|onnx|none]" >&2; exit 1 ;;
esac
[[ "$(uname -s)" == Linux ]] || { echo "This script supports Linux SDKs only." >&2; exit 1; }
case "$(uname -m)" in
    x86_64) arch=x64 ;;
    aarch64|arm64) arch=aarch64 ;;
    *) echo "Unsupported CPU architecture." >&2; exit 1 ;;
esac
mkdir -p "$ROOT/.deps"
touch "$ROOT/.deps/COLCON_IGNORE"
mkdir -p "$ROOT/.deps/downloads"

# Stage extraction beside the destination; never overwrite an existing SDK.
fetch() (
    url="$1"; target="$2"; format="$3"; header="$4"; library="$5"
    if [[ -e "$target" ]]; then
        echo "Incomplete SDK at $target; choose another root or remove it manually." >&2
        exit 1
    fi
    mkdir -p "$(dirname -- "$target")"
    temp="$(mktemp -d "$(dirname -- "$target")/.sdk.XXXXXX")"
    trap 'rm -rf -- "$temp"' EXIT
    key="$(printf '%s' "$url" | sha256sum)"
    archive="$ROOT/.deps/downloads/${key%% *}.$format"
    if [[ ! -f "$archive" ]]; then
        echo "Download: $url"
        if ! curl -fL --retry 3 --connect-timeout 15 --max-time 900 -o "$archive.part" "$url"; then
            echo "Download failed: $url" >&2
            exit 1
        fi
        mv -- "$archive.part" "$archive" || exit 1
    else
        echo "Cached download: $url"
    fi
    mkdir "$temp/unpack"
    if [[ "$format" == zip ]]; then
        unzip -q "$archive" -d "$temp/unpack" || { rm -f -- "$archive"; exit 1; }
        payload="$temp/unpack/libtorch"
    elif [[ "$format" == nupkg ]]; then
        # Microsoft's official NuGet package also contains the C/C++ SDK.
        rid="$arch"
        [[ "$rid" == aarch64 ]] && rid=arm64
        unzip -q "$archive" 'build/native/include/*' "runtimes/linux-$rid/native/*" \
            LICENSE ThirdPartyNotices.txt \
            -d "$temp/unpack" || { rm -f -- "$archive"; exit 1; }
        payload="$temp/sdk"
        mkdir -p "$payload/lib" || exit 1
        cp -a "$temp/unpack/build/native/include" "$payload/include" || exit 1
        cp -a "$temp/unpack/runtimes/linux-$rid/native/." "$payload/lib/" || exit 1
        cp -a "$temp/unpack/LICENSE" "$temp/unpack/ThirdPartyNotices.txt" "$payload/" || exit 1
        # The ELF SONAME is used when the executable loads the library.
        soname="$(readelf -d "$payload/lib/$library" | sed -n 's/.*(SONAME).*\[\(.*\)\].*/\1/p')"
        if [[ -n "$soname" && "$soname" != "$library" ]]; then
            ln -s "$library" "$payload/lib/$soname" || exit 1
        fi
    else
        tar -xzf "$archive" -C "$temp/unpack" --strip-components=1 || {
            rm -f -- "$archive"; exit 1;
        }
        payload="$temp/unpack"
    fi
    [[ -f "$payload/$header" && -f "$payload/lib/$library" ]] || {
        echo "Downloaded SDK is incomplete: $url" >&2; exit 1;
    }
    mv -- "$payload" "$target"
)

if [[ "$backend" == all || "$backend" == torch ]]; then
    torch_root="${TORCH_ROOT:-$ROOT/.deps/libtorch}"
    if [[ ! -f "$torch_root/share/cmake/Torch/TorchConfig.cmake" || ! -f "$torch_root/lib/libtorch.so" ]]; then
        if [[ "$arch" != x64 && -z "${TORCH_URL:-}" ]]; then
            echo "For ARM/Jetson, supply TORCH_ROOT or TORCH_URL, or build with 'onnx'." >&2
            exit 1
        fi
        version="${TORCH_VERSION:-2.5.0}"
        url="${TORCH_URL:-https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-${version}%2Bcpu.zip}"
        fetch "$url" "$torch_root" zip share/cmake/Torch/TorchConfig.cmake libtorch.so
    fi
    echo "LibTorch: $torch_root"
fi
if [[ "$backend" == all || "$backend" == onnx ]]; then
    onnx_root="${ONNXRUNTIME_ROOT:-$ROOT/.deps/onnxruntime}"
    if [[ ! -f "$onnx_root/include/onnxruntime_cxx_api.h" || ! -f "$onnx_root/lib/libonnxruntime.so" ]]; then
        version="${ONNXRUNTIME_VERSION:-1.22.0}"
        url="${ONNXRUNTIME_URL:-https://github.com/microsoft/onnxruntime/releases/download/v${version}/onnxruntime-linux-${arch}-${version}.tgz}"
        if ! fetch "$url" "$onnx_root" tgz include/onnxruntime_cxx_api.h libonnxruntime.so; then
            # A user-provided URL may point to another version or SDK layout.
            [[ -z "${ONNXRUNTIME_URL:-}" ]] || exit 1
            echo "GitHub download unavailable; trying Microsoft's NuGet package."
            url="https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${version}/microsoft.ml.onnxruntime.${version}.nupkg"
            fetch "$url" "$onnx_root" nupkg include/onnxruntime_cxx_api.h libonnxruntime.so
        fi
    fi
    echo "ONNX Runtime: $onnx_root"
fi
