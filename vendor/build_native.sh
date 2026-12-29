#!/usr/bin/env bash
# Usage: FOCAL_SYSROOTS=/path/to/sysroots ./build_native.sh all [all|libuvc|serial_reader]
# Layout: amd64/root and arm64/root, with libc-dev, libusb-dev, and amd64 libjpeg-dev.
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-$(uname -m)}" in
    all) targets=(x86_64 aarch64) ;;
    x86_64|amd64) targets=(x86_64) ;;
    aarch64|arm64) targets=(aarch64) ;;
    *) echo 'expected all, x86_64 or aarch64' >&2; exit 2 ;;
esac
component=${2:-all}
case "$component" in all|libuvc|serial_reader) ;; *) exit 2 ;; esac
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
if [[ $component != serial_reader ]]; then
    tar -xzf libuvc/source.tar.gz -C "$work"
fi

for arch in "${targets[@]}"; do
    (
    case "$arch" in
        x86_64) deb=amd64 ;;
        aarch64) deb=arm64 ;;
    esac
    tuple=$arch-linux-gnu
    cc=$tuple-gcc
    if [[ $(uname -m) == "$arch" ]]; then cc=gcc; fi
    sysroot=()
    flags=(-fstack-protector-strong -D_FORTIFY_SOURCE=2)
    ldflags=(-Wl,-z,relro -Wl,--no-undefined)
    jpeg=()
    if [[ $arch == aarch64 ]]; then jpeg=(-DCMAKE_DISABLE_FIND_PACKAGE_JpegPkg=ON); fi
    cmake_opts=()
    if [[ -n ${FOCAL_SYSROOTS:-} ]]; then
        sys=$(realpath "$FOCAL_SYSROOTS/$deb/root")
        usr="$sys/usr/lib/$tuple"
        libs="$sys/lib/$tuple"
        test -f "$usr/Scrt1.o" || { echo "missing libc-dev in $sys" >&2; exit 1; }
        export PKG_CONFIG_SYSROOT_DIR="$sys" PKG_CONFIG_LIBDIR="$usr/pkgconfig" PKG_CONFIG_PATH=''
        sysroot=(--sysroot="$sys")
        flags+=("-B$usr/" -nostdinc -isystem "$("$cc" -print-file-name=include)"
                -isystem "$sys/usr/include/$tuple" -isystem "$sys/usr/include")
        ldflags+=("-L$usr" "-L$libs" "-Wl,-rpath-link,$libs" "-Wl,-rpath-link,$usr")
        cmake_opts=(-DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR="$arch"
                    -DCMAKE_SYSROOT="$sys" -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=ONLY
                    -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=ONLY -DLibUSB_LIBRARY="$usr/libusb-1.0.so")
        if [[ $arch == x86_64 ]]; then
            jpeg=(-DJPEG_INCLUDE_DIR="$sys/usr/include" -DJPEG_LIBRARY_RELEASE="$usr/libjpeg.so")
        fi
    elif [[ $(uname -m) != "$arch" ]]; then
        echo "set FOCAL_SYSROOTS to cross-build $arch" >&2; exit 2
    fi
    dir="$work/$arch"
    mkdir -p "$dir"
    if [[ $component != serial_reader ]]; then
        cmake -S "$work/libuvc" -B "$dir/build" -DCMAKE_C_COMPILER="$cc" \
            "${cmake_opts[@]}" "${jpeg[@]}" -DCMAKE_C_FLAGS="${flags[*]}" \
            -DCMAKE_SHARED_LINKER_FLAGS="${ldflags[*]}" -DCMAKE_EXE_LINKER_FLAGS="${ldflags[*]}" \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_SKIP_RPATH=ON -DBUILD_EXAMPLE=OFF -DCMAKE_BUILD_TARGET=Shared
        cmake --build "$dir/build" -j4
        python3 ../tools/check_elf.py --arch "$arch" "$dir/build/libuvc.so"
    fi
    if [[ $component != libuvc ]]; then
        "$cc" "${sysroot[@]}" "${flags[@]}" "${ldflags[@]}" -O2 -Wall -Wextra -fPIE -pie \
            -Wl,-z,now -o "$dir/collector-serial-reader" serial_reader/serial_reader.c
        python3 ../tools/check_elf.py --arch "$arch" "$dir/collector-serial-reader"
    fi
    )
done

# Publish only after all requested artifacts passed their ABI checks.
for arch in "${targets[@]}"; do
    if [[ $component != serial_reader ]]; then
        install -Dm755 "$work/$arch/build/libuvc.so" "libuvc/lib/$arch/libuvc.so"
        if [[ $arch == x86_64 ]]; then
            install -m755 "$work/$arch/build/libuvc.so" libuvc/libuvc.so
        fi
    fi
    if [[ $component != libuvc ]]; then
        install -Dm755 "$work/$arch/collector-serial-reader" "serial_reader/bin/$arch/collector-serial-reader"
    fi
done
