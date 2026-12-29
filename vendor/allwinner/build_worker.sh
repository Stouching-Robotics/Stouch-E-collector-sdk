#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
cc=${CC:-aarch64-linux-gnu-gcc}
if [[ $(uname -m) == aarch64 ]]; then cc=${CC:-gcc}; fi
[[ $("$cc" -dumpmachine) == aarch64-* ]] || { echo 'an aarch64 compiler is required' >&2; exit 1; }
flags=()
if [[ -n ${FOCAL_SYSROOTS:-} ]]; then
    sys=$(realpath "$FOCAL_SYSROOTS/arm64/root")
    usr=$sys/usr/lib/aarch64-linux-gnu
    flags=(--sysroot="$sys" "-B$usr/" -nostdinc -isystem "$("$cc" -print-file-name=include)"
           -isystem "$sys/usr/include/aarch64-linux-gnu" -isystem "$sys/usr/include"
           "-L$usr" "-L$sys/lib/aarch64-linux-gnu")
fi
mkdir -p "$root/bin/aarch64"
"$cc" "${flags[@]}" -O2 -Wall -Wextra -fstack-protector-strong -D_FORTIFY_SOURCE=2 \
    -I"$root/native" -o "$root/bin/aarch64/collector-cedar-transcode" \
    "$root/native/collector_cedar_transcode.c" -ldl -lpthread
echo "Built $root/bin/aarch64/collector-cedar-transcode"
