#!/bin/sh
set -eu
task_root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
task_arch=${1:-aarch64}
case "$task_arch" in
  aarch64) task_cxx=${CXX:-aarch64-linux-gnu-g++} ;;
  native) task_cxx=${CXX:-c++} ;;
  *) echo 'usage: build_worker.sh [aarch64|native]' >&2; exit 2 ;;
esac
mkdir -p "$task_root/bin/$task_arch"
"$task_cxx" -std=c++17 -O2 -pthread -I"$task_root/native" \
  "$task_root/native/main.cpp" -ldl -o "$task_root/bin/$task_arch/collector-mpp-worker"
