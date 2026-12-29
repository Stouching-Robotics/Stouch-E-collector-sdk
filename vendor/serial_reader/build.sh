#!/bin/sh
set -eu
exec "$(dirname "$0")/../build_native.sh" "${1:-$(uname -m)}" serial_reader
