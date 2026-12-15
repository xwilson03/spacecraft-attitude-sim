#!/usr/bin/env bash
set -eux

REPO_DIR=$(cd "$(dirname "$0")/.." && pwd)
BUILD_DIR=$REPO_DIR/build
INSTALL_DIR=$REPO_DIR/install

if [[ -d $BUILD_DIR || -d $INSTALL_DIR ]]; then
    echo "Remove build/ and install/ first." >&2
    exit 1
fi

SANITIZERS=address,undefined,float-divide-by-zero,float-cast-overflow,local-bounds,integer
COMMON_FLAGS=(
    "-fsanitize=$SANITIZERS"
    "-fprofile-instr-generate"
)

export CXXFLAGS="-g ${COMMON_FLAGS[@]} -fno-sanitize-recover=all -fno-omit-frame-pointer -fcoverage-mapping"
export LDFLAGS="${COMMON_FLAGS[@]}"
export COLCON_DEFAULTS_FILE=$REPO_DIR/colcon_defaults.yaml

cd $REPO_DIR
colcon build
