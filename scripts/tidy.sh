#!/usr/bin/env bash
set -eux

REPO_DIR=$(cd "$(dirname "$0")/.." && pwd)
CLANG_TIDY=clang-tidy-18

for PKG in adcs_control adcs_sim adcs_viz; do
    pushd $REPO_DIR/build/$PKG
    find "$REPO_DIR/src/$PKG" -name '*.cpp' -o -name '*.cppm' | xargs -P "$(nproc)" -n 1 $CLANG_TIDY -p . || FAILED=
    popd
done

[[ ! -v FAILED ]] || exit -1
