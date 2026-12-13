#!/usr/bin/env bash

[[ "$1" = "--check" ]] \
    && FLAGS="--dry-run --Werror" \
    || FLAGS="-i"

CLANG_FORMAT=clang-format-20

cd "$(dirname "$0")/.."
$CLANG_FORMAT $FLAGS $(find src -name '*.cpp' -o -name '*.hpp' -o -name '*.cppm')
