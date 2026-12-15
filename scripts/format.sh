#!/usr/bin/env bash

[[ "$1" = "--check" ]] \
    && FLAGS="--dry-run --Werror" \
    || FLAGS="-i"

cd "$(dirname "$0")/.."
clang-format-20 $FLAGS $(find src -name '*.cpp' -o -name '*.hpp' -o -name '*.cppm')
