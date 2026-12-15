#!/usr/bin/env bash
set -eux

REPO_DIR=$(cd "$(dirname "$0")/.." && pwd)
BUILD_DIR=$REPO_DIR/build
COVERAGE_DIR=$BUILD_DIR/coverage

export LLVM_PROFILE_FILE=$COVERAGE_DIR/%p.profraw

cd $REPO_DIR
colcon test
colcon test-result --verbose

llvm-profdata-18 merge -sparse $COVERAGE_DIR/*.profraw -o $COVERAGE_DIR/all.profdata

COVERAGE_ARGS=(
    -instr-profile=$COVERAGE_DIR/all.profdata
    "-ignore-filename-regex=/(opt|usr|test|app)/"
    $(find $BUILD_DIR -type f -executable -name "test_*" -printf "-object=%p ")
)

[[ -v GITHUB_STEP_SUMMARY ]] && {
    echo '```'
    llvm-cov-18 report "${COVERAGE_ARGS[@]}"
    echo '```'
} >> $GITHUB_STEP_SUMMARY

MIN_LINE_COVERAGE=100
LINE_COVERAGE=$(llvm-cov-18 export -summary-only "${COVERAGE_ARGS[@]}" | jq '.data[0].totals.lines.percent')

if (( ${LINE_COVERAGE%.*} < MIN_LINE_COVERAGE )); then
    echo "Line coverage ${LINE_COVERAGE}% is below ${MIN_LINE_COVERAGE}%" >&2
    exit 1
fi
