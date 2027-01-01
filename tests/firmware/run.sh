#!/usr/bin/env bash
# Builds cleaning_history.cpp for this computer, against a file system in memory, and tests it.
#   tests/firmware/run.sh [other cleaning_history.cpp]
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
firmware="$here/../../firmware"
source="${1:-$firmware/src/cleaning_history.cpp}"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT

# In one folder, because a quoted include looks beside the including file first and would find
# the real data_logger.h
cp "$here"/stubs/*.h "$here"/test_cleaning_history.cpp "$firmware"/lib/heatshrink/heatshrink_*.[ch] "$build/"
cp "$firmware"/src/{cleaning_history.h,config.h,json_fields.h,json_fields.cpp,loop_task.h} "$build/"
cp "$source" "$build/cleaning_history.cpp"
# The plain variant of the compression: the other one is written for 32-bit processors
sed -i.bak 's/^#define HEATSHRINK_32BIT 1/#define HEATSHRINK_32BIT 0/' "$build/heatshrink_config.h"
{
    echo '#include "data_logger.h"'
    sed -n '/^size_t CompressedLogReader::read(/,/^}/p' "$firmware/src/data_logger.cpp"
} > "$build/reader.cpp"

cd "$build"
flags=(-O2 -w -I. "-DCHIP_MODEL=\"host\"" -DCONFIG_IDF_TARGET_ESP32S3=1 -DENABLE_LOGGING=0
    "-fsanitize=address,undefined" -fno-sanitize-recover=undefined)
for file in heatshrink_encoder heatshrink_decoder; do
    "${CC:-cc}" "${flags[@]}" -c "$file.c" -o "$file.o"
done
for file in json_fields reader cleaning_history test_cleaning_history; do
    "${CXX:-c++}" -std=c++17 "${flags[@]}" -c "$file.cpp" -o "$file.o"
done
"${CXX:-c++}" -fsanitize=address,undefined ./*.o -o test
./test
