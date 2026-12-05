#!/usr/bin/env bash
# The program loader's ownership table (geapp_owned.h), with ASan and UBSan.
# Builds into the repo's gitignored build/ directory.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="$here/../../../../build/geapp-owned"
mkdir -p "$out"
"${CXX:-clang++}" -std=c++17 -O1 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -I"$here" "$here/test_geapp_owned.cpp" -o "$out/test_geapp_owned"
"$out/test_geapp_owned"
