#!/usr/bin/env bash
# Format project sources without traversing fetched dependencies or build products.
set -euo pipefail
cd "$(dirname "$0")"
clang=${CLANG_FORMAT:-clang-format-15}
"$clang" --version | grep -q 'version 15\.'
find src tests -type f \( -name '*.cc' -o -name '*.h' -o -name '*.proto' \) -print0 |
  xargs -0 -r "$clang" -i --style=file
cmake-format -c .cmake-format.py -i CMakeLists.txt
find src cmake -type f \( -name CMakeLists.txt -o -name '*.cmake' \) -print0 |
  xargs -0 -r cmake-format -c .cmake-format.py -i
ruff format src tests tools examples
