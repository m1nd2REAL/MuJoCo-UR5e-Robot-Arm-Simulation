#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
studio="$HOME/.local/src/mujoco-studio-zh-4.2.0"
llvm="$studio/llvm/usr/lib/llvm-15"
if [[ ! -x "$llvm/bin/clang++" ]]; then
    echo "未找到双语 Studio 4.2.0 构建环境 $studio" >&2
    exit 1
fi
cmake -S studio -B build/studio -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER="$llvm/bin/clang++" \
    -DCMAKE_CXX_FLAGS="-stdlib=libc++ -nostdinc++ -isystem $llvm/include/c++/v1 -nostdlib++" \
    -DCMAKE_CXX_STANDARD_LIBRARIES="$llvm/lib/libc++.a $llvm/lib/libc++abi.a -lm -lpthread -ldl"
cmake --build build/studio --target mujoco_studio_zh -j 12
