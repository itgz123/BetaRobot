#!/usr/bin/env bash
set -euo pipefail

cd "${1:-$(dirname "$0")/../..}" || {
    echo "ERROR: Cannot find the repository root" >&2
    exit 1
}

if ! command -v clang-format &>/dev/null; then
    echo "ERROR: clang-format not found. Install LLVM/clang-format first." >&2
    exit 1
fi

# -z / -0 让含空格、含非 ASCII 的路径也能正确分隔；xargs 在任一文件失败时以 123 退出
git ls-files -z '*.c' '*.h' ':(exclude)cubemx/*' | xargs -0 clang-format -i --

echo "format-code: done"
