#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
modules=(arbiter signal input input_map interlock rearm constraint fault sequence behavior planner)
if (($#)); then modules=("$@"); fi
for module in "${modules[@]}"; do
    name="lib_$module"
    options=(-I"$name" -Ilib_math -Ilib_signal -D"${name^^}_USED" -D"${name^^}_STANDALONE")
    case "$module" in
        input|fault) options+=(-DLIB_SIGNAL_STANDALONE lib_signal/lib_signal.c) ;;
    esac
    "${CC:-gcc}" -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror "${options[@]}" \
        "$name/$name.c" "$name/tools/test_$module.c" -lm -o "$work/$module"
    "$work/$module"
    printf '%s OK\n' "$name"
done
