#!/usr/bin/env bash
# Builds and runs every unit test in test/: each is one .cpp over a pure header in include/,
# with no SDK, no DDS and no hand. test_brainco_hand_server drives a real hand and is skipped.
set -euo pipefail
cd "$(dirname "$0")/.."
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
for src in test/test_*.cpp; do
  name="$(basename "$src" .cpp)"
  [[ "$name" == test_brainco_hand_server ]] && continue
  echo "== $name"
  "${CXX:-g++}" -std=c++17 -Wall -Wextra -Werror -Iinclude "$src" -o "$out/$name"
  "$out/$name"
done
