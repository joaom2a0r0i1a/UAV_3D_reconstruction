#!/bin/bash
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=${REPLAY_SOURCES:-$(realpath "$HERE/../../../../..")}
OUT=${REPLAY_BUILD:?the folder to build into}
STAGE=$(mktemp -d)
trap 'rm -rf "$STAGE"' EXIT

not_run() { echo "NOT RUN: $1"; exit 2; }

rm -f "$OUT/KAEP_replay" "$OUT/KRH_NBVP_replay"
cd "$STAGE" || exit 2
git apply --numstat "$HERE/seams.patch" | cut -f3 | while read -r file; do
  mkdir -p "$(dirname "$file")" && cp "$REPO/$file" "$file"
done
git apply "$HERE/seams.patch" || not_run "scripts/replay/cpp/seams.patch does not apply to today's planners, update it"
mkdir -p "$OUT/patched" && rsync -rc --delete "$STAGE/" "$OUT/patched/" || not_run "the patched copy was not written to $OUT"
{ cmake -S "$HERE" -B "$OUT/cmake" -DPATCHED="$OUT/patched" -DCMAKE_RUNTIME_OUTPUT_DIRECTORY="$OUT" -DCMAKE_LIBRARY_OUTPUT_DIRECTORY="$OUT/lib" \
  && cmake --build "$OUT/cmake" -j "$(nproc)"; } > "$OUT/build.log" 2>&1 || { grep -E "error|Error" "$OUT/build.log" | head -20; not_run "the replay build failed, see $OUT/build.log"; }
echo "replay build: $OUT, from $REPO plus seams.patch"
