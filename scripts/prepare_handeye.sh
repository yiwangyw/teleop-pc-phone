#!/usr/bin/env bash
# Keep external source in an ignored checkout. Apply only to the tested revision.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
dest="$root/.deps/easy_handeye2"
patch="$root/ros2_ws/patches/easy_handeye2.patch"
revision=0ad1ddddbbc9a3cc7d3695ad53d04f1a5b82e598
if [[ ! -e "$dest" ]]; then
    git clone https://github.com/marcoesposito1988/easy_handeye2.git "$dest"
    git -C "$dest" checkout --detach "$revision"
fi
if [[ ! -d "$dest/.git" || "$(git -C "$dest" rev-parse HEAD)" != "$revision" ]]; then
    echo "Expected easy_handeye2 at $revision in $dest" >&2
    exit 1
fi
if git -C "$dest" diff --quiet HEAD; then
    git -C "$dest" apply --unidiff-zero "$patch"
fi
if ! git -C "$dest" diff --abbrev=7 --no-color --no-ext-diff -U0 HEAD | cmp -s - "$patch"; then
    echo "Unexpected calibration edits in $dest. Check the local diff before building." >&2
    exit 1
fi
