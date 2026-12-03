#!/usr/bin/env bash
# Restore the exact tested Jazzy overlay when the original /tmp install is gone.
set -euo pipefail
[ "$(uname -m)" = x86_64 ] || { echo "Bundled Nav2 overlay requires x86_64" >&2; exit 1; }
here=$(cd -- "$(dirname -- "$0")" && pwd)
bundle="$here/install-jazzy-x86_64.tar.gz"
digest=$(sha256sum "$bundle")
cache="${XDG_CACHE_HOME:-$HOME/.cache}/warehouse-final-demo"
mkdir -p "$cache"
exec 9>>"$cache/nav2.lock"
flock -w 20 9
target="$cache/nav2-${digest:0:16}"
if [ ! -f "$target/install/setup.bash" ]; then
    staging=$(mktemp -d "$cache/nav2.stage.XXXXXXXX")
    trap 'rm -rf -- "$staging"' EXIT
    tar -xzf "$bundle" -C "$staging"
    test -f "$staging/install/setup.bash"
    mv -T -- "$staging" "$target"
    trap - EXIT
fi
printf '%s\n' "$target"
