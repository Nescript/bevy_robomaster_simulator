#!/bin/sh
# Offline integration check using a disposable crate with no external dependencies.
set -eu
root=$(CDPATH= cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"
export CARGO_TARGET_DIR="$tmp/target"
export CARGO_NET_OFFLINE=true
wrapper="$root/cargo-wrapper.sh"
cargo init --quiet --bin --name wrapper_check --vcs none .
echo 'echo invoked >> calls' > build.sh

"$wrapper" fmt --check
"$wrapper" metadata --no-deps --format-version 1 > metadata.json
grep -q '"wrapper_check"' metadata.json
test ! -e calls

"$wrapper" build --profile dev --message-format=json > cold.json
"$wrapper" build --profile dev --message-format=json > warm.json
grep -q '"fresh":false' cold.json
grep -q '"fresh":true' warm.json
test "$(wc -l < calls)" -eq 2
printf "\n// force a source change\n" >> src/main.rs
"$wrapper" build --profile dev --message-format=json > changed.json
grep -q '"fresh":false' changed.json
"$wrapper" build --message-format=json > release.json
test -x "$CARGO_TARGET_DIR/release/wrapper_check"
test -x "$CARGO_TARGET_DIR/debug/wrapper_check"
