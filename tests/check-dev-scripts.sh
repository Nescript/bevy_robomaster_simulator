#!/bin/sh
set -eu

root=$(CDPATH= cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"
export PATH="$tmp:$PATH"

cat > cargo <<'STUB'
#!/bin/sh
printf '%s\n' "$@" > cargo.args
exit "${CARGO_STATUS:-0}"
STUB
chmod +x cargo
cat > build.sh <<'STUB'
echo build >> calls
exit "${BUILD_STATUS:-0}"
STUB

check_args() {
    printf '%s\n' "$@" > expected
    diff -u expected cargo.args
}

wrapper="$root/cargo-wrapper.sh"
"$wrapper" run -- 'two words' --no-ros2 --profile=test
check_args run --release -- 'two words' --no-ros2 --profile=test
test "$(cat calls)" = build

"$wrapper" build --no-ros2 --profile dev
check_args build --no-default-features --features no-r2r --profile dev
test "$(cat calls)" = build

rm cargo.args
result=0
BUILD_STATUS=7 "$wrapper" build 2>error || result=$?
test "$result" = 7
test ! -e cargo.args
grep -q 'build.sh failed' error

rm build.sh
"$wrapper" build -r
check_args build -r
"$wrapper" build --profile=dev
check_args build --profile=dev

CARGO_STATUS=1 "$root/.githooks/pre-commit" 2>error && exit 1
grep -q 'cargo fmt' error
"$root/.githooks/pre-commit"
check_args fmt -- --check
