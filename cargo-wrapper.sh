#!/usr/bin/env zsh

# Maintenance commands do not need local build setup or a release profile.
# Inspect a function-local copy so Cargo receives the original argument list.
maintenance_command() {
    while (( $# )); do
        case "$1" in
            +*|-v|-vv|-q|--verbose|--quiet|--offline|--locked|--frozen|--color=*|--config=*) shift ;;
            --color|--config) (( $# >= 2 )) || return 1; shift 2 ;;
            fmt|metadata|tree|locate-project|version|help|--list|--version|-V|--help|-h) return 0 ;;
            *) return 1 ;;
        esac
    done
    return 0
}

if maintenance_command "$@"; then
    exec cargo "$@"
fi

if [[ -f "./env.sh" ]]; then
    source ./env.sh || exit $?
fi

NEW_ARGS=()
RUN_BUILD=1
PROFILE_SPECIFIED=0

# Leave the separator and child arguments untouched.
while (( $# )) && [[ $1 != -- ]]; do
    arg=$1
    shift
    case "$arg" in
        "--no-r2r"|"--no-ros2")
            NEW_ARGS+=(--no-default-features --features no-r2r)
            RUN_BUILD=0
            ;;
        --release|-r|--profile|--profile=*)
            PROFILE_SPECIFIED=1
            NEW_ARGS+=("$arg")
            ;;
        *)
            NEW_ARGS+=("$arg")
            ;;
    esac
done

if [[ $PROFILE_SPECIFIED -eq 0 ]]; then
    NEW_ARGS+=(--release)
fi

NEW_ARGS+=("$@")

if [[ $RUN_BUILD -eq 1 && -f ./build.sh ]]; then
    zsh ./build.sh >&2 || {
        code=$?
        print -u2 -- "build.sh failed (exit $code)"
        exit "$code"
    }
fi

exec cargo "${NEW_ARGS[@]}"
