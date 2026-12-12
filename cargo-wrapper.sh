#!/usr/bin/env zsh

RED=$(print -P "%F{red}")
GREEN=$(print -P "%F{green}")
YELLOW=$(print -P "%F{yellow}")
BLUE=$(print -P "%F{blue}")
RESET=$(print -P "%f")

if [[ "$LC_CTYPE" == *UTF-8* ]]; then
    EMOJI_INFO="ℹ️"
    EMOJI_WARN="⚠️"
    EMOJI_OK="✅ "
else
    EMOJI_INFO="[i]"
    EMOJI_WARN="[!]"
    EMOJI_OK="[ok]"
fi

if [[ -f "./env.sh" ]]; then
    echo "${BLUE}${EMOJI_INFO} Sourcing env.sh...${RESET}" >&2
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
            echo "${YELLOW}${EMOJI_WARN} Replacing $arg with '--no-default-features --features no-r2r'${RESET}" >&2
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
        echo "${RED}${EMOJI_WARN} build.sh failed (exit $code)${RESET}" >&2
        exit "$code"
    }
    echo "${GREEN}${EMOJI_OK} build.sh finished successfully${RESET}" >&2
fi

exec cargo "${NEW_ARGS[@]}"
