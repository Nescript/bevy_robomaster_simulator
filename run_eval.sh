#!/usr/bin/env bash
set -euo pipefail

SCENARIO="${1:-baseline_static}"
DURATION="${2:-20}"
WARMUP="${3:-3}"
EXTRA_ARGS="${4:-}"

SIM_DIR="/home/nesc/track_ws/daedalus_sim"
AUTO_SHM=0
if [ -n "${TALOS_SHM_DIR:-}" ]; then
  SHM_DIR="${TALOS_SHM_DIR}"
else
  SHM_DIR="/home/nesc/track_ws/.talos_shm_$$"
  AUTO_SHM=1
fi
LOG_FILE="${DAEDALUS_LOG_FILE:-${SIM_DIR}/daedalus_${SCENARIO}_$$.log}"
mkdir -p "${SHM_DIR}"
rm -f "${SHM_DIR}"/talos_ipc_*

export TALOS_SHM_DIR="${SHM_DIR}"
export DAEDALUS_SCENARIO="${SCENARIO}"
export DAEDALUS_STRICT_ARMOR_HIT="${DAEDALUS_STRICT_ARMOR_HIT:-1}"
export DAEDALUS_AERO_ENABLED="${DAEDALUS_AERO_ENABLED:-1}"
export DISPLAY="${DISPLAY:-:0}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
[ -f "$HOME/.cargo/env" ] && . "$HOME/.cargo/env"
RUST_TARGET_LIB="$(rustc --print target-libdir)"
DAEDALUS_BIN="${DAEDALUS_BIN:-./target/release/daedalus}"
DAEDALUS_DEPS_DIR="$(dirname "${DAEDALUS_BIN}")/deps"
export LD_LIBRARY_PATH="${DAEDALUS_DEPS_DIR}:${SIM_DIR}/.pkgconfig:${RUST_TARGET_LIB}:${LD_LIBRARY_PATH:-}"

cd "${SIM_DIR}"
if [ ! -x "${DAEDALUS_BIN}" ]; then
  echo "[run_eval] ERROR: simulator binary not found: ${DAEDALUS_BIN} (run: cargo build --release)" >&2
  exit 1
fi
"${DAEDALUS_BIN}" > "${LOG_FILE}" 2>&1 &
SIM_PID=$!

cleanup() {
  if kill -0 "${SIM_PID}" 2>/dev/null; then
    kill -TERM "${SIM_PID}" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "${SIM_PID}" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "${SIM_PID}" 2>/dev/null || true
  fi
  rm -f "${SHM_DIR}"/talos_ipc_*
  if [ "${AUTO_SHM}" -eq 1 ]; then
    rmdir "${SHM_DIR}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# Wait up to 30s for talos_ipc_meta
for _ in $(seq 1 300); do
  if [ -f "${SHM_DIR}/talos_ipc_meta" ]; then
    break
  fi
  if ! kill -0 "${SIM_PID}" 2>/dev/null; then
    echo "[run_eval] Daedalus exited prematurely! Log tail:" >&2
    tail -n 40 "${LOG_FILE}" >&2
    exit 1
  fi
  sleep 0.1
done

EVAL_BIN="${DAEDALUS_EVAL_BIN:-./build/daedalus_eval}"
docker exec \
  -e DAEDALUS_NOISE_PROFILE="${DAEDALUS_NOISE_PROFILE:-off}" \
  -e DAEDALUS_NOISE_SEED="${DAEDALUS_NOISE_SEED:-42}" \
  -e DAEDALUS_IMG_GAIN_STD="${DAEDALUS_IMG_GAIN_STD:-}" \
  -e DAEDALUS_IMG_BIAS_STD="${DAEDALUS_IMG_BIAS_STD:-}" \
  -e DAEDALUS_IMG_NOISE_STD="${DAEDALUS_IMG_NOISE_STD:-}" \
  -e DAEDALUS_IMG_EXPOSURE_S="${DAEDALUS_IMG_EXPOSURE_S:-}" \
  -e DAEDALUS_IMG_BLUR_SCALE="${DAEDALUS_IMG_BLUR_SCALE:-}" \
  -e DAEDALUS_IMG_DROPOUT_PROB="${DAEDALUS_IMG_DROPOUT_PROB:-}" \
  -e DAEDALUS_LOCKSTEP="${DAEDALUS_LOCKSTEP:-}" \
  -e DAEDALUS_FIXED_DT_MS="${DAEDALUS_FIXED_DT_MS:-}" \
  -e DAEDALUS_INFER_DELAY_MS="${DAEDALUS_INFER_DELAY_MS:-}" \
  -e DAEDALUS_MAX_EVAL_SHOTS="${DAEDALUS_MAX_EVAL_SHOTS:-}" \
  -e DAEDALUS_DEBUG_SHOTS="${DAEDALUS_DEBUG_SHOTS:-0}" \
  ros1_noetic_dev bash -c "cd ${SIM_DIR}/eval_client && TALOS_SHM_DIR=${SHM_DIR} ${EVAL_BIN} --scenario ${SCENARIO} --duration ${DURATION} --warmup ${WARMUP} ${EXTRA_ARGS}"
