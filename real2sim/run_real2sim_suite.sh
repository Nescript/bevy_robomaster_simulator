#!/usr/bin/env bash
set -euo pipefail

SIM_DIR="/home/nesc/track_ws/daedalus_sim"
EVAL_BIN="${1:-/home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval}"
DURATION="${2:-20}"
WARMUP="${3:-2}"
SEED="${4:-42}"
PROFILE_ENV="${SIM_DIR}/real2sim/real_car_profile.env"

cd "${SIM_DIR}"

if [[ -f "${PROFILE_ENV}" ]]; then
  # shellcheck disable=SC1090
  set -a
  source "${PROFILE_ENV}"
  set +a
fi

export DAEDALUS_EVAL_BIN="${EVAL_BIN}"
export DAEDALUS_NOISE_PROFILE="${DAEDALUS_NOISE_PROFILE:-realistic}"
export DAEDALUS_NOISE_SEED="${SEED}"
export DAEDALUS_LOCKSTEP="${DAEDALUS_LOCKSTEP:-1}"
export DAEDALUS_INFER_DELAY_MS="${DAEDALUS_INFER_DELAY_MS:-18.0}"
export DAEDALUS_FIXED_DT_MS="${DAEDALUS_FIXED_DT_MS:-13.333}"

run_traj_case() {
  local name="$1"
  local traj_csv="$2"
  local t_scale="${3:-1.0}"
  local dist_off="${4:-0.0}"
  local yaw_flip="${5:-0}"
  local team_arg="${6:-}"

  if [[ ! -f "${traj_csv}" ]]; then
    echo "[SKIP] missing trajectory: ${traj_csv}" >&2
    return 0
  fi

  echo ""
  echo "==================== [R2S:${name}] lockstep=${DAEDALUS_LOCKSTEP} dt=${DAEDALUS_FIXED_DT_MS}ms fov=${DAEDALUS_CAMERA_FOV_DEG:-default} tscale=${t_scale} dist_off=${dist_off} flip=${yaw_flip} ===================="
  DAEDALUS_TRAJ_CSV="${traj_csv}" \
  DAEDALUS_TRAJ_TIME_SCALE="${t_scale}" \
  DAEDALUS_TRAJ_DIST_OFFSET="${dist_off}" \
  DAEDALUS_TRAJ_YAW_FLIP="${yaw_flip}" \
  DAEDALUS_TRAJ_LOOP="1" \
  ./run_eval.sh csv_traj "${DURATION}" "${WARMUP}" "${team_arg}"
}

run_traj_case "3m_blue_nominal" "${SIM_DIR}/real2sim/trajectories/3m_blue_traj.csv" 1.0 0.0 0
run_traj_case "3m_blue_dr_fast_flip" "${SIM_DIR}/real2sim/trajectories/3m_blue_traj.csv" 1.15 0.0 1
run_traj_case "3m_red_nominal" "${SIM_DIR}/real2sim/trajectories/3m_red_traj.csv" 1.0 0.0 0
run_traj_case "5m_blue_nominal" "${SIM_DIR}/real2sim/trajectories/5m_blue_traj.csv" 1.0 0.0 0
run_traj_case "5m_blue_dr_far" "${SIM_DIR}/real2sim/trajectories/5m_blue_traj.csv" 1.10 1.5 0
