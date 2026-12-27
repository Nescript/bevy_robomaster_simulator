#!/usr/bin/env bash
set -euo pipefail

EVAL_BIN="${1:-/home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval}"
NOISE_PROFILE="${2:-realistic}"
NOISE_SEED="${3:-42}"
DURATION="${4:-20}"
WARMUP="${5:-3}"
CASES="${6:-C0 C1 C2 C3 C4 C5}"

SIM_DIR="/home/nesc/track_ws/daedalus_sim"
RUN_EVAL="${SIM_DIR}/run_eval.sh"
JOBS="${DAEDALUS_JOBS:-1}"
SUITE_TMP=""
SUITE_PIDS=()
SUITE_LOGS=()
if [ "${JOBS}" -gt 1 ]; then
  SUITE_TMP="$(mktemp -d)"
  trap 'rm -rf "${SUITE_TMP}"' EXIT
fi

wait_for_slot() {
  while [ "$(jobs -rp | wc -l)" -ge "${JOBS}" ]; do
    sleep 0.2
  done
}

run_case() {
  local case_id="$1"
  local scenario="$2"
  shift 2
  if [ "${JOBS}" -le 1 ]; then
    echo ""
    echo "==================== [${case_id}] profile=${NOISE_PROFILE} seed=${NOISE_SEED} bin=$(basename "$(dirname "$(dirname "${EVAL_BIN}")")")/$(basename "${EVAL_BIN}") ===================="
    env DAEDALUS_EVAL_BIN="${EVAL_BIN}" \
        DAEDALUS_NOISE_PROFILE="${NOISE_PROFILE}" \
        DAEDALUS_NOISE_SEED="${NOISE_SEED}" \
        "$@" \
        "${RUN_EVAL}" "${scenario}" "${DURATION}" "${WARMUP}"
  else
    wait_for_slot
    local out_log="${SUITE_TMP}/${#SUITE_LOGS[@]}_${case_id}.out"
    SUITE_LOGS+=("${out_log}")
    (
      echo ""
      echo "==================== [${case_id}] profile=${NOISE_PROFILE} seed=${NOISE_SEED} bin=$(basename "$(dirname "$(dirname "${EVAL_BIN}")")")/$(basename "${EVAL_BIN}") ===================="
      env DAEDALUS_EVAL_BIN="${EVAL_BIN}" \
          DAEDALUS_NOISE_PROFILE="${NOISE_PROFILE}" \
          DAEDALUS_NOISE_SEED="${NOISE_SEED}" \
          "$@" \
          "${RUN_EVAL}" "${scenario}" "${DURATION}" "${WARMUP}"
    ) > "${out_log}" 2>&1 &
    SUITE_PIDS+=("$!")
  fi
}

for c in ${CASES}; do
  case "${c}" in
    C0|C0_35)
      run_case "C0_static_3.5m" baseline_static DAEDALUS_TARGET_DIST=3.5 DAEDALUS_STATIC_VYAW=0.0
      ;;
    C0_50)
      run_case "C0_static_5.0m" baseline_static DAEDALUS_TARGET_DIST=5.0 DAEDALUS_STATIC_VYAW=0.0
      ;;
    C1)
      run_case "C1_sudden_stop_trans" sudden_stop \
        DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 DAEDALUS_STOP_ACCEL=9.0 \
        DAEDALUS_STOP_ANGLE_DEG=20.0 DAEDALUS_STOP_DUR=0.45 DAEDALUS_STOP_DUR_ALT=0.0 \
        DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=1.5
      ;;
    C2)
      run_case "C2_sudden_stop_const_spin" sudden_stop \
        DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 DAEDALUS_STOP_ACCEL=9.5 \
        DAEDALUS_STOP_ANGLE_DEG=0.0 DAEDALUS_STOP_DUR=0.45 DAEDALUS_STOP_DUR_ALT=0.0 \
        DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=9.0
      ;;
    C3)
      run_case "C3_var_spin_static_sin5" variable_spin \
        DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=15.0 DAEDALUS_GYRO_V0=0.6 \
        DAEDALUS_GYRO_V1=1.8 DAEDALUS_GYRO_V2=1.0 DAEDALUS_SPIN_MOVE_AMP=0.0
      ;;
    C4)
      run_case "C4_var_spin_moving" variable_spin \
        DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=13.5 DAEDALUS_GYRO_V0=0.6 \
        DAEDALUS_GYRO_V1=1.8 DAEDALUS_GYRO_V2=1.0 DAEDALUS_SPIN_MOVE_AMP=1.0 \
        DAEDALUS_SPIN_MOVE_OMEGA=2.2 DAEDALUS_SPIN_MOVE_ANGLE_DEG=15.0
      ;;
    C5)
      run_case "C5_combo_extreme" sudden_stop \
        DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 DAEDALUS_STOP_ACCEL=10.0 \
        DAEDALUS_STOP_ANGLE_DEG=20.0 DAEDALUS_STOP_DUR=0.40 DAEDALUS_STOP_DUR_ALT=0.0 \
        DAEDALUS_STOP_VAR_GYRO=1 DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=13.0 \
        DAEDALUS_GYRO_V0=0.6 DAEDALUS_GYRO_V1=2.2 DAEDALUS_GYRO_V2=1.0
      ;;
    C6)
      run_case "C6_var_spin_sin26" variable_spin \
        DAEDALUS_SPIN_WAVE=sin DAEDALUS_SPIN_MEAN=7.5 DAEDALUS_SPIN_AMP=4.0 \
        DAEDALUS_SPIN_MOD_OMEGA=2.6 DAEDALUS_SPIN_MOVE_AMP=0.8 DAEDALUS_SPIN_MOVE_OMEGA=1.8
      ;;
    C7)
      run_case "C7_const_spin_15" baseline_static DAEDALUS_TARGET_DIST=3.5 DAEDALUS_STATIC_VYAW=15.0
      ;;
    C8)
      run_case "C8_reversal_no_dwell" sudden_stop \
        DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.30 DAEDALUS_STOP_ACCEL=9.0 \
        DAEDALUS_STOP_ANGLE_DEG=15.0 DAEDALUS_STOP_DUR=0.0 DAEDALUS_STOP_DUR_ALT=0.0 \
        DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=0.0
      ;;
    C9A)
      run_case "C9A_far7m_static" baseline_static DAEDALUS_TARGET_DIST=7.0 DAEDALUS_STATIC_VYAW=0.0
      ;;
    C9B)
      run_case "C9B_far7m_reversal" sudden_stop \
        DAEDALUS_TARGET_DIST=7.0 DAEDALUS_STOP_SPEED=3.2 DAEDALUS_STOP_RANGE=1.80 \
        DAEDALUS_STOP_ACCEL=8.5 DAEDALUS_STOP_ANGLE_DEG=10.0 DAEDALUS_STOP_DUR=0.35 \
        DAEDALUS_STOP_DUR_ALT=0.0 DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=0.0
      ;;
    C9C)
      run_case "C9C_far7m_var_spin" variable_spin \
        DAEDALUS_TARGET_DIST=7.0 DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=12.0 \
        DAEDALUS_GYRO_V0=0.6 DAEDALUS_GYRO_V1=2.0 DAEDALUS_GYRO_V2=1.0 \
        DAEDALUS_SPIN_MOVE_AMP=0.9 DAEDALUS_SPIN_MOVE_OMEGA=1.8 DAEDALUS_SPIN_MOVE_ANGLE_DEG=10.0
      ;;
    H1)
      run_case "H1_harsh_static" baseline_static \
        DAEDALUS_NOISE_PROFILE=harsh DAEDALUS_TARGET_DIST=3.5 DAEDALUS_STATIC_VYAW=0.0
      ;;
    H2)
      run_case "H2_harsh_stop" sudden_stop \
        DAEDALUS_NOISE_PROFILE=harsh DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 \
        DAEDALUS_STOP_ACCEL=9.0 DAEDALUS_STOP_ANGLE_DEG=20.0 DAEDALUS_STOP_DUR=0.45 \
        DAEDALUS_STOP_DUR_ALT=0.0 DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=1.5
      ;;
    H3)
      run_case "H3_harsh_var_spin" variable_spin \
        DAEDALUS_NOISE_PROFILE=harsh DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=13.5 \
        DAEDALUS_GYRO_V0=0.6 DAEDALUS_GYRO_V1=1.8 DAEDALUS_GYRO_V2=1.0 \
        DAEDALUS_SPIN_MOVE_AMP=1.0 DAEDALUS_SPIN_MOVE_OMEGA=2.2 DAEDALUS_SPIN_MOVE_ANGLE_DEG=15.0
      ;;
    H4)
      run_case "H4_harsh_const_spin_15" baseline_static \
        DAEDALUS_NOISE_PROFILE=harsh DAEDALUS_TARGET_DIST=3.5 DAEDALUS_STATIC_VYAW=15.0
      ;;
    H5)
      run_case "H5_sluggish_gimbal_stop" sudden_stop \
        DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 \
        DAEDALUS_STOP_ACCEL=9.0 DAEDALUS_STOP_ANGLE_DEG=20.0 DAEDALUS_STOP_DUR=0.45 \
        DAEDALUS_STOP_DUR_ALT=0.0 DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=1.5 \
        DAEDALUS_GIMBAL_KP=14.0 DAEDALUS_GIMBAL_KD=0.02 DAEDALUS_GIMBAL_MAX_YAW_ACC=30.0 \
        DAEDALUS_CMD_DELAY_MS=22.0 DAEDALUS_CMD_DELAY_JITTER_MS=4.0
      ;;
    H6)
      run_case "H6_sluggish_gimbal_var_spin" variable_spin \
        DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=15.0 \
        DAEDALUS_GYRO_V0=0.6 DAEDALUS_GYRO_V1=1.8 DAEDALUS_GYRO_V2=1.0 DAEDALUS_SPIN_MOVE_AMP=0.0 \
        DAEDALUS_GIMBAL_KP=14.0 DAEDALUS_GIMBAL_KD=0.02 DAEDALUS_GIMBAL_MAX_YAW_ACC=30.0 \
        DAEDALUS_CMD_DELAY_MS=22.0 DAEDALUS_CMD_DELAY_JITTER_MS=4.0
      ;;
    H7)
      run_case "H7_harsh_far7m" variable_spin \
        DAEDALUS_NOISE_PROFILE=harsh DAEDALUS_TARGET_DIST=7.0 DAEDALUS_SPIN_WAVE=abs_sin5 \
        DAEDALUS_SPIN_MAX=12.0 DAEDALUS_GYRO_V0=0.6 DAEDALUS_GYRO_V1=2.0 DAEDALUS_GYRO_V2=1.0 \
        DAEDALUS_SPIN_MOVE_AMP=0.9 DAEDALUS_SPIN_MOVE_OMEGA=1.8 DAEDALUS_SPIN_MOVE_ANGLE_DEG=10.0
      ;;
    # RM2026 Finals (Taurus vs TDT) combat scenarios M1-M6
    M1)
      run_case "M1_slope_3d_tilt" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/match26_m1_slope_3d.csv" \
        DAEDALUS_TRAJ_USE_Z=1 DAEDALUS_TRAJ_TILT=1 DAEDALUS_SELF_Z=0.60
      ;;
    M2)
      run_case "M2_multi_target_cross" variable_spin \
        DAEDALUS_TARGET_DIST=4.0 DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=11.0 \
        DAEDALUS_GYRO_V0=0.5 DAEDALUS_GYRO_V1=2.0 DAEDALUS_GYRO_V2=1.0 \
        DAEDALUS_SPIN_MOVE_AMP=1.1 DAEDALUS_SPIN_MOVE_OMEGA=1.5 DAEDALUS_SPIN_MOVE_ANGLE_DEG=10.0 \
        DAEDALUS_DECOY_MODE=cross DAEDALUS_DECOY_TEAM=blue \
        DAEDALUS_DECOY_Z_OFFSET=-0.55 DAEDALUS_DECOY_RANGE=1.4 DAEDALUS_DECOY_OMEGA=1.9 \
        DAEDALUS_DECOY_VYAW=-10.0
      ;;
    M3)
      run_case "M3_peek_long_occl" sudden_stop \
        DAEDALUS_TARGET_DIST=4.2 DAEDALUS_STOP_SPEED=3.2 DAEDALUS_STOP_RANGE=1.65 \
        DAEDALUS_STOP_ACCEL=9.5 DAEDALUS_STOP_ANGLE_DEG=0.0 DAEDALUS_STOP_DUR=0.70 \
        DAEDALUS_STOP_DUR_ALT=0.55 DAEDALUS_STOP_VAR_GYRO=0 DAEDALUS_STOP_VYAW=8.0 \
        DAEDALUS_OCCL_WALLS=1 DAEDALUS_OCCL_WALL_WIDTH=0.85 DAEDALUS_OCCL_WALL_HEIGHT=1.00 \
        DAEDALUS_OCCL_WALL_GAP=0.45
      ;;
    M4)
      run_case "M4_close_range_self_spin" variable_spin \
        DAEDALUS_TARGET_DIST=1.55 DAEDALUS_SELF_VYAW=10.0 \
        DAEDALUS_SPIN_WAVE=abs_sin5 DAEDALUS_SPIN_MAX=12.0 \
        DAEDALUS_GYRO_V0=0.5 DAEDALUS_GYRO_V1=1.8 DAEDALUS_GYRO_V2=1.0 \
        DAEDALUS_SPIN_MOVE_AMP=0.50 DAEDALUS_SPIN_MOVE_OMEGA=2.2 DAEDALUS_SPIN_MOVE_ANGLE_DEG=10.0
      ;;
    M5)
      run_case "M5_spin_collision_impulse" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/match26_m5_collision_impulse.csv"
      ;;
    M6)
      run_case "M6_long_range_10m_tele" variable_spin \
        DAEDALUS_TARGET_DIST=10.5 DAEDALUS_CAMERA_FOV_DEG=25.0 DAEDALUS_BULLET_SPEED_STD=0.75 \
        DAEDALUS_SPIN_WAVE=sin DAEDALUS_SPIN_MEAN=6.5 DAEDALUS_SPIN_AMP=3.0 \
        DAEDALUS_SPIN_MOD_OMEGA=2.2 DAEDALUS_SPIN_MOVE_AMP=1.2 DAEDALUS_SPIN_MOVE_OMEGA=1.2 \
        DAEDALUS_SPIN_MOVE_ANGLE_DEG=8.0
      ;;
    # 5-Case Dynamics Suite (BV1J3bi6kE3S) D1-D5
    D1)
      run_case "D1_rail_spin" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/dynamics_d1_rail_spin.csv"
      ;;
    D2)
      run_case "D2_ramp_jump" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/dynamics_d2_ramp_jump.csv" \
        DAEDALUS_TRAJ_USE_Z=1
      ;;
    D3)
      run_case "D3_self_spin_rail" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/dynamics_d3_self_spin_rail.csv" \
        DAEDALUS_SELF_VYAW=7.85
      ;;
    D4)
      run_case "D4_dual_spin" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/dynamics_d4_dual_spin.csv" \
        DAEDALUS_SELF_VYAW=9.4
      ;;
    D5)
      run_case "D5_wheel_leg_jump" csv_traj \
        DAEDALUS_TRAJ_CSV="${SIM_DIR}/real2sim_trajs/dynamics_d5_wheel_leg_jump.csv" \
        DAEDALUS_TRAJ_USE_Z=1
      ;;
    *)
      echo "Unknown case: ${c}" >&2
      exit 1
      ;;
  esac
done

if [ "${JOBS}" -gt 1 ]; then
  STATUS=0
  for i in "${!SUITE_PIDS[@]}"; do
    if ! wait "${SUITE_PIDS[$i]}"; then
      STATUS=1
    fi
    cat "${SUITE_LOGS[$i]}"
  done
  exit "${STATUS}"
fi
