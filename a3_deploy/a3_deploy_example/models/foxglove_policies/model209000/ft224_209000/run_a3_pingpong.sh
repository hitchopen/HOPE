#!/usr/bin/env bash
set -euo pipefail
export HOPE_STREAM_FLOOR_S=0.04

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# Console switch, saved per model (hope_policy_models.py set_base_tilt): 1 = roll / pitch of the policy's base
# attitude from the pelvis IMU, anything else = from the mocap.
export HOPE_BASE_TILT_FROM_IMU=0
if [[ -r base_tilt_from_imu && "$(<base_tilt_from_imu)" == 1 ]]; then
  export HOPE_BASE_TILT_FROM_IMU=1
fi
echo "[a3_pingpong] base_tilt_from_imu=${HOPE_BASE_TILT_FROM_IMU}"

A3_SOURCE_ROBOT_ENV_DEFAULT="1"
A3_ROBOT_ENV="${A3_ROBOT_ENV:-/agibot/software/v0/entry/env/env.sh}"
A3_SOURCE_ROBOT_ENV_ENABLED="${A3_SOURCE_ROBOT_ENV:-${A3_SOURCE_ROBOT_ENV_DEFAULT}}"
if [[ "${A3_SOURCE_ROBOT_ENV_ENABLED}" != "0" ]]; then
  if [[ ! -f "${A3_ROBOT_ENV}" ]]; then
    echo "required robot env not found: ${A3_ROBOT_ENV} (set A3_SOURCE_ROBOT_ENV=0 to skip)" >&2
    exit 66
  fi
  set +u
  # shellcheck disable=SC1090
  source "${A3_ROBOT_ENV}"
  set -u
  echo "[a3_pingpong] sourced robot env: ${A3_ROBOT_ENV}"
fi

DEFAULT_A3_TRANSPORT="iceoryx"
A3_TRANSPORT="${A3_TRANSPORT:-${DEFAULT_A3_TRANSPORT}}"
case "${A3_TRANSPORT}" in
  iceoryx)
    A3_AIMRT_CFG="${SCRIPT_DIR}/config/a3_aimrt_config.iceoryx.yaml"
    ;;
  ros2)
    A3_AIMRT_CFG="${SCRIPT_DIR}/config/a3_aimrt_config.ros2.yaml"
    ;;
  *)
    echo "invalid A3_TRANSPORT='${A3_TRANSPORT}'; expected one of: iceoryx, ros2" >&2
    exit 64
    ;;
esac
if [[ ! -f "${A3_AIMRT_CFG}" ]]; then
  echo "selected AimRT config does not exist: ${A3_AIMRT_CFG}" >&2
  exit 66
fi

# LIVE PLANNER (--planner): body-drive stays iceoryx; the planner racket target + mocap
# base pose ride ros2. Pure Serve also needs ROS 2 for Runner state/actions,
# without requiring or starting any mocap/planner producer.
for _arg in "$@"; do
  if [[ "${_arg}" == "--planner" || "${_arg}" == "--serve-only" || "${_arg}" == "--kernel-mode" ]]; then
    A3_AIMRT_CFG="${SCRIPT_DIR}/config/a3_aimrt_config.pingpong_ros2body.yaml"
    if [[ ! -f "${A3_AIMRT_CFG}" ]]; then
      echo "Runner control transport requires a3_aimrt_config.pingpong_ros2body.yaml under config/" >&2
      exit 66
    fi
    break
  fi
done

PINGPONG_RUNTIME_CFG="${A3_PINGPONG_RUNTIME_CFG:-}"
if [[ -z "${PINGPONG_RUNTIME_CFG}" ]]; then
  PINGPONG_RUNTIME_CFG="${SCRIPT_DIR}/config/a3_runtime_config.pingpong.yaml"
  if [[ ! -f "${PINGPONG_RUNTIME_CFG}" ]]; then
    PINGPONG_RUNTIME_CFG="${SCRIPT_DIR}/config/a3_runtime_config.yaml"
  fi
fi
if [[ ! -f "${PINGPONG_RUNTIME_CFG}" ]]; then
  echo "pingpong runtime config not found: ${PINGPONG_RUNTIME_CFG}" >&2
  exit 66
fi

mkdir -p logs
export LD_LIBRARY_PATH="${SCRIPT_DIR}:${LD_LIBRARY_PATH:-}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${SCRIPT_DIR}/config/fastrtps_profile.xml"

if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  set -u
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
fi

# Bind both command publishers to the same catalog and selection.
GRIPPER_PROFILE=legacy
GRIPPER_PROFILE_SEEN=0
GRIPPER_PROFILE_EXPECT=0
for _arg in "$@"; do
  if [[ "$GRIPPER_PROFILE_EXPECT" == 1 ]]; then
    case "$_arg" in legacy|new_20261015) GRIPPER_PROFILE="$_arg" ;; *) echo "invalid gripper profile" >&2; exit 64 ;; esac
    GRIPPER_PROFILE_EXPECT=0
    continue
  fi
  case "$_arg" in
    --gripper-profile)
      [[ "$GRIPPER_PROFILE_SEEN" == 0 ]] || { echo "duplicate gripper profile" >&2; exit 64; }
      GRIPPER_PROFILE_SEEN=1
      GRIPPER_PROFILE_EXPECT=1 ;;
    --gripper-profile=*|--gripper-profiles|--gripper-profiles=*)
      echo "use --gripper-profile legacy or new_20261015; catalog is package-owned" >&2; exit 64 ;;
  esac
done
[[ "$GRIPPER_PROFILE_EXPECT" == 0 ]] || { echo "missing gripper profile" >&2; exit 64; }
# Read-only wire check: a mixed/old native binary must never silently use 2000
# after the operator selects the field preset. No ROS node is created here.
GRIPPER_EXPECTED_WIRE="$(python3 "${SCRIPT_DIR}/tools/a3p_gripper_bridge.py" \
  --grip-source "${SCRIPT_DIR}/tools/grip.py" --gripper-profile "$GRIPPER_PROFILE" --print-release-wire)"
GRIPPER_NATIVE_WIRE="$("${SCRIPT_DIR}/a3_deploy_onnx_ref_pingpong" \
  --inspect-serve-release-wire --gripper-profile "$GRIPPER_PROFILE" \
  --gripper-profiles "${SCRIPT_DIR}/tools/gripper_profiles.json")"
[[ "$GRIPPER_NATIVE_WIRE" == "$GRIPPER_EXPECTED_WIRE" ]] || { echo "gripper native/bridge profile mismatch" >&2; exit 65; }
echo "[a3_pingpong] gripper_profile=$GRIPPER_PROFILE wire_match=1"
SERVE_ENABLED=0
SERVE_UNSUPPORTED_OVERRIDE=""
SERVE_TIMELINE_OVERRIDE=0
SERVE_TIMELINE_EXPECT_PATH=0
for _arg in "$@"; do
  if [[ "${SERVE_TIMELINE_EXPECT_PATH}" == "1" ]]; then
    if [[ "${_arg}" == --* ]]; then
      echo "--serve-timeline requires a following CSV path" >&2
      exit 64
    fi
    SERVE_TIMELINE_EXPECT_PATH=0
    continue
  fi
  case "${_arg}" in
    --serve|--serve-only|--kernel-mode)
      SERVE_ENABLED=1
      ;;
    --serve-timeline)
      SERVE_TIMELINE_OVERRIDE=1
      SERVE_TIMELINE_EXPECT_PATH=1
      ;;
    --serve-timeline=*)
      echo "use two tokens: --serve-timeline PATH" >&2
      exit 64
      ;;
    --serve-gripper-socket|--serve-gripper-socket=*|--serve-entry|--serve-entry=*|--serve-timed|--serve-timed=*|--serve-recovery|--serve-recovery=*|--serve-transition|--serve-transition=*)
      SERVE_UNSUPPORTED_OVERRIDE="${_arg}"
      ;;
  esac
done
if [[ "${SERVE_TIMELINE_EXPECT_PATH}" == "1" ]]; then
  echo "--serve-timeline requires a following CSV path" >&2
  exit 64
fi

if [[ "${SERVE_ENABLED}" == "0" ]]; then
  echo "[a3_pingpong] transport=${A3_TRANSPORT} aimrt_cfg=${A3_AIMRT_CFG} runtime_cfg=${PINGPONG_RUNTIME_CFG}"
  exec "${SCRIPT_DIR}/a3_deploy_onnx_ref_pingpong" \
    --runtime-cfg "${PINGPONG_RUNTIME_CFG}" \
    --aimrt-cfg "${A3_AIMRT_CFG}" \
    --gripper-profiles "${SCRIPT_DIR}/tools/gripper_profiles.json" \
    "$@"
fi

GRIPPER_VENDOR_ROS_PREFIX=/opt/agibot/share/ros2_package/aimrt_protocol_ros2_package
GRIPPER_VENDOR_PYTHON_SITE="${GRIPPER_VENDOR_ROS_PREFIX}/lib/python3.11/site-packages"
GRIPPER_ROS_PYTHON_SITE=/opt/ros/jazzy/lib/python3.11/site-packages
GRIPPER_AVAILABLE=1
if [[ ! -d "${GRIPPER_VENDOR_PYTHON_SITE}/ros2_plugin_proto" ||
      ! -d "${GRIPPER_ROS_PYTHON_SITE}/rclpy" ]]; then
  echo "[a3_pingpong] WARN: serve gripper ROS 2 protocol package is missing; arm flow remains enabled" >&2
  GRIPPER_AVAILABLE=0
fi
GRIPPER_PYTHONPATH="${GRIPPER_VENDOR_PYTHON_SITE}:${GRIPPER_ROS_PYTHON_SITE}${PYTHONPATH:+:${PYTHONPATH}}"
GRIPPER_LD_LIBRARY_PATH="${GRIPPER_VENDOR_ROS_PREFIX}/lib:/opt/ros/jazzy/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [[ "${GRIPPER_AVAILABLE}" == "1" ]] && ! env \
    PYTHONPATH="${GRIPPER_PYTHONPATH}" \
    LD_LIBRARY_PATH="${GRIPPER_LD_LIBRARY_PATH}" \
    python3 -c \
      'import rclpy; from ros2_plugin_proto.msg import RosMsgWrapper'; then
  echo "[a3_pingpong] WARN: serve gripper ROS 2 Python imports failed; arm flow remains enabled" >&2
  GRIPPER_AVAILABLE=0
fi

if [[ -n "${SERVE_UNSUPPORTED_OVERRIDE}" ]]; then
  echo "unsupported packaged serve override ${SERVE_UNSUPPORTED_OVERRIDE}; use --serve-timeline PATH for a replacement CSV" >&2
  exit 64
fi
for _required in \
  "${SCRIPT_DIR}/motions/a3p_op3_serve025_v23_branch110_model14600.csv"; do
  if [[ ! -f "${_required}" ]]; then
    echo "packaged --serve file is missing: ${_required}" >&2
    exit 66
  fi
done
for _gripper_file in \
  "${SCRIPT_DIR}/tools/a3p_gripper_bridge.py" \
  "${SCRIPT_DIR}/tools/grip.py"; do
  if [[ ! -f "${_gripper_file}" ]]; then
    echo "[a3_pingpong] WARN: optional gripper file is missing: ${_gripper_file}; arm flow remains enabled" >&2
    GRIPPER_AVAILABLE=0
  fi
done

SERVE_RUNTIME_BASE="${XDG_RUNTIME_DIR:-/tmp}"
if [[ ! -d "${SERVE_RUNTIME_BASE}" ]]; then
  echo "serve runtime base is not a directory: ${SERVE_RUNTIME_BASE}" >&2
  exit 66
fi
SERVE_RUNTIME_DIR="$(mktemp -d "${SERVE_RUNTIME_BASE%/}/a3p-gripper.${UID}.XXXXXX")"
chmod 0700 "${SERVE_RUNTIME_DIR}"
SERVE_SOCKET="${SERVE_RUNTIME_DIR}/bridge.sock"
SERVE_READY="${SERVE_RUNTIME_DIR}/bridge.ready"
GRIPPER_BRIDGE_PID=""
RUNNER_PID=""
SERVE_GRIPPER_ARGS=()
SERVE_TIMELINE_ARGS=()
if [[ "${SERVE_TIMELINE_OVERRIDE}" == "0" ]]; then
  SERVE_TIMELINE_ARGS=(
    --serve-timeline
    "${SCRIPT_DIR}/motions/a3p_op3_serve025_v23_branch110_model14600.csv"
  )
else
  echo "[a3_pingpong] using operator --serve-timeline override"
fi

cleanup_serve_children() {
  local child_pid
  child_pid="${RUNNER_PID}"
  if [[ -n "${child_pid}" ]] && kill -0 "${child_pid}" 2>/dev/null; then
    kill -TERM "${child_pid}" 2>/dev/null || true
    wait "${child_pid}" 2>/dev/null || true
  fi
  RUNNER_PID=""
  child_pid="${GRIPPER_BRIDGE_PID}"
  if [[ -n "${child_pid}" ]] && kill -0 "${child_pid}" 2>/dev/null; then
    kill -TERM "${child_pid}" 2>/dev/null || true
    wait "${child_pid}" 2>/dev/null || true
  fi
  GRIPPER_BRIDGE_PID=""
  rmdir -- "${SERVE_RUNTIME_DIR}" 2>/dev/null || true
}
trap cleanup_serve_children EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

SERVE_BRIDGE_READY=0
if [[ "${GRIPPER_AVAILABLE}" == "1" ]]; then
  # Startup is motionless: the bridge discovers the c89 HandCommandChannel
  # subscriber on the fixed body_drive path, then creates an owner-only IPC
  # endpoint. The managed HAL session provides that direct ROS2 subscriber.
  # If it is absent, body Serve still starts without a gripper transport; it
  # never gates q_des.
  env \
    PYTHONPATH="${GRIPPER_PYTHONPATH}" \
    LD_LIBRARY_PATH="${GRIPPER_LD_LIBRARY_PATH}" \
    python3 "${SCRIPT_DIR}/tools/a3p_gripper_bridge.py" \
    --socket "${SERVE_SOCKET}" \
    --ready-file "${SERVE_READY}" \
    --grip-source "${SCRIPT_DIR}/tools/grip.py" \
    --gripper-profile "${GRIPPER_PROFILE}" \
    --allow-publish \
    --confirm-real-gripper &
  GRIPPER_BRIDGE_PID=$!
  # Rockchip ROS initialization can exceed 7 s under startup load. Allow it
  # plus the complete 5 s subscriber-discovery budget; exit early on readiness.
  # Keep this 20 s bound below the lifecycle helper's 40 s startup budget.
  for _attempt in $(seq 1 200); do
    if [[ -S "${SERVE_SOCKET}" && -f "${SERVE_READY}" ]]; then
      SERVE_BRIDGE_READY=1
      break
    fi
    if ! kill -0 "${GRIPPER_BRIDGE_PID}" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
fi
if [[ "${SERVE_BRIDGE_READY}" != "1" ]]; then
  echo "[a3_pingpong] WARN: serve gripper bridge unavailable; arm flow remains enabled" >&2
  if [[ -n "${GRIPPER_BRIDGE_PID}" ]] && kill -0 "${GRIPPER_BRIDGE_PID}" 2>/dev/null; then
    kill -TERM "${GRIPPER_BRIDGE_PID}" 2>/dev/null || true
    wait "${GRIPPER_BRIDGE_PID}" 2>/dev/null || true
  fi
  GRIPPER_BRIDGE_PID=""
else
  SERVE_GRIPPER_ARGS=(--serve-gripper-socket "${SERVE_SOCKET}")
  echo "[a3_pingpong] serve025 bridge ready; startup sent no gripper command"
fi

echo "[a3_pingpong] transport=${A3_TRANSPORT} aimrt_cfg=${A3_AIMRT_CFG} runtime_cfg=${PINGPONG_RUNTIME_CFG}"
"${SCRIPT_DIR}/a3_deploy_onnx_ref_pingpong" \
  --runtime-cfg "${PINGPONG_RUNTIME_CFG}" \
  --aimrt-cfg "${A3_AIMRT_CFG}" \
  --gripper-profiles "${SCRIPT_DIR}/tools/gripper_profiles.json" \
  "$@" \
  "${SERVE_GRIPPER_ARGS[@]}" \
  "${SERVE_TIMELINE_ARGS[@]}" &
RUNNER_PID=$!
set +e
wait "${RUNNER_PID}"
RUNNER_STATUS=$?
set -e
RUNNER_PID=""
exit "${RUNNER_STATUS}"
