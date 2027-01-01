#!/usr/bin/env bash
set -euo pipefail
export PATH="/usr/bin:${PATH}"

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FSD_WS="${ROOT_DIR}/WUTA-FSD/ros2_ws"
SIM_WS="${ROOT_DIR}/WUTA-SIM"
DEFAULT_CONFIG_FILE="${ROOT_DIR}/config/simulator_defaults.yaml"
WUTA_PROCESS_ROOT="${ROOT_DIR}"
source "${ROOT_DIR}/tools/wuta_process_manager.sh"

CLEAN=0
SKIP_BUILD=0
BUILD_ONLY=0
LIGHTWEIGHT=0
SMOKE=0
SMOKE_SECS=10
CAN_DEVICE="vcan0"
LAUNCH_ARGS=()
CONFIG_FILE="${DEFAULT_CONFIG_FILE}"
RUN_DIR=""
RUN_ID=""
RUN_MODE=""
MISSION_MODE=""
TRACK_SRC=""
STARTED_AT=""
LAUNCH_PID=""
LOG_LINKER_PID=""
RUN_STATUS="running"
RUN_EXIT_CODE="null"

usage() {
  cat <<'EOF'
Usage: ./start_simulator.sh [options] [--] [ROS launch arguments]

Build WUTA-FSD, build the simulator overlay, then launch simulator_bringup.

Options:
  --clean        Clean both workspaces before building.
  --skip-build   Skip all builds and use the existing install spaces.
  --build-only   Build both workspaces without starting ROS nodes.
  --lightweight  Limit parallel jobs (for systems with <=8GB RAM).
  --can-device N SocketCAN interface used by can_interface (default vcan0).
  --smoke        Run a headless 10-second self-check, then exit.
  --rviz         Start RViz2 with the default simulator visualization config.
  --no-rviz      Disable RViz2.
  --config PATH  Load build and launch defaults from a YAML config file.
  -h, --help     Show this help.

Examples:
  ./start_simulator.sh
  ./start_simulator.sh --rviz
  ./start_simulator.sh launch_fsd:=false
  ./start_simulator.sh track_file:=skidpad mission_mode:=skidpad
  ./start_simulator.sh --config config/simulator_defaults.yaml --rviz
  ./start_simulator.sh --clean --build-only
  ./start_simulator.sh --smoke
EOF
}

set_launch_arg() {
  local argument="$1"
  if [[ "${argument}" != *":="* ]]; then
    echo "Invalid ROS launch argument: ${argument} (expected name:=value)" >&2
    exit 2
  fi

  local name="${argument%%:=*}"
  local value="${argument#*:=}"
  case "${name}" in
    use_track_truth_map) [[ "${value}" == true ]] || { echo 'use_track_truth_map must be true.' >&2; exit 2; } ;;
    launch_fsd|launch_rviz|fuse_kiss_odometry)
      [[ "${value}" == true || "${value}" == false ]] || { echo "${name} must be true or false." >&2; exit 2; } ;;
    startup_delay|rviz_config|track_file|record_run_dir|can_device|mission_mode|vehicle_config|can_config|ins_config|lidar_config|bringup_config) ;;
    *) echo "Unsupported simulator launch argument: ${name}" >&2; exit 2 ;;
  esac
  local index
  for index in "${!LAUNCH_ARGS[@]}"; do
    if [[ "${LAUNCH_ARGS[index]}" == "${name}:="* ]]; then
      LAUNCH_ARGS[index]="${argument}"
      return
    fi
  done
  LAUNCH_ARGS+=("${argument}")
}

get_launch_arg_value() {
  local name="$1"
  local fallback="$2"
  local argument
  for argument in "${LAUNCH_ARGS[@]}"; do
    if [[ "${argument}" == "${name}:="* ]]; then
      fallback="${argument#*:=}"
    fi
  done
  printf '%s' "${fallback}"
}

# Module-owned runtime parameters are authored in the modules section; CLI
# overrides are collected here and merged into the generated module configs.
declare -A MODULE_OVERRIDES=()

module_override_key() {
  case "$1" in
    can_device)   printf 'can_simulator.channel' ;;
    mission_mode) printf 'can_simulator.mission_mode' ;;
    auto_start)   printf 'can_simulator.auto_start' ;;
    track_file)   printf 'lidar_simulator.track_file' ;;
    *)            printf '' ;;
  esac
}

set_user_arg() {
  local argument="$1"
  if [[ "${argument}" != *":="* ]]; then
    echo "Invalid ROS launch argument: ${argument} (expected name:=value)" >&2
    exit 2
  fi

  local name="${argument%%:=*}"
  local value="${argument#*:=}"
  local key
  key="$(module_override_key "${name}")"
  if [[ -n "${key}" ]]; then
    MODULE_OVERRIDES["${key}"]="${value}"
    return
  fi
  set_launch_arg "${argument}"
}

# Resolve --config before loading defaults so every later command-line launch
# argument can override the selected configuration.
for ((index = 1; index <= $#; ++index)); do
  case "${!index}" in
    --config)
      next_index=$((index + 1))
      if (( next_index > $# )); then
        echo "--config requires a YAML file path." >&2
        exit 2
      fi
      CONFIG_FILE="${!next_index}"
      ;;
    --config=*)
      CONFIG_FILE="${!index#--config=}"
      ;;
  esac
done

if [[ ! -f "${CONFIG_FILE}" ]]; then
  echo "Simulator defaults config not found: ${CONFIG_FILE}" >&2
  exit 1
fi

CONFIG_ENTRIES="$(python3 - "${CONFIG_FILE}" <<'PY'
import sys

import yaml

with open(sys.argv[1], encoding="utf-8") as stream:
    data = yaml.safe_load(stream) or {}

allowed = {"build", "launch_arguments", "modules"}
unknown = set(data) - allowed
if unknown:
    raise ValueError(f"unsupported sections: {sorted(unknown)}")
if "build" not in data or "launch_arguments" not in data:
    raise ValueError("config requires build and launch_arguments sections")

for name, value in (data.get("build") or {}).items():
    if isinstance(value, bool):
        value = str(value).lower()
    print(f"build.{name}={value}")

for name, value in (data.get("launch_arguments") or {}).items():
    if isinstance(value, bool):
        value = str(value).lower()
    print(f"launch={name}:={value}")
PY
)" || {
  echo "Unable to parse simulator defaults config: ${CONFIG_FILE}" >&2
  exit 1
}

while IFS= read -r entry; do
  case "${entry}" in
    build.clean=*) CLEAN="${entry#*=}" ;;
    build.skip_build=*) SKIP_BUILD="${entry#*=}" ;;
    build.build_only=*) BUILD_ONLY="${entry#*=}" ;;
    launch=*)
      argument="${entry#launch=}"
      if [[ "${argument}" == rviz_config:=* && "${argument#rviz_config:=}" != /* ]]; then
        argument="rviz_config:=${ROOT_DIR}/${argument#rviz_config:=}"
      fi
      set_launch_arg "${argument}"
      ;;
    *)
      echo "Unsupported config key: ${entry%%=*}" >&2
      exit 1
      ;;
  esac
done <<< "${CONFIG_ENTRIES}"

for variable in CLEAN SKIP_BUILD BUILD_ONLY; do
  if [[ "${!variable}" != "0" && "${!variable}" != "1" &&
        "${!variable}" != "true" && "${!variable}" != "false" ]]; then
    echo "${variable} must be true/false in ${CONFIG_FILE}" >&2
    exit 1
  fi
  [[ "${!variable}" == "true" ]] && printf -v "${variable}" '%s' 1
  [[ "${!variable}" == "false" ]] && printf -v "${variable}" '%s' 0
done

while [[ $# -gt 0 ]]; do
  case "$1" in
    --clean)
      CLEAN=1
      shift
      ;;
    --skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --build-only)
      BUILD_ONLY=1
      shift
      ;;
    --lightweight)
      LIGHTWEIGHT=1
      shift
      ;;
    --can-device)
      if [[ $# -lt 2 ]]; then
        echo "--can-device requires an interface name." >&2
        exit 2
      fi
      MODULE_OVERRIDES["can_simulator.channel"]="$2"
      shift 2
      ;;
    --can-device=*)
      MODULE_OVERRIDES["can_simulator.channel"]="${1#--can-device=}"
      shift
      ;;
    --smoke)
      SMOKE=1
      shift
      ;;
    --rviz)
      set_launch_arg "launch_rviz:=true"
      shift
      ;;
    --no-rviz)
      set_launch_arg "launch_rviz:=false"
      shift
      ;;
    --config)
      shift 2
      ;;
    --config=*)
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      for argument in "$@"; do
        set_user_arg "${argument}"
      done
      break
      ;;
    *)
      set_user_arg "$1"
      shift
      ;;
  esac
done

MODULE_OVERRIDE_ARGS=()
for key in "${!MODULE_OVERRIDES[@]}"; do
  MODULE_OVERRIDE_ARGS+=("${key}=${MODULE_OVERRIDES[$key]}")
done

# Validate against source defaults before stopping processes or building. Use the
# same resolved values for launch selectors and the run's parameter snapshots.
RESOLVED_MODULES="$(python3 - "${CONFIG_FILE}" "${SIM_WS}" "$(get_launch_arg_value startup_delay 0.5)" \
  "${MODULE_OVERRIDE_ARGS[@]}" <<'PY'
import json
import math
from pathlib import Path
import shlex
import sys

import yaml

config_path, sim_ws, delay, *override_args = sys.argv[1:]
if not math.isfinite(float(delay)) or float(delay) < 0:
    raise ValueError("startup_delay must be finite and non-negative")
with open(config_path, encoding="utf-8") as stream:
    overrides = yaml.safe_load(stream).get("modules") or {}
groups = {
    "vehicle_model": "vehicle_model/src/vehicle_model/config/vehicle_model.yaml",
    "can_simulator": "can_simulator/src/can_simulator/config/can_simulator.yaml",
    "ins_simulator": "ins_simulator/config/ins_simulator.yaml",
    "lidar_simulator": "perception_simulation/config/lidar_simulator.yaml",
    "simulator_nodes": "simulator_bringup/config/simulator_nodes.yaml",
}


def flatten(mapping, prefix=""):
    flat = {}
    for key, value in mapping.items():
        name = prefix + key
        if isinstance(value, dict):
            flat.update(flatten(value, name + "."))
        else:
            flat[name] = value
    return flat


params = {}
snapshots = {}
for group, path in groups.items():
    with (Path(sim_ws) / path).open(encoding="utf-8") as stream:
        defaults = yaml.safe_load(stream)
    nodes = ["simulation_bridge", "track_truth_map_publisher"] if group == "simulator_nodes" else [group]
    snapshots[group] = {}
    for node in nodes:
        values = flatten(defaults[node]["ros__parameters"])
        updates = flatten(overrides.get(node, {}))
        unknown = updates.keys() - values.keys()
        if unknown:
            raise ValueError(f"{node}: unknown module keys {sorted(unknown)}")
        values.update(updates)
        params[node] = values
        snapshots[group][node] = {"ros__parameters": values}
unknown = overrides.keys() - params.keys()
if unknown:
    raise ValueError(f"unknown module sections: {sorted(unknown)}")
for item in override_args:
    key, _, value = item.partition("=")
    node, param = key.split(".", 1)
    if param == "auto_start":
        if value.lower() not in ("true", "false"):
            raise ValueError("auto_start must be true or false")
        value = value.lower() == "true"
    params[node][param] = value
can = params["can_simulator"]
if can["mission_mode"] not in ("acceleration", "skidpad", "trackdrive"):
    raise ValueError(f"Unsupported mission_mode: {can['mission_mode']}")
if not isinstance(can["auto_start"], bool):
    raise ValueError("auto_start must be true or false")
if overrides.get("lidar_simulator", {}).get("use_start_pose_until_odom", False) is not False:
    raise ValueError("use_start_pose_until_odom must be false")
params["lidar_simulator"]["use_start_pose_until_odom"] = False
print(f"CAN_DEVICE={shlex.quote(can['channel'])}")
print(f"MISSION_MODE={shlex.quote(can['mission_mode'])}")
print(f"TRACK_ARG={shlex.quote(params['lidar_simulator']['track_file'])}")
print(f"MODULE_SNAPSHOTS={shlex.quote(json.dumps(snapshots))}")
PY
)" || {
  echo "Unable to resolve module parameters from ${CONFIG_FILE}" >&2
  exit 1
}
eval "${RESOLVED_MODULES}"

if [[ ! -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]]; then
  echo "ROS 2 setup file not found for ROS_DISTRO=${ROS_DISTRO:-humble}." >&2
  exit 1
fi

if [[ "${BUILD_ONLY}" -eq 0 ]]; then
  wuta_stop_previous_stack
fi

if [[ "${SKIP_BUILD}" -eq 0 ]]; then
  set +u
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
  set -u

  echo "[1/2] Building the complete WUTA-FSD workspace..."

  FSD_BUILD_ARGS=()
  if [[ "${CLEAN}" -eq 1 ]]; then
    rm -rf "${FSD_WS}/build" "${FSD_WS}/install" "${FSD_WS}/log"
    rm -rf "${SIM_WS}/build" "${SIM_WS}/install" "${SIM_WS}/log"
    find "${SIM_WS}" -mindepth 2 -maxdepth 5 -type d \
      \( -name "build" -o -name "install" -o -name "log" -o -name "__pycache__" \) \
      -exec rm -rf {} + 2>/dev/null || true
    find "${FSD_WS}" -mindepth 3 -maxdepth 6 -type d -name "__pycache__" \
      -exec rm -rf {} + 2>/dev/null || true
  fi
  if [[ "${LIGHTWEIGHT}" -eq 1 ]]; then
    FSD_BUILD_ARGS+=(--parallel-workers 1)
  fi

  (cd "${FSD_WS}" && colcon build --symlink-install "${FSD_BUILD_ARGS[@]}")

  echo "[2/2] Building the simulator overlay..."
  SIM_BUILD_ARGS=()
  if [[ "${LIGHTWEIGHT}" -eq 1 ]]; then
    SIM_BUILD_ARGS+=(--parallel-workers 1)
  fi
  (
    set +u
    source "${FSD_WS}/install/setup.bash"
    set -u
    cd "${SIM_WS}"
    colcon build \
      --base-paths . \
      --symlink-install \
      --packages-up-to simulator_bringup \
      "${SIM_BUILD_ARGS[@]}"
  )
fi

if [[ ! -f "${FSD_WS}/install/setup.bash" ]]; then
  echo "WUTA-FSD is not built: ${FSD_WS}/install/setup.bash is missing." >&2
  exit 1
fi

if [[ ! -f "${SIM_WS}/install/setup.bash" ]]; then
  echo "Simulator overlay is not built: ${SIM_WS}/install/setup.bash is missing." >&2
  exit 1
fi

set +u
source "${FSD_WS}/install/setup.bash"
source "${SIM_WS}/install/setup.bash"
set -u

if [[ "${BUILD_ONLY}" -eq 1 ]]; then
  echo "Build complete. Simulator launch skipped (--build-only)."
  exit 0
fi

if ! ip link show "${CAN_DEVICE}" >/dev/null 2>&1; then
  echo "CAN interface ${CAN_DEVICE} is missing. Create it with:" >&2
  echo "  sudo modprobe vcan && sudo ip link add dev ${CAN_DEVICE} type vcan && sudo ip link set up ${CAN_DEVICE}" >&2
  exit 1
fi

RUN_MODE="${MISSION_MODE}"

RUN_ID="$(date +%Y%m%d_%H%M%S)"
STARTED_AT="$(date -Iseconds)"
RUN_DIR="${ROOT_DIR}/wuta_logs/simulation/${RUN_MODE}/${RUN_ID}"
mkdir -p \
  "${RUN_DIR}/log" \
  "${RUN_DIR}/configs/sim" \
  "${RUN_DIR}/configs/fsd/localization" \
  "${RUN_DIR}/configs/fsd/planning" \
  "${RUN_DIR}/configs/fsd/control" \
  "${RUN_DIR}/configs/fsd/system" \
  "${RUN_DIR}/fsd_modules" \
  "${RUN_DIR}/sim_modules" \
  "${RUN_DIR}/ros" \
  "${RUN_DIR}/can/vcu2fsd" \
  "${RUN_DIR}/can/fsd2vcu" \
  "${RUN_DIR}/trajectory" \
  "${RUN_DIR}/map"

export WUTA_RUN_DIR="${RUN_DIR}"
export ROS_LOG_DIR="${RUN_DIR}/ros"
ln -sfn "simulation/${RUN_MODE}/${RUN_ID}" "${ROOT_DIR}/wuta_logs/latest"
echo "WUTA_RUN_DIR=${RUN_DIR}"

log_manager() {
  printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "${RUN_DIR}/sim_modules/manager.log"
}

log_manager "run_id=${RUN_ID} mode=${RUN_MODE} can_device=${CAN_DEVICE}"

cp -f "${CONFIG_FILE}" "${RUN_DIR}/configs/sim/simulator_defaults.yaml"

# Track colors now use the FSAC 2027 convention directly (blue=left/yellow=right),
# so the file is copied unchanged; every consumer reads the same run snapshot.
TRACK_SRC=""
case "${TRACK_ARG}" in
  /*)
    [[ -f "${TRACK_ARG}" ]] && TRACK_SRC="${TRACK_ARG}"
    ;;
  */*)
    [[ -f "${ROOT_DIR}/${TRACK_ARG}" ]] && TRACK_SRC="${ROOT_DIR}/${TRACK_ARG}"
    ;;
  *)
    for candidate in \
      "${SIM_WS}/install/lidar_sim/share/lidar_sim/tracks/${TRACK_ARG}.yaml" \
      "${SIM_WS}/perception_simulation/tracks/${TRACK_ARG}.yaml"; do
      if [[ -f "${candidate}" ]]; then
        TRACK_SRC="${candidate}"
        break
      fi
    done
    ;;
esac
if [[ -z "${TRACK_SRC}" ]]; then
  echo "Track file not found: ${TRACK_ARG}" >&2
  exit 1
fi
cp -f "${TRACK_SRC}" "${RUN_DIR}/configs/sim/track.yaml"
set_launch_arg "track_file:=${RUN_DIR}/configs/sim/track.yaml"

set_launch_arg "record_run_dir:=${RUN_DIR}"
set_launch_arg "can_device:=${CAN_DEVICE}"
set_launch_arg "mission_mode:=${MISSION_MODE}"

python3 - "${RUN_DIR}/configs/sim" "${MODULE_SNAPSHOTS}" <<'PY'
import json
from pathlib import Path
import sys

import yaml

for group, nodes in json.loads(sys.argv[2]).items():
    path = Path(sys.argv[1]) / f"params_{group}.yaml"
    with path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(nodes, stream, sort_keys=False, allow_unicode=True)
PY

set_launch_arg "vehicle_config:=${RUN_DIR}/configs/sim/params_vehicle_model.yaml"
set_launch_arg "can_config:=${RUN_DIR}/configs/sim/params_can_simulator.yaml"
set_launch_arg "ins_config:=${RUN_DIR}/configs/sim/params_ins_simulator.yaml"
set_launch_arg "lidar_config:=${RUN_DIR}/configs/sim/params_lidar_simulator.yaml"
set_launch_arg "bringup_config:=${RUN_DIR}/configs/sim/params_simulator_nodes.yaml"
if [[ "${SMOKE}" -eq 1 ]]; then
  set_launch_arg "launch_rviz:=false"
fi

# Best-effort parameter snapshots from the installed share directories.
for spec in \
  "localization:localization_manager" \
  "localization:kiss_icp_wrapper" \
  "localization:robot_localization" \
  "planning:boundary_detector" \
  "planning:path_generator" \
  "control:controller" \
  "system:mission_manager" \
  "system:wuta_logger" \
  "system:can_interface"; do
  category="${spec%%:*}"
  package="${spec##*:}"
  prefix="${FSD_WS}/install/${package}"
  if [[ ! -d "${prefix}/share/${package}" ]]; then
    prefix="$(ros2 pkg prefix "${package}" 2>/dev/null || true)"
  fi
  if [[ -n "${prefix}" && -d "${prefix}/share/${package}" ]]; then
    find "${prefix}/share/${package}" -type f -name "*.yaml" \
      -exec cp -n {} "${RUN_DIR}/configs/fsd/${category}/" \; 2>/dev/null || true
  fi
done
find "${SIM_WS}/install" -type f -path "*/share/*/config/*.yaml" \
  -exec cp -n {} "${RUN_DIR}/configs/sim/" \; 2>/dev/null || true

GIT_COMMIT="$(git -C "${ROOT_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown)"
write_run_json() {
  local status="$1"
  local exit_code="$2"
  local ended_at="$3"
  python3 - \
    "${RUN_DIR}/run.json" "${RUN_ID}" "${RUN_MODE}" "${MISSION_MODE}" \
    "${TRACK_SRC}" "${CAN_DEVICE}" "${STARTED_AT}" "${ended_at}" \
    "${status}" "${exit_code}" "${GIT_COMMIT}" \
    "${LAUNCH_ARGS[@]}" <<'PY'
import json
import sys

(
    path,
    run_id,
    run_mode,
    mission,
    track,
    can_device,
    started_at,
    ended_at,
    status,
    exit_code,
    git_commit,
    *args,
) = sys.argv[1:]
payload = {
    "run_id": run_id,
    "mode": run_mode,
    "mission": mission,
    "track": track,
    "can_device": can_device,
    "started_at": started_at,
    "ended_at": ended_at,
    "exit_code": None if exit_code == "null" else int(exit_code),
    "args": args,
    "git_commit": git_commit,
    "status": status,
}
with open(path, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
PY
}

write_run_json "running" "null" ""

link_node_logs() {
  local base name node dest prefix
  while true; do
    for base in "${RUN_DIR}"/ros/*.log; do
      [[ -e "${base}" ]] || continue
      name="${base##*/}"
      [[ "${name}" == "launch.log" ]] && continue
      if [[ "${name}" =~ ^(.+)_[0-9]+_[0-9]+\.log$ ]]; then
        node="${BASH_REMATCH[1]}"
      else
        continue
      fi
      dest=""
      case "${node}" in
        kiss_icp_node|kiss_odom_sanitizer_node|ekf_node|localization_manager) dest="${RUN_DIR}/fsd_modules/localization" ;;
        boundary_detector_node|path_generator_node) dest="${RUN_DIR}/fsd_modules/planning" ;;
        controller_node) dest="${RUN_DIR}/fsd_modules/control" ;;
        mission_manager_node|can_interface_node) dest="${RUN_DIR}/fsd_modules/system" ;;
        rviz2) dest="${RUN_DIR}/sim_modules" ;;
      esac
      if [[ -z "${dest}" ]]; then
        continue
      fi
      case "${dest}" in
        */fsd_modules/*) prefix="../../ros/" ;;
        *) prefix="../ros/" ;;
      esac
      mkdir -p "${dest}"
      ln -sfn "${prefix}${name}" "${dest}/${node}.log"
    done
    sleep 3
  done
}

echo "Starting simulator_bringup..."
cd "${ROOT_DIR}"
log_manager "launch args: ${LAUNCH_ARGS[*]}"

ros2 launch simulator_bringup simulator.launch.py "${LAUNCH_ARGS[@]}" \
  > >(tee -a "${RUN_DIR}/log/launch.log") 2>&1 &
LAUNCH_PID=$!
wuta_register_stack "${LAUNCH_PID}" simulator
link_node_logs &
LOG_LINKER_PID=$!

update_run_status() {
  local code="$1"
  if [[ -z "${RUN_DIR}" ]]; then
    return
  fi
  if [[ "${RUN_STATUS}" == "ok" ]]; then
    RUN_STATUS="ok"
  elif grep -q "→ FINISH" "${RUN_DIR}/log/launch.log" 2>/dev/null; then
    # 任务已到 FINISH 后再停止，不能因为 SIGTERM 的退出码把整次运行标成 failed。
    RUN_STATUS="finished"
  elif [[ "${code}" -eq 0 ]]; then
    RUN_STATUS="finished"
  else
    RUN_STATUS="failed"
  fi
  RUN_EXIT_CODE="${code}"
  # 先落盘：GUI 停止时 2 s 后会 SIGKILL，不能等到 pkill/sleep 之后再写。
  write_run_json "${RUN_STATUS}" "${RUN_EXIT_CODE}" "$(date -Iseconds)"
  log_manager "exit code=${code} status=${RUN_STATUS}"
}

cleanup() {
  local code=$?
  local -a stack_pids=()
  local pid alive
  trap - EXIT INT TERM
  update_run_status "${code}"
  echo ""
  echo "Stopping simulator and cleaning up background processes..."
  if [[ -n "${LOG_LINKER_PID}" ]]; then
    kill -TERM "${LOG_LINKER_PID}" 2>/dev/null || true
  fi
  if [[ -n "${LAUNCH_PID}" ]]; then
    stack_pids+=("${LAUNCH_PID}")
    while read -r pid; do
      [[ -n "${pid}" ]] && stack_pids+=("${pid}")
    done < <(_wuta_descendant_pids "${LAUNCH_PID}")
    kill -INT "${stack_pids[@]}" 2>/dev/null || true
    for _ in {1..50}; do
      alive=0
      for pid in "${stack_pids[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
          alive=1
          break
        fi
      done
      [[ "${alive}" -eq 0 ]] && break
      sleep 0.1
    done
    kill -TERM "${stack_pids[@]}" 2>/dev/null || true
    wuta_clear_stack_registration "${LAUNCH_PID}"
  fi
  # 兜底：launch 被强制终止时子进程会脱离进程组，按 install 路径清理残留节点
  pkill -TERM -f "${SIM_WS}/install" 2>/dev/null || true
  pkill -TERM -f "${FSD_WS}/install" 2>/dev/null || true
  pkill -TERM -f "simulator.launch.py" 2>/dev/null || true
  sleep 2
  pkill -KILL -f "${SIM_WS}/install" 2>/dev/null || true
  pkill -KILL -f "${FSD_WS}/install" 2>/dev/null || true
  pkill -KILL -f "simulator.launch.py" 2>/dev/null || true
  for pid in "${stack_pids[@]}"; do
    kill -KILL "${pid}" 2>/dev/null || true
  done
  # 清理 launch 生成的临时参数文件
  rm -f /tmp/launch_params_* 2>/dev/null || true
  exit ${code}
}
trap cleanup EXIT INT TERM

if [[ "${SMOKE}" -eq 1 ]]; then
  echo "Smoke check: waiting ${SMOKE_SECS}s for nodes to become ready..."
  sleep "${SMOKE_SECS}"
  SMOKE_TOPICS=(/sim/ground_truth /chcnav/odometry /hesai/pandar /localization/pose)
  if [[ "$(get_launch_arg_value launch_fsd true)" == true ]]; then
    SMOKE_TOPICS+=(/system/mission_state /mapping/cone_map /control/command)
  fi
  SMOKE_OK=1
  if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    echo "Smoke check failed: launch process exited early." >&2
    SMOKE_OK=0
  fi
  for topic in "${SMOKE_TOPICS[@]}"; do
    if [[ "${SMOKE_OK}" -eq 1 ]] &&
       ! timeout -k 3 15 ros2 topic echo --once --no-daemon --spin-time 3 "${topic}" >/dev/null 2>&1; then
      echo "Smoke check failed: no message on ${topic}." >&2
      SMOKE_OK=0
    fi
  done
  if [[ "${SMOKE_OK}" -eq 1 ]]; then
    RUN_STATUS="ok"
    echo "Smoke check passed."
    exit 0
  fi
  exit 1
fi

wait "${LAUNCH_PID}"
exit $?
