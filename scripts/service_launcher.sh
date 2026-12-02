#!/usr/bin/env bash
# Desensitized transactional multi-service launcher template for embedded Linux.
# Key patterns:
#   1. Idempotent 802.1Q VLAN IP check via iproute2
#   2. Process-group isolation via setsid (PGID == PID)
#   3. PID liveness check via kill -0 to prevent duplicate startup
#   4. Atomic rollback via `trap cleanup_partial_start EXIT` sending SIGTERM/SIGKILL to -PGID

set -u

APP_ROOT="${1:-/opt/uav_runtime/app}"
RUN_DIR="${APP_ROOT}/bin"
STATE_ROOT="${UAV_STATE_ROOT:-/var/run/uav_runtime}"
PID_DIR="${STATE_ROOT}/pid"
LOG_DIR="${STATE_ROOT}/log"
LINK_IFACE="${UAV_LINK_IFACE:-eth0.12}"
LINK_ADDR="${UAV_LINK_ADDR:-192.0.2.10/24}"  # RFC 5737 documentation subnet example

SERVICES=(
  "telemetry_client_run.sh"
  "command_server_run.sh"
  "lidar_perception_run.sh"
  "planner_node_run.sh"
)

started_pids=()

service_key() {
  local script_name="$1"
  echo "${script_name%_run.sh}"
}

is_running() {
  local pid="$1"
  [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null
}

stop_pid_group() {
  local pid="$1"
  if ! is_running "${pid}"; then
    return 0
  fi

  # Signal the entire process group (-pid) created by setsid so child binaries exit too.
  kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true

  local i
  for i in 1 2 3 4 5; do
    if ! is_running "${pid}"; then
      return 0
    fi
    sleep 1
  done

  kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
}

cleanup_partial_start() {
  local pid
  if [ "${#started_pids[@]}" -eq 0 ]; then
    return 0
  fi

  echo "[ROLLBACK] Partial startup failure detected; reclaiming started process groups..."
  for pid in "${started_pids[@]}"; do
    stop_pid_group "${pid}"
  done
  rm -f "${PID_DIR}"/*.pid 2>/dev/null || true
}

ensure_link_addr() {
  if ! command -v ip >/dev/null 2>&1; then
    echo "[WARN] iproute2 not installed; skipping VLAN check."
    return 0
  fi

  if ! ip link show "${LINK_IFACE}" >/dev/null 2>&1; then
    echo "[ERROR] Network interface not found: ${LINK_IFACE}"
    exit 1
  fi

  if ip addr show dev "${LINK_IFACE}" | grep -Fq "inet ${LINK_ADDR}"; then
    echo "[OK] Interface address already present: ${LINK_IFACE} -> ${LINK_ADDR}"
    return 0
  fi

  echo "[INFO] Configuring VLAN address: ip addr add ${LINK_ADDR} dev ${LINK_IFACE}"
  ip addr add "${LINK_ADDR}" dev "${LINK_IFACE}"
}

ensure_not_running() {
  local script_name key pid_file pid has_running=0
  for script_name in "${SERVICES[@]}"; do
    key="$(service_key "${script_name}")"
    pid_file="${PID_DIR}/${key}.pid"
    if [ ! -f "${pid_file}" ]; then
      continue
    fi
    pid="$(cat "${pid_file}" 2>/dev/null || true)"
    if is_running "${pid}"; then
      echo "[ERROR] ${key} is already running (PID: ${pid})"
      has_running=1
    else
      rm -f "${pid_file}"
    fi
  done

  if [ "${has_running}" -ne 0 ]; then
    echo "[ERROR] Run service_stopper.sh before starting again."
    exit 1
  fi
}

start_one() {
  local script_name="$1"
  local key log_file pid_file pid

  key="$(service_key "${script_name}")"
  log_file="${LOG_DIR}/${key}.log"
  pid_file="${PID_DIR}/${key}.pid"

  nohup setsid bash -lc "cd \"${RUN_DIR}\" && ./${script_name}" >"${log_file}" 2>&1 </dev/null &
  pid=$!

  echo "${pid}" >"${pid_file}"
  started_pids+=("${pid}")

  sleep 2
  if is_running "${pid}"; then
    echo "[OK] Started ${key} (PGID/PID: ${pid}, log: ${log_file})"
    return 0
  fi

  echo "[ERROR] Failed to start ${key}; tailing last 30 log lines:"
  tail -n 30 "${log_file}" 2>/dev/null || true
  rm -f "${pid_file}"
  return 1
}

main() {
  if [ "$(id -u)" -ne 0 ]; then
    echo "[ERROR] Please run as root (e.g., sudo $0)"
    exit 1
  fi

  if [ ! -d "${RUN_DIR}" ]; then
    echo "[ERROR] Runtime directory missing: ${RUN_DIR}"
    exit 1
  fi

  mkdir -p "${PID_DIR}" "${LOG_DIR}"
  ensure_link_addr
  ensure_not_running

  # Enable transactional rollback until every dependent service passes health check.
  trap cleanup_partial_start EXIT

  local script_name
  for script_name in "${SERVICES[@]}"; do
    if [ ! -x "${RUN_DIR}/${script_name}" ]; then
      echo "[ERROR] Missing executable script: ${RUN_DIR}/${script_name}"
      exit 1
    fi
    if ! start_one "${script_name}"; then
      exit 1
    fi
    sleep 1
  done

  trap - EXIT
  echo "[OK] All services started cleanly. PID dir: ${PID_DIR}"
}

main "$@"
