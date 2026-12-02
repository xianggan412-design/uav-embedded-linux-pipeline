#!/usr/bin/env bash
# Desensitized reverse-order process-group shutdown script paired with service_launcher.sh.

set -u

STATE_ROOT="${UAV_STATE_ROOT:-/var/run/uav_runtime}"
PID_DIR="${STATE_ROOT}/pid"

# Stop in reverse dependency order: planner -> perception -> command gateway -> telemetry logger
SERVICES=(
  "planner_node"
  "lidar_perception"
  "command_server"
  "telemetry_client"
)

is_running() {
  local pid="$1"
  [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null
}

stop_service() {
  local key="$1"
  local pid_file="${PID_DIR}/${key}.pid"

  if [ ! -f "${pid_file}" ]; then
    echo "[SKIP] ${key}: no PID file"
    return 0
  fi

  local pid
  pid="$(cat "${pid_file}" 2>/dev/null || true)"
  if ! is_running "${pid}"; then
    echo "[CLEAN] ${key}: stale PID file removed"
    rm -f "${pid_file}"
    return 0
  fi

  echo "[STOP] Sending SIGTERM to process group -${pid} (${key})..."
  kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true

  local i
  for i in 1 2 3 4 5; do
    if ! is_running "${pid}"; then
      rm -f "${pid_file}"
      echo "[OK] ${key} stopped cleanly"
      return 0
    fi
    sleep 1
  done

  echo "[WARN] ${key} did not exit in 5s; escalating to SIGKILL"
  kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
  rm -f "${pid_file}"
}

main() {
  local key
  for key in "${SERVICES[@]}"; do
    stop_service "${key}"
  done
  echo "[OK] Shutdown sequence complete."
}

main "$@"
