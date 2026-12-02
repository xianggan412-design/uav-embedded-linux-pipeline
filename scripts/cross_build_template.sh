#!/usr/bin/env bash
# Desensitized ARM64 CMake cross-compilation template with CMakeCache path drift detection.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="${WORKSPACE_ROOT:-$(cd "${SCRIPT_DIR}/.." && pwd)}"
BUILD_ROOT="${BUILD_ROOT:-${WORKSPACE_ROOT}/build/arm64}"
TOOLCHAIN_FILE="${TOOLCHAIN_FILE:-/opt/toolchains/aarch64-linux-clang.cmake}"
SYSROOT="${SYSROOT:-/opt/toolchains/aarch64-sysroot}"
CACHE_FILE="${BUILD_ROOT}/CMakeCache.txt"

RECONFIGURE=0
if [ "${1:-}" = "--reconfigure" ]; then
  RECONFIGURE=1
  shift
fi

read_cache_home_dir() {
  local cache="$1"
  if [ -f "${cache}" ]; then
    sed -n 's#^CMAKE_HOME_DIRECTORY:INTERNAL=##p' "${cache}" | head -n 1
  fi
}

if [ ! -f "${TOOLCHAIN_FILE}" ]; then
  echo "[ERROR] Toolchain file not found: ${TOOLCHAIN_FILE}"
  echo "Set TOOLCHAIN_FILE and SYSROOT environment variables for your ARM64 SDK."
  exit 1
fi

if [ ! -d "${SYSROOT}" ]; then
  echo "[ERROR] Sysroot directory not found: ${SYSROOT}"
  exit 1
fi

mkdir -p "${BUILD_ROOT}"

# Auto-detect relocated workspace paths in stale CMakeCache.txt to prevent subtle build breaks.
if [ -f "${CACHE_FILE}" ]; then
  cached_home="$(read_cache_home_dir "${CACHE_FILE}")"
  if [ -n "${cached_home}" ] && [ "${cached_home}" != "${WORKSPACE_ROOT}" ]; then
    echo "[INFO] Detected relocated CMake cache (${cached_home} -> ${WORKSPACE_ROOT}); cleaning cache."
    rm -rf "${BUILD_ROOT}/CMakeCache.txt" "${BUILD_ROOT}/CMakeFiles"
    RECONFIGURE=1
  fi
fi

if [ "${RECONFIGURE}" -eq 1 ] || [ ! -f "${BUILD_ROOT}/Makefile" ]; then
  cmake -S "${WORKSPACE_ROOT}" -B "${BUILD_ROOT}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
    -DCMAKE_SYSROOT="${SYSROOT}"
fi

jobs="$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
if [ "$#" -eq 0 ]; then
  cmake --build "${BUILD_ROOT}" -j"${jobs}"
else
  cmake --build "${BUILD_ROOT}" -j"${jobs}" --target "$@"
fi
