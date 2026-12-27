#!/usr/bin/env bash
# Replay a recorded demo with simulated time; stop live nodes before using it.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

BAG_DIR="${1:-${WS_DIR}/bags/guide_dog_demo}"
if [[ ! -d "${BAG_DIR}" ]]; then
  echo "Bag directory not found: ${BAG_DIR}" >&2
  exit 1
fi

echo "Replaying ${BAG_DIR} with --clock (storage: sqlite3)."
exec ros2 bag play --storage sqlite3 "${BAG_DIR}" --clock 100.0
