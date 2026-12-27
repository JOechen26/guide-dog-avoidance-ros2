#!/usr/bin/env bash
# Record one complete demo run with the sqlite3 storage plugin.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

BAG_DIR="${1:-${WS_DIR}/bags/guide_dog_demo}"
if [[ -e "${BAG_DIR}" ]]; then
  echo "Bag directory already exists: ${BAG_DIR}" >&2
  echo "Choose a new path or move the old bag away first." >&2
  exit 1
fi
mkdir -p "$(dirname -- "${BAG_DIR}")"

echo "Recording all topics to ${BAG_DIR} (storage: sqlite3)."
echo "Press Ctrl+C in this terminal to finish the bag cleanly."
exec ros2 bag record --storage sqlite3 -a --include-hidden-topics -o "${BAG_DIR}"
