#!/usr/bin/env bash
# Optional advanced-1 experiment: record one probe source with two QoS profiles.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

DURATION="${1:-10}"
RATE="${2:-200.0}"
WORDS="${3:-2048}"

if ! [[ "${DURATION}" =~ ^[1-9][0-9]*$ ]]; then
  echo "duration must be a positive integer number of seconds" >&2
  exit 1
fi
if ! [[ "${RATE}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "rate_hz must be a positive number" >&2
  exit 1
fi
if ! [[ "${WORDS}" =~ ^[0-9]+$ ]] || (( WORDS < 2 )); then
  echo "payload_words must be an integer >= 2" >&2
  exit 1
fi
RATE="$(printf '%.1f' "${RATE}")"

OUT="${WS_DIR}/bags/qos_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT}"
echo "Experiment output: ${OUT}"
echo "duration=${DURATION}s rate=${RATE}Hz payload_words=${WORDS}"

# Give both recorders time to discover the source, then let them finalize.
TOTAL=$((DURATION + 6))
timeout --signal=INT --kill-after=5s "${TOTAL}s" \
  ros2 bag record --storage sqlite3 -o "${OUT}/reliable" \
  --qos-profile-overrides-path "${SCRIPT_DIR}/qos_reliable.yaml" \
  --topics /qos_probe >"${OUT}/reliable_record.log" 2>&1 &
REL_PID=$!

timeout --signal=INT --kill-after=5s "${TOTAL}s" \
  ros2 bag record --storage sqlite3 -o "${OUT}/best_effort" \
  --qos-profile-overrides-path "${SCRIPT_DIR}/qos_best_effort.yaml" \
  --topics /qos_probe >"${OUT}/best_effort_record.log" 2>&1 &
BEST_PID=$!

sleep 2
timeout --signal=INT --kill-after=5s "${DURATION}s" \
  python3 "${SCRIPT_DIR}/qos_probe.py" --ros-args \
  -p rate_hz:="${RATE}" -p payload_words:="${WORDS}" \
  >"${OUT}/probe.log" 2>&1 &
PROBE_PID=$!

wait "${PROBE_PID}" || true
wait "${REL_PID}" || true
wait "${BEST_PID}" || true

if [[ ! -d "${OUT}/reliable" || ! -d "${OUT}/best_effort" ]]; then
  echo "A recorder did not create its bag. Logs:" >&2
  tail -n 8 "${OUT}/reliable_record.log" "${OUT}/best_effort_record.log" >&2 || true
  exit 1
fi

python3 "${SCRIPT_DIR}/qos_report.py" \
  "${OUT}/reliable" "${OUT}/best_effort" | tee "${OUT}/result.txt"
