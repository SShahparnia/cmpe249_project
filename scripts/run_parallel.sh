#!/usr/bin/env bash
# Run one schedule as N parallel batches on this sim machine (Blocks P / Q only).
#
#   python3 scripts/make_schedule.py --block Q --poses 15 --seed 7 --machines ubuntu-0,ubuntu-1,ubuntu-2
#   bash scripts/run_parallel.sh configs/schedules/Q.csv ubuntu 3
#
# Slot k runs the rows assigned to machine <prefix>-k, on ROS_DOMAIN_ID 49+k and Gazebo
# partition eb_slot<k> (scripts/run_batch.py --slot), so the sims never see each other.
# Each slot writes logs/slot<k>.out; all slots share logs/batch_<date>.log (lines tagged
# [slot k]). Ctrl-C stops every slot; run_batch.py / run.py shut their runs down cleanly.
#
# Not for Block E: energy runs must run alone (one sim, one planner, quiet board).
# Check after a parallel batch that each manifest's `rtf` stays near 1 (scripts/status.py).
set -euo pipefail

if [[ $# -lt 3 ]]; then
  echo "usage: $0 <schedule.csv> <machine-prefix> <n-slots> [-- run.py args]" >&2
  exit 1
fi
SCHED="$1"; PREFIX="$2"; N="$3"; shift 3
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PYTHON:-$REPO/.venv/bin/python}"
[[ -x "$PY" ]] || PY=python3
mkdir -p "$REPO/logs"

if [[ "$(basename "$SCHED")" == E* ]]; then
  echo "refusing: Block E runs must not run in parallel" >&2
  exit 1
fi

pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  wait
}
trap cleanup INT TERM

for ((k = 0; k < N; k++)); do
  "$PY" "$REPO/scripts/run_batch.py" "$SCHED" --machine "$PREFIX-$k" --slot "$k" "$@" \
    > "$REPO/logs/slot$k.out" 2>&1 &
  pids+=("$!")
  echo "slot $k: machine $PREFIX-$k, pid $!, log logs/slot$k.out"
  sleep 20   # stagger the Gazebo starts
done

rc=0
for p in "${pids[@]}"; do wait "$p" || rc=$?; done
echo "all $N slots finished (exit $rc)"
exit "$rc"
