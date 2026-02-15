#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  cat <<'USAGE'
Usage: tools/capture_replay_logs.sh <input.f32> [runs] [seconds]

Examples:
  tools/capture_replay_logs.sh synthetic_smooth_v1.f32
  tools/capture_replay_logs.sh synthetic_smooth_v1.f32 3 50

Environment:
  PM_DUMMY_SDL=1   Run with SDL_AUDIODRIVER=dummy and SDL_VIDEODRIVER=dummy.
USAGE
  exit 1
fi

input_file="$1"
runs="${2:-2}"
seconds="${3:-40}"

if [[ ! -f "$input_file" ]]; then
  echo "Input file not found: $input_file" >&2
  exit 1
fi

mkdir -p logs
ts="$(date +%Y%m%d_%H%M%S)"
prefix="logs/replay_${ts}"

for i in $(seq 1 "$runs"); do
  log_file="${prefix}_run${i}.log"
  echo "[capture] run ${i}/${runs} -> ${log_file}"
  if [[ "${PM_DUMMY_SDL:-0}" == "1" ]]; then
    SDL_AUDIODRIVER=dummy SDL_VIDEODRIVER=dummy \
      /usr/bin/timeout -k 2s "${seconds}s" \
      ./build/projectmorse --input-file "$input_file" >"$log_file" 2>&1 || true
  else
    /usr/bin/timeout -k 2s "${seconds}s" \
      ./build/projectmorse --input-file "$input_file" >"$log_file" 2>&1 || true
  fi
done

echo "[capture] done. prefix: ${prefix}"
echo "[capture] decode summary:"
for i in $(seq 1 "$runs"); do
  log_file="${prefix}_run${i}.log"
  last_decode="$(rg -o "DECODE.*text='[^']*'" "$log_file" | tail -n 1 || true)"
  echo "  run ${i}: ${last_decode:-<no decode lines>}"
done
