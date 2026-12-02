#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [[ ! -x ".venv/bin/python" ]]; then
  echo "Venv not found at: $ROOT/.venv"
  echo "Run: bash scripts/Install.sh"
  exit 1
fi

# Keep the CPU at full speed while balancing.
# The default governor ("ondemand") lowers the clock when the Pi looks idle, which
# happens when running headless over SSH (no preview window keeping it busy).
# A slower CPU means slower ball detection -> delayed control -> poor balancing.
# Set BALLBOT_PERF=0 to skip. Resets to the default on reboot.
if [[ "${BALLBOT_PERF:-1}" != "0" ]]; then
  GOV_FILES=(/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor)
  if [[ -e "${GOV_FILES[0]}" ]]; then
    CUR="$(cat "${GOV_FILES[0]}")"
    if [[ "$CUR" != "performance" ]]; then
      if echo performance | sudo -n tee "${GOV_FILES[@]}" >/dev/null 2>&1; then
        echo "[PERF] CPU governor: $CUR -> performance"
      else
        echo "[PERF] Could not set CPU governor to 'performance' (needs sudo). Currently: $CUR"
        echo "[PERF] Run once:  echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor"
      fi
    fi
  fi
fi

export PYTHONPATH="$ROOT/src"
exec "$ROOT/.venv/bin/python" -m ballbot.runtime.main "$@"
