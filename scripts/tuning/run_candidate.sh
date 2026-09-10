#!/usr/bin/env bash
# One full measurement round for the currently loaded controller configuration.
#
#   bash run_candidate.sh <label> [extra base_experiment.py args...]
#
# Assumes the Gazebo simulation (sim_up.sh) and the base velocity limiter are
# already running.  Produces:
#   $TUNING_RUN_DIR/config_snapshot/<label>/   source snapshot + hashes
#   $TUNING_RUN_DIR/data/<label>/               per-experiment CSV + metrics
#   $TUNING_RUN_DIR/data/<label>/round_manifest.json
#
# It never edits parameters itself: changing a candidate is a deliberate,
# separate edit so that each round has exactly one explained change.
set -eo pipefail
set +u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${HERE}/session_env.sh"
set -u

label="${1:?usage: run_candidate.sh <label> [extra args...]}"
shift || true

data_dir="${TUNING_RUN_DIR}/data/${label}"
mkdir -p "${data_dir}"

echo "=== [run_candidate] ${label} ==="
bash "${HERE}/snapshot_configs.sh" "${label}"

# Effective runtime values straight from the running controller, not from YAML.
{
  echo "# runtime parameter dump $(date -Is)"
  for param in wheel_separation_x wheel_separation_y wheel_radius \
               wheel_separation_x_multiplier wheel_separation_y_multiplier \
               wheel_radius_multiplier publish_rate open_loop position_feedback \
               enable_odom_tf cmd_vel_timeout; do
    value="$(timeout 15 ros2 param get /mecanum_drive_controller "${param}" 2>/dev/null | sed -r 's/\x1b\[[0-9;]*m//g' | tail -1)"
    printf 'mecanum_drive_controller.%s = %s\n' "${param}" "${value}"
  done
  for param in max_linear_x max_linear_y max_angular_z command_timeout; do
    value="$(timeout 15 ros2 param get /velocity_limiter "${param}" 2>/dev/null | sed -r 's/\x1b\[[0-9;]*m//g' | tail -1)"
    printf 'velocity_limiter.%s = %s\n' "${param}" "${value}"
  done
} >"${data_dir}/effective_params.txt"

python3 "${HERE}/base_experiment.py" \
  --out-dir "${data_dir}" \
  --tag "${label}" \
  "$@"

python3 "${HERE}/analyze_metrics.py" "${data_dir}"

python3 - "${label}" "${data_dir}" "${TUNING_RUN_DIR}" <<'PY'
import hashlib, json, subprocess, sys, time
from pathlib import Path

label, data_dir, run_dir = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
hashes = run_dir / "config_snapshot" / label / "HASHES.txt"
manifest = {
    "label": label,
    "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    "config_hashes": hashes.read_text(encoding="utf-8") if hashes.is_file() else None,
    "effective_params": (data_dir / "effective_params.txt").read_text(encoding="utf-8")
    if (data_dir / "effective_params.txt").is_file()
    else None,
    "experiments": sorted(p.name for p in data_dir.glob("*.csv")),
}
metrics = data_dir / "metrics.json"
if metrics.is_file():
    manifest["metrics_sha256"] = hashlib.sha256(metrics.read_bytes()).hexdigest()
(data_dir / "round_manifest.json").write_text(
    json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
)
print(f"[run_candidate] wrote {data_dir / 'round_manifest.json'}")
PY

echo "=== [run_candidate] ${label} done ==="
