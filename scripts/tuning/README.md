# Chassis / simulation tuning toolkit

Scripts used to audit, measure, calibrate and re-verify the ROSbot XL chassis in
the Gazebo Fortress simulation.  They are meant to be re-runnable for the next
tuning goal without re-deriving anything.

Every script sources `session_env.sh` first, so all processes in one experiment
share the same ROS domain, Gazebo partition and run directory.

## One-time environment notes (this machine)

* `session_env.sh` raises the CycloneDDS auto participant index
  (`cyclonedds_tuning.xml`).  Without it, the ~15 nodes of one simulation launch
  exhaust the default index space and later nodes abort with
  *"Failed to find a free participant index"*.
* Run data lives under `tuning_runs/<run_id>/`, **not** `/tmp`: this shell
  sandbox gives every invocation a private `/tmp`, so files there do not
  survive between commands.
* `prepare_world.py` writes the chassis-tuning world used by all experiments.
  The unmodified world loads the Gazebo `Sensors` system plugin, whose ogre2
  render-engine initialisation segfaults the server on this machine (see the
  script docstring and the tuning report).

## Typical loop

```bash
cd /home/steno/husarion_rosbot_ws
source src/vector_rosbot_control_project/scripts/tuning/session_env.sh

# 1. simulation (long lived) - Gazebo server + GUI, chassis-tuning world
bash src/vector_rosbot_control_project/scripts/tuning/sim_up.sh \
     gz_headless_mode:=false rviz:=false        # run as a background job

# 2. readiness gate with hard deadlines
bash src/vector_rosbot_control_project/scripts/tuning/wait_ready.sh

# 3. safety limiter, i.e. the standalone BASE session
ros2 launch vector_rosbot_base_control base_control.launch.py use_sim_time:=true

# 4. one measurement round for whatever configuration is currently loaded
bash src/vector_rosbot_control_project/scripts/tuning/run_candidate.sh <label> \
     --start-pose=-2.28,4.06,0 \
     --plan src/vector_rosbot_control_project/scripts/tuning/plan_default.json

# 5. system identification from the recorded data
python3 src/vector_rosbot_control_project/scripts/tuning/identify_kinematics.py \
     tuning_runs/<run_id>/data/<label>

# 6. per-round and cross-round comparison against the acceptance targets
python3 src/vector_rosbot_control_project/scripts/tuning/analyze_metrics.py  <round_dir>
python3 src/vector_rosbot_control_project/scripts/tuning/compare_rounds.py \
     baseline=tuning_runs/<run_id>/data/baseline best=tuning_runs/<run_id>/data/<label>
```

Changing a parameter is always a separate, logged edit:

```bash
python3 .../param_edit.py show <file> <dotted.path>
python3 .../param_edit.py set  <file> <dotted.path> <value> \
        --reason "why" --log tuning_runs/<run_id>/config_snapshot/changes.json
```

Restart the simulation afterwards: `controllers.yaml` and the URDF are read by
the `gz_ros2_control` plugin at spawn time, so a disk edit alone changes nothing
about a running system.

## Files

| Script | Purpose |
|---|---|
| `session_env.sh` | shared env: ROS overlay, domain, partitions, run dir, DDS profile |
| `cyclonedds_tuning.xml` | raises the CycloneDDS participant-index space |
| `prepare_world.py` | writes the chassis-tuning world (Sensors plugin removed) |
| `sim_up.sh` / `sim_down.sh` | start / stop exactly this run's simulation |
| `wait_ready.sh` | readiness gate: clock, topics, rates, controller state |
| `snapshot_configs.sh` | byte copies + sha256 + git state of every config under test |
| `param_edit.py` | comment-preserving YAML edit with an audit log |
| `base_experiment.py` | scripted chassis experiments + CSV/JSON recording |
| `analyze_metrics.py` | CSV -> metrics table/JSON |
| `identify_kinematics.py` | effective wheel radius / half-separation identification |
| `compare_rounds.py` | baseline vs candidate vs best, checked against targets |
| `run_candidate.sh` | one complete round (snapshot + params + run + analyse) |
| `nav_regression.py` | sends Nav2 goals and scores them against Gazebo truth |
| `nav_up.sh` | starts AMCL + Nav2 + one limiter for the navigation regression |
| `rollback.sh` | restores the reviewed files from a baseline snapshot |
| `map_clearance.py` | free-space/clearance check used to pick safe test poses |
| `scan_yaw_audit.py` | per-scan yaw consistency of `/scan` vs a truth-pose map raycast |
| `capture_window.py` | capture an X11/XWayland window (RViz, Gazebo GUI) to PNG |
| `plan_*.json` | named experiment matrices (default, sweep, probe, final, nav) |

## Adding an experiment

`base_experiment.py` takes a JSON list; one entry per experiment:

```json
{"name": "fwd_010", "cmd": {"vx": 0.1, "vy": 0.0, "wz": 0.0},
 "hold": 6.0, "tail": 3.0, "idle": 2.0, "settle": 4.0,
 "teleport": true, "stop_publishing": false,
 "start_pose": {"x": -3.28, "y": 2.06, "yaw": 0.0}}
```

* `hold`/`tail`/`idle`/`settle` are simulated seconds.
* `teleport: false` chains experiments into one continuous path (used for the
  closed-loop rectangle).
* `stop_publishing: true` stops publishing during the stop phase only, which is
  how the limiter/controller watchdog is measured.
* `start_pose` overrides `--start-pose` for a single experiment.

## Safe test area

`map_clearance.py` verified the chassis test pose: map `(-2.28, 4.06)`
(world `(-3.28, 2.06)`) has ≥1.5 m of free space in every direction, so the
0.6 m straight runs and full 360° rotations in the matrix stay clear of walls.
