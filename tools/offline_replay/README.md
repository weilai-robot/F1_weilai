# Offline replay acceptance (F1 100 Hz)

ControlModule-only replay used to verify the F1 deployment models.

Files:
- `models.json` — the model blocks (label, task, iteration, policy file, route gains).
- `set_model.py` — switch the active `rl_walk_leg` block in an installed `rl_x1.yaml`
  (rewrites only the uncommented `model_label/policy_file/stiffness/damping` lines).
- `replay_100hz.yaml` — AimRT runtime config loading only ControlModule over ROS2.
- `replay_feeder_100hz.py` — publishes `/joint_states`, `/imu/data`, `/cmd_vel_limiter`
  and `/zero_mode` → `/stand_mode` → `/walk_mode` → stand → walk (re-entry);
  captures `/joint_cmd`.
- `run_acceptance.sh` — loops the registered models, runs the app + feeder, collects
  `walk_diag` CSVs (`diag/`) and ONNX input `.bin` (`tm/`) under `replay_out/<model>/`.
- `analyze_replay_acceptance.py` — gate checks (startup log, gain mapping, 100 Hz
  inference and 1 kHz log cadence, history resets, per-model diag sessions, `tm_obs_input` session-log
  integrity gate, frame count and element-wise match against inputs reconstructed
  from the diag CSV) → `replay_out/acceptance_summary.json`.

Usage on the server (workspace with `build/install`, e.g. `~/F1_train/yanni/f1-deploy-r31`):

```bash
bash tools/offline_replay/run_acceptance.sh <workspace> <workspace>/tools/offline_replay
python3 tools/offline_replay/analyze_replay_acceptance.py <workspace>/replay_out
```

Long-walk cap check (single continuous walk 11.6 s): `.bin` must stop at exactly
10,000 frames (124,080,000 bytes for the 66×47 float32 window) while `walk_diag`
keeps recording past frame 10,000:

```bash
REPLAY_OUT_DIR=<workspace>/replay_out_long \
  bash tools/offline_replay/run_acceptance.sh <workspace> <workspace>/tools/offline_replay long
python3 tools/offline_replay/analyze_replay_acceptance.py <workspace>/replay_out_long --long
```

The 1 kHz CSV and BIN share a timestamp at the start of each walking session.
CSV `sample_index` counts control ticks and `policy_inference=1` marks a new
100 Hz ONNX input. Between inferences the BIN repeats the latest ONNX input
byte for byte. Existing inference-only logs remain readable by the analyzer.

`tm_obs_input` integrity gate: the controller writes one session line per `.bin`,
e.g. `[tm_obs_input] finished file=... session_id=3 attempted=160 written=160
dropped=0 reason=session_end`. A `.bin` is used for frame-wise alignment only when
that line is `finished`, `dropped=0`, `attempted==written`, and the file size is
`written × 12408` bytes. Drops, write/flush errors and open failures are logged as
`INCOMPLETE` and fail the gate. A session with no accepted frames reports
`reason=no_frames`. If the session-end queue backs up, a session that cannot
reserve a slot skips recording and reports `reason=session_queue_full`.
The analyzer writes the report and exits nonzero if any model fails.

Fault injection for the failure paths (default off):
- `F1_TM_TEST_STALL_MS=<ms>` pauses `.bin` draining before the first file open of
  each session (walk_diag keeps recording), reproducing drops-before-open /
  drops-at-cap; the session must then be reported `INCOMPLETE`.
- In an isolated replay tree, a regular file at `test_logs/data_csv/t_m`
  reproduces `open_failed`.

Notes:
- The feeder needs the installed ROS2 packages sourced
  (`build/install/bin/../share/{my_ros2_proto,ros2_plugin_proto,aimrt_msgs}/local_setup.bash`);
  `run_acceptance.sh` does this.
- On Ubuntu 20.04 (glibc 2.31) the prebuilt `libruckig.so` cannot load; the script
  prepends an isolated directory with the host-built same-SONAME library. Deployment
  artifacts are not modified.
- X-key constant/gear requires a physical gamepad (SDL2); it is not exercised by this
  harness — verify on the robot.