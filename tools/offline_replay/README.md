# Offline replay acceptance (F1 100 Hz)

ControlModule-only replay used to verify the four-model deployment adaptation.

Files:
- `models.json` — the four model blocks (label, task, iteration, policy file, route gains).
- `set_model.py` — switch the active `rl_walk_leg` block in an installed `rl_x1.yaml`
  (rewrites only the uncommented `model_label/policy_file/stiffness/damping` lines).
- `replay_100hz.yaml` — AimRT runtime config loading only ControlModule over ROS2.
- `replay_feeder_100hz.py` — publishes `/joint_states`, `/imu/data`, `/cmd_vel_limiter`
  and `/zero_mode` → `/stand_mode` → `/walk_mode` → stand → walk (re-entry);
  captures `/joint_cmd`.
- `run_acceptance.sh` — loops the four models, runs the app + feeder, collects
  `walk_diag` CSVs (`diag/`) and ONNX input `.bin` (`tm/`) under `replay_out/<model>/`.
- `analyze_replay_acceptance.py` — gate checks (startup log, gain mapping, 100 Hz
  cadence, history resets, per-model diag sessions, `tm_obs_input` frame count and
  element-wise match against inputs reconstructed from the diag CSV)
  → `replay_out/acceptance_summary.json`.

Usage on the server (workspace with `build/install`, e.g. `~/F1_train/yanni/f1-deploy-r31`):

```bash
bash tools/offline_replay/run_acceptance.sh <workspace> <workspace>/tools/offline_replay
python3 tools/offline_replay/analyze_replay_acceptance.py <workspace>/replay_out
```

Long-walk cap check (single continuous walk 11.6 s): `.bin` must stop at exactly
1,000 frames (12,408,000 bytes for the 66×47 float32 window) while `walk_diag`
keeps recording past frame 1,000:

```bash
REPLAY_OUT_DIR=<workspace>/replay_out_long \
  bash tools/offline_replay/run_acceptance.sh <workspace> <workspace>/tools/offline_replay long
python3 tools/offline_replay/analyze_replay_acceptance.py <workspace>/replay_out_long --long
```

Notes:
- The feeder needs the installed ROS2 packages sourced
  (`build/install/bin/../share/{my_ros2_proto,ros2_plugin_proto,aimrt_msgs}/local_setup.bash`);
  `run_acceptance.sh` does this.
- On Ubuntu 20.04 (glibc 2.31) the prebuilt `libruckig.so` cannot load; the script
  prepends an isolated directory with the host-built same-SONAME library. Deployment
  artifacts are not modified.
- X-key constant/gear requires a physical gamepad (SDL2); it is not exercised by this
  harness — verify on the robot.