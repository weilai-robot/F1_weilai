# F1 BeyondMimic deployment

Work on branch `F1_beyondmimic`. `RLController` is retained; the new `bm_walk`
controller consumes the self-contained package in
`src/module/control_module/policy/f1_beyondmimic/`.

The bundled policy comes from TASK_20261209_819, `model_3000.pt`, SHA-256
`7ac83ee9a95c16762a67d4f6ccb3811f225cd99b0411c1fabdbb67d5c6690cbb`.
Model parameters, BFS joint order, normalization, motion, gains, scales and limits
are exported from `checkpoint["infos"]["f1_runtime"]`. The precise waist chain is
exported from the URDF whose SHA matches that checkpoint. No PD table is copied
by hand. The controller verifies package SHA-256 before loading it.

## Frames and direction

`dcu_x1.yaml` configures lumbar motor directions: left `-1`, right `+1`, yaw `+1`.
`lumbar_transmission.cc` applies these to raw position/velocity/effort before FK
and after IK. `/joint_states` and `/joint_cmd` therefore use joint coordinates;
`BeyondMimicController` must not apply the raw motor directions again.

The policy's orientation anchor is **the URDF `lumbar_pitch_link` frame**. Its
fixed URDF rotation is not the same as PartyMimic's zero-pose/base-aligned torso
IMU convention. Treating these as identical produced a failing gyro parity test.
The final implementation exports the full joint-origin/axis chain and explicitly
converts the configured IMU coordinates before computing pelvis-local gyro.

`imu_conf.sensor_coordinates: torso_zero_base_aligned` uses the existing body-DCU
convention documented in `party_mimic_dance`. `lumbar_pitch_link` is the alternate
setting for an upstream sensor already expressed in the URDF anchor frame. Do
not switch this to compensate for an unmeasured mounting error. Confirm actual
sensor orientation and encoder signs during the authorized hardware checks.

The sensor torso orientation supplies the six anchor-orientation observations;
the exact waist FK supplies the pelvis-local three-axis gyro. The first policy
sample aligns heading and fills all history slots. History is **term-major,
oldest to newest**, not four concatenated 154-element frames. The 616-element
input includes the unscaled previous raw action. Normalization is inside ONNX.

## Controller and hardware safeguards

- Host loop 1000 Hz, policy decimation20 /50 Hz; ONNX inter/intra-op threads1.
- All feedback/output mapping uses joint names. Feedback reordering is checked
  every message; duplicate, missing, stale or nonfinite required feedback fails.
- Targets follow `clamp(default + scale * raw, lower, upper)` from the package.
  The25 non-ankle joints use position PD; four parallel ankle joints use1kHz
  pure torque PD. The BM controller adds no software LPF.
- The driver retains the configured motor-space ankle virtual wall, measured
  lumbar transmission, IMU freeze protection and disabled startup IMU zeroing.
  Ankle margins in BM CSV are explicitly **joint-IK-derived motor margins**;
  the driver wall separately uses actual motor feedback.
- Measured lumbar protection is checked each host tick and latches zero PD gains
  and effort on all29 joints after the configured consecutive-limit count.
  Other feedback/tilt/inference faults latch a damped fallback. Re-entry resets
  the controller; faults never silently resume policy inference.
- Standing-to-BM handover blends the previously published command, including
  position-PD-to-pure-torque conversion for ankles. The configured handover is
  inherited from `party_mimic_dance`.
- Diagnostics are staged on policy ticks into a bounded SPSC ring; only the
  background worker formats CSV and performs file I/O. Files are under
  `./log/beyondmimic/`; dropped frames are recorded.

`bm_walk` is available in real/simulation control YAML. Enter only from `bm_stand`.
`pd_bm_stand` loads all29 joint targets and gains from the same SHA-checked package
as `bm_walk`. Both use `initial_support_index` to select the pose from `gait.bin`.
The bundled package starts from support1 (frame62). Preparation uses the PD controller's
2-second interpolation. Original `pd_stand` targets/gains remain unchanged.
Before committing a transition, fresh named joint feedback must satisfy
`max(abs(q - initial_support_pose)) <= entry_pose_tolerance_rad` (configured0.25rad). Rejection
keeps `bm_stand` active and logs the error; the first inference also rechecks it.
Button0/A publishes `/bm_stand_mode`; button1/B publishes `/zero_mode`;
button3/Y publishes `/bm_walk_mode`; LB/button4 enables velocity commands.
Existing idle/keep/stand triggers allow exit. The legacy `/walk_mode` and RL implementation
remain available. Release the velocity command to let the cyclic clock settle
to a support frame before returning with A to BM preparation. Idle/keep remain operator exits.
Walking commands are forced to zero for the first inference and during command
handover, so holding a stale stick command cannot start the gait on entry.

The controller forces lateral/yaw commands to zero and bounds forward speed by
the package. The existing joystick forward ceiling0.5 is retained as the initial
slow-speed setting. `initial_support_index` is distinct from the training
GO/STOP sampling probability. No training or model update is performed here.

## Export and verify without hardware

Install the isolated Python dependencies in `requirements.txt`. Export with the
checkpoint's exact bound URDF, not an arbitrary newer model:

```sh
python tools/beyondmimic/export_package.py --checkpoint /path/model_3000.pt \
  --urdf /path/checkpoint_bound_F1.urdf --initial-support-index 1 \
  --output src/module/control_module/policy/f1_beyondmimic
```

The exporter verifies64 ONNX/PyTorch probes at absolute error below1e-4, writes
`policy.onnx`, `gait.bin` (BMGCYC1 with F1's dynamic body count), `deploy.yaml`,
and `manifest.json`. Newline rules in `.gitattributes` preserve the package
hashes between Windows export and Linux checkout.

The original `states.csv` lacks full IMU/gyro input. Capture exact inputs using
the same original server replay and checkpoint:

```sh
python tools/beyondmimic/capture_replay_inputs.py --replay-root /path/replay_bundle \
  --checkpoint /path/model_3000.pt --protocol /path/protocol_support0.json \
  --sha256 7ac83ee9a95c16762a67d4f6ccb3811f225cd99b0411c1fabdbb67d5c6690cbb \
  --output /path/new_capture_directory
python tools/beyondmimic/run_checks.py --inputs /path/new_capture_directory/inputs.npz \
  --states /path/original/support0/states.csv
```

The checker first proves the captured physical states/actions reproduce the
supplied CSV. It separately preserves the policy's sampled feedback, then compiles
and runs the actual shared C++ kernel using deliberately reordered joint messages.
It checks all2100 frames of observations, raw actions, targets, reference clock,
torso/pelvis conversion, mixed ankle/serial actuation, zero-torque fallback,
package SHA, malformed input rejection, configured direction routing and the
actual driver lumbar/ankle kernels. The configured entry support is checked
separately from the start support of the recorded replay. Results and source hashes are in
`validation/validation.json`. Kernel tests use ONNX Runtime1.19.2.

Linux can build the standalone checkers with
`cmake -S tools/beyondmimic -B .work/offline-build` and
`cmake --build .work/offline-build`. The platform's ONNX library architecture must
match the compiler. Windows checks use an isolated Zig C++ compiler and the
ONNX Runtime1.19.2 wheel DLL. No fake ROS/AimRT headers are used to claim a full build.

## Integration status and hardware sequence

The shared C++ kernels have been compiled and executed; ONNX export and complete
support0 frame parity passed. **The complete Linux AimRT/ROS2 application has not
been compiled on the target environment, and no hardware run has been performed.**
Build the application using the repository's existing target-machine build flow,
including its ROS/AimRT dependencies, before hardware loading. The legacy simulator
scene also needs29-DOF F1 feedback and the declared torso IMU frame; adding the BM
YAML entry does not certify the existing X1 simulator scene as F1-equivalent.

The proposed hardware sequence remains pending owner operation: on the suspension
rig press B for zero, then A for `bm_stand` to interpolate into the configured support1 pose. Check
waist/ankle directions and IMU orientation; lower onto both feet and keep rig
protection while settling. Press Y for stationary `bm_walk`, then LB plus a small
forward command; release to stop. Assess controller handover and guard behavior
before ground walking with protection. Software parity does not
establish physical mounting/encoder calibration, gait acceptance or sim-to-real
equivalence. Original protected16000/17000 policies are unchanged.

Source integration: `main` c2aac09; hardware safety files from
`F1_X1method_100hz`; lifecycle/leveling and rotation utilities from
`party_mimic_dance` d8153d1; cyclic format/clock adapted from
`1_deploy_G1` `yanni-G1-walk-beyondmimic`; exact frame geometry from the
model-bound F1 URDF. Official ONNX headers are v1.19.2, commit
ffceed9d44f2f3efb9dd69fa75fea51163c91d91, with their license retained.
