# F1 100 Hz ONNX export

`export_f1_equivariant_onnx.py` exports one F1 checkpoint through
`ActorCriticF1Equivariant.act_inference()` (mirror-equivariant pair averaging
included) into the deployment contract:

- input `input`  float32[1, 3102] — 66 frames × 47, oldest frame first
- output `output` float32[1, 12]
- opset 11, fixed batch 1, `input`/`output` names

It also runs a PyTorch-vs-onnxruntime comparison (random, zero and ±100 inputs),
refuses diffs above 1e-3, and writes `<onnx>.export.json` next to the model.

Example (four models of the 100 Hz deck):

```bash
python3 export_f1_equivariant_onnx.py \
  --training-root <training tree at the checkpoint's source commit> \
  --checkpoint model_6000.pt --label r14_6000 \
  --task TASK_20261130_115 --iteration 6000 \
  --out src/module/control_module/policy/rl_walk_leg_r14_6000.onnx
```

The script bootstraps the policy modules directly (the `humanoid.algo` package
`__init__` pulls wandb/isaacgym), so it runs on a plain CPU PyTorch install.
