"""Export one F1 100Hz checkpoint to ONNX through ActorCriticF1Equivariant.act_inference.

The exported graph contains the mirror-equivariant pair averaging, so the C++
deployment feeds a single (1, 3102) observation window (66 frames x 47), oldest
frame first, and receives (1, 12) joint actions.

Contract (matches the existing deployment ONNX binaries):
  input name  "input",  float32[1, 3102]
  output name "output", float32[1, 12]
  opset 11, fixed batch 1

Example:
  python export_f1_equivariant_onnx.py \
      --training-root <training tree at the checkpoint's source commit> \
      --checkpoint <model_XXXX.pt> --label r14_6000 \
      --task TASK_20261130_115 --iteration 6000 \
      --out <repo>/src/module/control_module/policy/rl_walk_leg_r14_6000.onnx
"""
import argparse
import hashlib
import json
import sys
import types
from pathlib import Path

import numpy as np


def bootstrap_policy_modules(training_root: Path):
    """Import the policy modules without executing humanoid.algo.__init__ (it pulls wandb)."""
    root = training_root / 'humanoid'
    for name, path in (
        ('humanoid', root),
        ('humanoid.algo', root / 'algo'),
        ('humanoid.algo.ppo', root / 'algo' / 'ppo'),
    ):
        module = types.ModuleType(name)
        module.__path__ = [str(path)]
        sys.modules[name] = module
    sys.path.insert(0, str(training_root))


def build_policy():
    from humanoid.algo.ppo.actor_critic_f1_equivariant import ActorCriticF1Equivariant

    return ActorCriticF1Equivariant(
        num_short_obs=5 * 47,
        num_proprio_obs=47,
        num_critic_obs=3 * 73,
        num_actions=12,
        mirror_commands_scale=[2.0, 2.0, 1.0],
        mirror_stand_threshold=0.05,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[768, 256, 128],
        state_estimator_hidden_dims=[256, 128, 64],
        kernel_size=[6, 4],
        filter_size=[32, 16],
        stride_size=[3, 2],
        lh_output_dim=64,
        in_channels=66,
        init_noise_std=1.0,
    )


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--training-root', required=True)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--label', required=True, help='e.g. r11_6000')
    parser.add_argument('--task', required=True, help='platform task id, e.g. TASK_20261130_115')
    parser.add_argument('--iteration', type=int, required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--opset', type=int, default=11)
    parser.add_argument('--verify-samples', type=int, default=32)
    options = parser.parse_args()

    training_root = Path(options.training_root).resolve()
    checkpoint = Path(options.checkpoint).resolve()
    out_path = Path(options.out).resolve()
    ckpt_sha = sha256(checkpoint)

    bootstrap_policy_modules(training_root)
    import torch

    torch.manual_seed(0)
    np.random.seed(0)
    policy = build_policy()
    saved = torch.load(str(checkpoint), map_location='cpu')
    state = saved['model_state_dict'] if 'model_state_dict' in saved else saved
    policy.load_state_dict(state, strict=True)
    policy.eval()
    iteration = int(saved.get('iter', -1))
    if iteration != options.iteration:
        raise SystemExit(f'checkpoint iter {iteration} != --iteration {options.iteration}')

    class ExportedPolicy(torch.nn.Module):
        def __init__(self, inner):
            super().__init__()
            self.inner = inner

        def forward(self, obs):
            return self.inner.act_inference(obs)

    exported = ExportedPolicy(policy).eval()
    example = torch.zeros(1, 3102, dtype=torch.float32)
    with torch.inference_mode():
        reference = exported(example)
    if tuple(reference.shape) != (1, 12):
        raise SystemExit(f'unexpected output shape {tuple(reference.shape)}')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        exported,
        (example,),
        str(out_path),
        export_params=True,
        opset_version=options.opset,
        do_constant_folding=True,
        input_names=['input'],
        output_names=['output'],
        dynamic_axes=None,
    )

    import onnx
    import onnxruntime as ort

    model = onnx.load(str(out_path))
    meta = {
        'label': options.label,
        'task': options.task,
        'iteration': str(options.iteration),
        'checkpoint_sha256': ckpt_sha,
        'torch_version': torch.__version__,
        'opset': str(options.opset),
        'input': 'input[1,3102] frame-major oldest->newest, 66 frames x 47',
        'output': 'output[1,12]',
    }
    for key, value in meta.items():
        entry = model.metadata_props.add()
        entry.key = key
        entry.value = value
    onnx.checker.check_model(model)
    onnx.save(model, str(out_path))

    session = ort.InferenceSession(str(out_path), providers=['CPUExecutionProvider'])
    inputs = [np.zeros((1, 3102), dtype=np.float32)]
    rng = np.random.default_rng(0)
    inputs += [rng.normal(0.0, 0.5, (1, 3102)).astype(np.float32)
               for _ in range(options.verify_samples)]
    inputs += [np.full((1, 3102), 100.0, dtype=np.float32),
               np.full((1, 3102), -100.0, dtype=np.float32)]
    max_abs = 0.0
    max_rel = 0.0
    with torch.inference_mode():
        for sample in inputs:
            torch_out = exported(torch.from_numpy(sample)).numpy()
            ort_out = session.run(None, {'input': sample})[0]
            abs_diff = np.abs(torch_out - ort_out)
            max_abs = max(max_abs, float(abs_diff.max()))
            max_rel = max(max_rel, float((abs_diff / np.maximum(1.0, np.abs(torch_out))).max()))
    # float32 导出图在 CPU/GPU 与 ORT 的舍入级差异；动作量级 ~0.5，
    # 1e-3 上限对应 <0.2% 相对偏差，属于数值等价。
    if max_abs > 1e-3:
        raise SystemExit(f'ONNX != PyTorch: max abs diff {max_abs}')

    report = {
        'label': options.label,
        'task': options.task,
        'iteration': options.iteration,
        'checkpoint': str(checkpoint),
        'checkpoint_sha256': ckpt_sha,
        'onnx': str(out_path),
        'onnx_sha256': sha256(out_path),
        'onnx_bytes': out_path.stat().st_size,
        'opset': options.opset,
        'torch_version': torch.__version__,
        'onnx_runtime_version': ort.__version__,
        'verify_samples': len(inputs),
        'max_abs_diff_torch_vs_onnx': max_abs,
        'max_rel_diff_scaled': max_rel,
    }
    report_path = out_path.with_suffix('.export.json')
    report_path.write_text(json.dumps(report, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()