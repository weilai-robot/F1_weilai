"""Export an F1 checkpoint to a self-contained, normalized ONNX/BMGCYC1 package.

All policy/joint/reference parameters come from infos.f1_runtime, never the current
training checkout or a manually maintained joint table. No robot connection.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import math
import xml.etree.ElementTree as ET

import numpy as np
import onnx
import onnxruntime as ort
import torch
from torch import nn
import yaml


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class RuntimeActor(nn.Module):
    """Exact RuntimeActor normalization and ELU MLP from the F1 training exporter."""
    def __init__(self, saved):
        super().__init__()
        state, rt = saved['model_state_dict'], saved['infos']['f1_runtime']
        spec = rt['actor_observation_contract']
        if (rt['format'] != 'f1_beyondmimic_runtime_v1' or spec['dimension'] != 616
                or spec['history_length'] != 4 or spec['frame_dimension'] != 154
                or spec['history_layout'] != 'term_major_oldest_to_newest'
                or spec['term_dimensions'] != [58, 6, 3, 29, 29, 29]
                or spec['terms'] != ['command','motion_anchor_ori_b','base_ang_vel','joint_pos','joint_vel','actions']):
            raise ValueError('Unsupported F1 actor contract')
        ids = sorted(int(k.split('.')[1]) for k in state if re.fullmatch(r'actor\.\d+\.weight', k))
        layers = []
        for i, number in enumerate(ids):
            w, b = state[f'actor.{number}.weight'], state[f'actor.{number}.bias']
            layer = nn.Linear(w.shape[1], w.shape[0])
            layer.weight.data.copy_(w); layer.bias.data.copy_(b)
            layers.append(layer)
            if i+1 < len(ids): layers.append(nn.ELU())
        if not layers or layers[0].in_features != 616 or layers[-1].out_features != 29:
            raise ValueError('Invalid actor shape')
        self.actor = nn.Sequential(*layers)
        if rt['actor_obs_normalization'] is not True or rt['normalizer_epsilon'] <= 0:
            raise ValueError('Normalized actor required')
        self.eps = float(rt['normalizer_epsilon'])
        self.register_buffer('mean', state['actor_obs_normalizer._mean'].clone())
        self.register_buffer('std', state['actor_obs_normalizer._std'].clone())
        if self.mean.numel()!=616 or self.std.numel()!=616 or (self.std < 0).any():
            raise ValueError('Invalid normalizer')
        if any(not torch.isfinite(v).all() for v in self.state_dict().values()):
            raise ValueError('Nonfinite actor')

    def forward(self, obs):
        return self.actor((obs-self.mean)/(self.std+self.eps))


def array(value):
    return np.asarray(value.detach().cpu() if torch.is_tensor(value) else value, dtype=np.float32)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--checkpoint',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--urdf',type=Path,required=True,help='Exact checkpoint-bound URDF for torso/pelvis FK')
    ap.add_argument('--initial-support-index',type=int,default=1,help='Gait support slot used by both BM stand and walk')
    args=ap.parse_args()
    saved=torch.load(args.checkpoint,map_location='cpu',weights_only=False)
    rt=saved['infos']['f1_runtime']; ctrl=rt['control']; motion=rt['motion']
    if digest(args.urdf)!=rt['urdf_sha256']:raise ValueError('URDF does not match checkpoint binding')
    robot=ET.parse(args.urdf).getroot();waist=[]
    for axis in ['yaw','roll','pitch']:
        name='lumbar_'+axis+'_joint';joint=robot.find(f"joint[@name='{name}']")
        if joint is None:raise ValueError('Missing lumbar chain')
        waist.append({'name':name,'origin_rpy':[float(x) for x in joint.find('origin').get('rpy','0 0 0').split()],
            'axis':[float(x) for x in joint.find('axis').get('xyz').split()]})
    names=rt['joint_names']
    if len(names)!=29 or len(set(names))!=29 or rt['anchor_body_name']!='lumbar_pitch_link':
        raise ValueError('Invalid F1 joint/anchor contract')
    if rt['action_processing']!='default_plus_scaled_raw_then_urdf_hard_clip_v1':
        raise ValueError('Unsupported action processing')
    args.output.mkdir(parents=True,exist_ok=True)
    policy=RuntimeActor(saved).eval()
    model=args.output/'policy.onnx'
    torch.onnx.export(policy,torch.zeros(1,616),str(model),input_names=['obs'],
        output_names=['actions'],opset_version=17,dynamo=False)
    onnx.checker.check_model(onnx.load(str(model)))
    options=ort.SessionOptions();options.inter_op_num_threads=1;options.intra_op_num_threads=1
    session=ort.InferenceSession(str(model),sess_options=options,providers=['CPUExecutionProvider'])
    assert session.get_inputs()[0].shape==[1,616] and session.get_outputs()[0].shape==[1,29]
    gen=torch.Generator().manual_seed(17)
    probes=torch.randn(64,616,generator=gen)*policy.std+policy.mean
    with torch.inference_mode(): expected=policy(probes).numpy()
    actual=np.concatenate([session.run(None,{'obs':v[None].numpy()})[0] for v in probes])
    error=float(np.max(np.abs(actual-expected)))
    if not np.isfinite(actual).all() or error>=1e-4:raise ValueError(f'ONNX parity failed: {error}')
    q,dq=array(motion['joint_pos']),array(motion['joint_vel'])
    pos,quat=array(motion['body_pos_w']),array(motion['body_quat_w'])
    frames,joints=q.shape; bodies=pos.shape[1]
    if dq.shape!=q.shape or quat.shape!=(frames,bodies,4) or pos.shape!=(frames,bodies,3):
        raise ValueError('Motion shape mismatch')
    if bodies!=len(rt['body_names']):raise ValueError('Motion body order not explicit')
    supports=np.asarray(motion['support_frames'],dtype='<u4').reshape(-1)
    if not 0<=args.initial_support_index<len(supports):
        raise ValueError('Initial support index is not in the checkpoint gait')
    limits=array(rt['command_limits'])
    if limits.shape!=(3,2) or np.any(limits[1:]!=0):raise ValueError('Forward-only contract required')
    fps_values=array(motion['fps']).reshape(-1)
    if not np.all(fps_values==fps_values[0]):raise ValueError('Inconsistent motion fps')
    nominal_values=array(motion['nominal_reference_speed_mps']).reshape(-1)
    if not np.all(nominal_values==nominal_values[0]):raise ValueError('Inconsistent nominal speed')
    nominal=float(nominal_values[0])
    dt=float(rt['policy_dt']);fps=float(fps_values[0])
    if abs(dt-0.02)>1e-7 or abs(fps*dt-1)>1e-6:raise ValueError('Expected50Hz')
    records=np.concatenate([q,dq,pos.reshape(frames,-1),quat.reshape(frames,-1)],axis=1).astype('<f4')
    if not np.isfinite(records).all():raise ValueError('Nonfinite gait')
    with (args.output/'gait.bin').open('wb') as f:
        f.write(struct.pack('<8s4I4f6f',b'BMGCYC1\0',frames,joints,bodies,len(supports),dt,fps,
            nominal,float(rt['phase_acceleration']),*limits.ravel()))
        f.write(supports.tobytes());f.write(records.tobytes())
    cfg={'format':'f1_beyondmimic_deploy_v1','joint_names':names,'body_names':rt['body_names'],
        'anchor_body_name':rt['anchor_body_name'],'anchor_body_index':rt['body_names'].index(rt['anchor_body_name']),
        'actor_observation_contract':rt['actor_observation_contract'],'policy_dt':dt,
        'command_limits':limits.tolist(),'phase_acceleration':float(rt['phase_acceleration']),
        'nominal_reference_speed_mps':nominal,
        'support_frames':supports.tolist(),'frames':frames,'fps':fps,
        'initial_support_index':args.initial_support_index,
        'policy_file':'policy.onnx','gait_file':'gait.bin','checkpoint_iteration':int(saved['iter']),
        'checkpoint_sha256':digest(args.checkpoint),'reference_sha256':rt['reference_sha256'],
        'urdf_sha256':rt['urdf_sha256'],'software_lpf':False,
        'waist_chain':waist,
        'normalization':'embedded_in_onnx','onnx_inter_op_threads':1,'onnx_intra_op_threads':1}
    for key in ['default_joint_pos','action_scale','kp','pd_kd','joint_lower','joint_upper']:
        v=array(ctrl[key])
        if v.shape!=(29,) or not np.isfinite(v).all():raise ValueError('Invalid control array '+key)
        cfg[key]=v.tolist()
    if np.any(np.array(cfg['joint_lower'])>=cfg['joint_upper']):raise ValueError('Invalid limits')
    (args.output/'deploy.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False,allow_unicode=True),encoding='utf-8',newline='\n')
    manifest={'format':'f1_beyondmimic_package_v1','checkpoint_iteration':int(saved['iter']),
        'checkpoint_sha256':digest(args.checkpoint),'source_exporter_sha256':digest(__file__),
        'onnxruntime_version':ort.__version__,'torch_version':str(torch.__version__),
        'onnx_parity':{'probes':64,'max_abs_error':error,'threshold':1e-4,'passed':True},
        'hardware_validation':False,'files':{n:digest(args.output/n) for n in ['policy.onnx','gait.bin','deploy.yaml']}}
    (args.output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps({'iteration':int(saved['iter']),'frames':frames,'bodies':bodies,'onnx_max_abs_error':error}))


if __name__=='__main__':main()
