"""Instrument the existing MuJoCo replay without changing physics or policy.

states.csv alone lacks IMU quaternion and local gyro. Capture the exact simulator
torso IMU and actor inputs for a full observation/action/target C++ parity test.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np

ap=argparse.ArgumentParser();ap.add_argument('--replay-root',type=Path,required=True)
ap.add_argument('--checkpoint',type=Path,required=True);ap.add_argument('--protocol',type=Path,required=True)
ap.add_argument('--sha256',required=True);ap.add_argument('--output',type=Path,required=True)
a=ap.parse_args();sys.path.insert(0,str(a.replay_root/'tools'))
spec=importlib.util.spec_from_file_location('bm_replay',a.replay_root/'tools/mujoco_replay.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
saved=m.torch.load(a.checkpoint,map_location='cpu',weights_only=False);rt=saved['infos']['f1_runtime']
trace=[];state={};original_velocity=m.velocity;original_obs=m.proprioceptive_observation
original_history=m.ProprioceptiveHistoryBuffer;original_targets=m.position_targets
original_reference=m.VelocityGaitReference

def velocity(model,data,body_id,local=False):
    state['model'],state['data']=model,data
    return original_velocity(model,data,body_id,local)
class Ref(original_reference):
    def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);state['ref']=self
def observation(qref,dqref,relative,omega,q,dq,last,default):
    model,data=state['model'],state['data'];anchor=model.body(rt['anchor_body_name']).id
    ref=state['ref'];anchor_ref=rt['body_names'].index(rt['anchor_body_name'])
    qids=[model.joint(n).qposadr[0] for n in rt['joint_names']]
    trace.append({'torso':data.xquat[anchor].copy(),'actual_q':data.qpos[qids].copy(),
        'torso_w':original_velocity(model,data,anchor,True)[:3].copy(),
        'q':q.copy(),'dq':dq.copy(),'qref':qref.copy(),'dqref':dqref.copy(),
        'ref_anchor':ref.body_quat_w[0,anchor_ref].numpy().copy(),
        'pelvis_w':omega.copy(),'last':last.copy()})
    return original_obs(qref,dqref,relative,omega,q,dq,last,default)
class History(original_history):
    def push(self,frame):
        result=super().push(frame);trace[-1]['obs']=result.copy();return result
def targets(raw,runtime):
    result=original_targets(raw,runtime);trace[-1]['raw']=raw.numpy().copy();trace[-1]['target']=result.numpy().copy();return result
m.velocity=velocity;m.VelocityGaitReference=Ref;m.proprioceptive_observation=observation
m.ProprioceptiveHistoryBuffer=History;m.position_targets=targets
# Rendering is not part of policy/physics; skip video to make fixture capture cheap.
class NoRender:
    def __init__(self,*args,**kwargs):pass
    def update_scene(self,*args,**kwargs):pass
    def render(self):return np.zeros((2,2,3),dtype=np.uint8)
    def close(self):pass
class NoVideo:
    def append_data(self,*args):pass
    def close(self):pass
import imageio.v2 as imageio
imageio.get_writer=lambda *args,**kwargs:NoVideo()
m.mujoco.Renderer=NoRender
sys.argv=['mujoco_replay','--checkpoint',str(a.checkpoint),'--sha256',a.sha256,
    '--protocol',str(a.protocol),'--output',str(a.output),'--max-steps','2100']
m.main()
np.savez_compressed(a.output/'inputs.npz',**{key:np.stack([row[key] for row in trace]) for key in trace[0]})
(a.output/'input_provenance.json').write_text(json.dumps({'checkpoint_sha256':a.sha256,
    'steps':len(trace),'mujoco_version':m.mujoco.__version__,'torch_version':str(m.torch.__version__),
    'kind':'actual simulator torso IMU, pelvis gyro and Python policy inputs/outputs; no physics changes'},indent=2)+'\n')
print('INPUT_FIXTURE_SAVED',len(trace),flush=True)
