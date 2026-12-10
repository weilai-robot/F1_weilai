"""Combine exact MuJoCo actor input captures with its matching states.csv clock."""
import argparse
import csv
import json
from pathlib import Path
import struct
import numpy as np
import yaml

ap=argparse.ArgumentParser();ap.add_argument('--inputs',type=Path,required=True)
ap.add_argument('--states',type=Path,required=True);ap.add_argument('--package',type=Path,required=True)
ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
cfg=yaml.safe_load((a.package/'deploy.yaml').read_text(encoding='utf-8'))
with a.states.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
with np.load(a.inputs,allow_pickle=False) as archive:
    trace={key:archive[key] for key in archive.files}
n=len(trace['obs']);assert n==len(rows)
names=cfg['joint_names']
csv_q=np.array([[float(row['q:'+name]) for name in names] for row in rows],dtype=np.float32)
csv_actions=np.array([[float(row['raw_action:'+name]) for name in names] for row in rows],dtype=np.float32)
q_error=float(np.max(np.abs(csv_q-trace['actual_q'])))
action_error=float(np.max(np.abs(csv_actions-trace['raw'])))
if max(q_error,action_error)>=1e-6:raise ValueError('Trace does not reproduce the supplied states.csv')
def write(f,value,dtype):f.write(np.asarray(value,dtype=dtype).tobytes())
with a.output.open('wb') as f:
    f.write(struct.pack('<8s2I3I',b'BMFIX1\0\0',n,cfg['anchor_body_index'],
        *[names.index('lumbar_'+axis+'_joint') for axis in ['yaw','roll','pitch']]))
    for key in ['default_joint_pos','action_scale','kp','pd_kd','joint_lower','joint_upper']:write(f,cfg[key],'<f4')
    for joint in cfg['waist_chain']:
        write(f,joint['origin_rpy'],'<f8');write(f,joint['axis'],'<f8')
    for name in names:
        b=name.encode();f.write(struct.pack('<H',len(b)));f.write(b)
    for i,row in enumerate(rows):
        for key in ['torso','torso_w']:write(f,trace[key][i],'<f8')
        for key in ['q','dq','qref','dqref']:write(f,trace[key][i],'<f4')
        for key in ['ref_anchor','pelvis_w']:write(f,trace[key][i],'<f8')
        for key in ['obs','raw','target']:write(f,trace[key][i],'<f4')
        write(f,[float(row['command_vx']),row['walk_enabled'].lower()=='true',float(row['phase']),float(row['reference_rate'])],'<f4')
print(json.dumps({'frames':n,'first_reference_frame':float(rows[0]['phase']),
    'original_csv_q_max_abs_error':q_error,'original_csv_action_max_abs_error':action_error}))
