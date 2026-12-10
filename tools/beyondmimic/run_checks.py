"""Compile and run the real deployment kernel/driver checks without robot access."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import yaml

ROOT=Path(__file__).resolve().parents[2]
CONTROL=ROOT/'src/module/control_module'
DRIVER=ROOT/'src/module/dcu_driver_module'
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def run(args,env=None):
    p=subprocess.run([str(x) for x in args],capture_output=True,encoding='utf-8',env=env,timeout=240)
    if p.returncode:raise RuntimeError(p.stdout+'\n'+p.stderr)
    return p.stdout

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--inputs',type=Path,required=True);ap.add_argument('--states',type=Path,required=True)
    ap.add_argument('--package',type=Path,default=CONTROL/'policy/f1_beyondmimic')
    ap.add_argument('--work',type=Path,default=ROOT/'.work')
    a=ap.parse_args();a.work.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((a.package/'manifest.json').read_text(encoding='utf-8-sig'))
    for name,digest in manifest['files'].items():
        if sha(a.package/name)!=digest:raise ValueError('Package SHA mismatch: '+name)
    if sha(ROOT/'tools/beyondmimic/export_package.py')!=manifest['source_exporter_sha256']:
        raise ValueError('Re-export with the current exporter before validation')
    fixture=a.work/'fixture.bin'
    identity=json.loads(run([sys.executable,ROOT/'tools/beyondmimic/make_fixture.py',
        '--inputs',a.inputs,'--states',a.states,'--package',a.package,'--output',fixture]))
    package=yaml.safe_load((a.package/'deploy.yaml').read_text(encoding='utf-8-sig'))
    support_frames=package['support_frames']
    initial_support=package['initial_support_index']
    assert 0<=initial_support<len(support_frames)
    replay_support=support_frames.index(identity['first_reference_frame'])
    if shutil.which('c++'):compiler=[shutil.which('c++')]
    else:
        import ziglang
        z=Path(ziglang.__file__).parent/('zig.exe' if os.name=='nt' else 'zig')
        compiler=[z,'c++']
        if os.name=='nt':compiler+=['-target','x86_64-windows-gnu']
    env={**os.environ,'ZIG_GLOBAL_CACHE_DIR':str(a.work/'zig-global'),'ZIG_LOCAL_CACHE_DIR':str(a.work/'zig-local')}
    flags=['-std=c++17','-O2','-fno-fast-math','-ffp-contract=off',
        '-I'+str(CONTROL/'include'),'-I'+str(CONTROL/'third_party/include'),'-I'+str(DRIVER/'include')]
    ext='.exe' if os.name=='nt' else ''
    offline=a.work/('offline_check'+ext)
    link=[] if os.name=='nt' else ['-L'+str(CONTROL/'third_party/lib'),'-lonnxruntime','-Wl,-rpath,'+str(CONTROL/'third_party/lib')]
    run([*compiler,*flags,ROOT/'tools/beyondmimic/offline_check.cc',*link,'-o',offline],env)
    args=[offline,fixture,a.package/'gait.bin',a.package/'policy.onnx',initial_support,replay_support]
    if os.name=='nt':
        import onnxruntime
        args.append(Path(onnxruntime.__file__).parent/'capi/onnxruntime.dll')
    parity=json.loads(run(args))
    for key,name in [('gait_sha256','gait.bin'),('policy_sha256','policy.onnx')]:
        if parity[key]!=manifest['files'][name]:raise ValueError('C++ SHA256 differs from hashlib')
    trans=a.work/('transmission_check'+ext)
    run([*compiler,*flags,ROOT/'tools/beyondmimic/transmission_check.cc',DRIVER/'src/lumbar_kinematics.cc','-o',trans],env)
    cfg=yaml.safe_load((DRIVER/'cfg/dcu_x1.yaml').read_text(encoding='utf-8-sig'))
    t=next(t for t in cfg['transmission'] if t['name']=='lumbar_parallel_trans')
    yaw=next(t for t in cfg['transmission'] if t['name']=='lumbar_yaw_trans')
    g=cfg['ankle_motor_boundary_guard']
    parameters=[t['direction_left'],t['direction_right'],yaw['direction'],g['margin_rad'],
        g['damping_nm_per_rad_s'],g['max_brake_effort_nm'],g['stiffness_nm_per_rad'],g['max_spring_effort_nm']]
    transmission=json.loads(run([trans,fixture,*map(str,parameters)]))
    for name in ['rl_x1.yaml','rl_x1_sim.yaml']:
        config=yaml.safe_load((CONTROL/'cfg'/name).read_text(encoding='utf-8-sig'))
        assert config['control_frequecy']==1000
        assert config['robot_states']['bm_walk']['controllers']==['bm_walk']
        assert config['robot_states']['bm_walk']['pre_states']==['bm_stand']
        stand=config['robot_states']['bm_stand']
        assert stand['trigger_topic']=='/bm_stand_mode' and stand['controllers']==['pd_bm_stand']
        assert stand['pre_states']==['zero','bm_walk']
        for state in ['idle','keep','zero']:assert 'bm_stand' in config['robot_states'][state]['pre_states']
        assert config['controllers']['pd_bm_stand']['package_dir']==config['controllers']['bm_walk']['package_dir']
        # Existing conventional stand remains available without modifying its PD targets/gains.
        prior=yaml.safe_load(run(['git','-C',ROOT,'show','9b074ee:src/module/control_module/cfg/'+name]))
        assert config['controllers']['pd_stand']==prior['controllers']['pd_stand']
        for state in ['stand','idle','keep']:assert 'bm_walk' in config['robot_states'][state]['pre_states']
        bm=config['controllers']['bm_walk']
        assert bm['decimation']==20 and bm['lumbar_safety_conf']['enabled']
        assert bm['entry_pose_tolerance_rad']==.25
        assert bm['imu_conf']['sensor_coordinates']=='torso_zero_base_aligned'
    joy=yaml.safe_load((ROOT/'src/module/joy_stick_module/cfg/joy_x1.yaml').read_text(encoding='utf-8-sig'))
    topics={item['topic_name']:item['buttons'] for item in joy['float_pubs']}
    assert topics['/bm_stand_mode']==[0] and topics['/zero_mode']==[1] and topics['/bm_walk_mode']==[3]
    assert parity['initial_support_index']==initial_support
    assert parity['initial_support_frame']==support_frames[initial_support] and parity['entry_guard_passed']
    assert cfg['apply_imu_offset_on_start'] is False and cfg['imu_freeze_timeout_ms']==100
    assert cfg['ankle_motor_boundary_guard']['enabled']
    report={'format':'f1_beyondmimic_offline_validation_v1','checkpoint_sha256':manifest['checkpoint_sha256'],
        'package_files':manifest['files'],'onnx_parity':manifest['onnx_parity'],'original_csv_identity':identity,
        'cpp_frame_parity':parity,'configured_transmission_checks':transmission,
        'inputs_sha256':sha(a.inputs),'states_csv_sha256':sha(a.states),'config_wiring_passed':True,
        'full_AimRT_ROS2_application_build':'not_run_requires_target_Linux_environment',
        'hardware_test':'not_run','physical_encoder_direction_and_IMU_mount_validation':'pending_hardware',
        'passed':True}
    sources=[*list((CONTROL/'include/control_module').glob('beyond_mimic*.h')),
        *list((CONTROL/'src').glob('beyond_mimic*.cc')),CONTROL/'src/control_module.cc',
        CONTROL/'include/control_module/control_module.h',
        CONTROL/'include/control_module/controller_base.h',CONTROL/'include/control_module/state_machine.h',
        CONTROL/'CMakeLists.txt',DRIVER/'src/lumbar_transmission.cc',
        DRIVER/'src/lumbar_kinematics.cc',DRIVER/'cfg/dcu_x1.yaml',
        CONTROL/'cfg/rl_x1.yaml',CONTROL/'cfg/rl_x1_sim.yaml',ROOT/'src/module/joy_stick_module/cfg/joy_x1.yaml',
        *list((ROOT/'tools/beyondmimic').glob('*.py')),*list((ROOT/'tools/beyondmimic').glob('*.cc'))]
    report['sources']={p.relative_to(ROOT).as_posix():sha(p) for p in sorted(sources)}
    out=ROOT/'tools/beyondmimic/validation';out.mkdir(exist_ok=True)
    (out/'validation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(report['cpp_frame_parity'],indent=2));print('ALL_OFFLINE_CHECKS_PASSED')

if __name__=='__main__':main()
