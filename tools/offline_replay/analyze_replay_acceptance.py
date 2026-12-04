"""Analyze the four-model offline replay acceptance output.

Inputs (per <root>/replay_out/<model>/): aimrt.log, joint_cmd.csv, summary.json,
diag/*.csv, tm/*.bin.
Checks: YAML/ONNX load + startup log fields, walk_diag sessions per model, diag
inference cadence (100 Hz), gain mapping per route, zero-prefix history resets,
and tm_obs_input .bin (session log integrity gate + frame count + element-wise
match against inputs reconstructed from the independent walk_diag CSV).
A .bin is used for frame-wise alignment only when its [tm_obs_input] log line
reports a normal close with dropped=0, attempted==written and the file size
equals written x frame bytes; otherwise the session is reported INCOMPLETE.

Usage: analyze_replay_acceptance.py <root> [--long]
"""
import csv
import json
import re
import statistics
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LEG_JOINTS = [f'{side}_{seg}_joint' for side in ('left', 'right')
              for seg in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee_pitch', 'ankle_pitch', 'ankle_roll')]

# rl_x1.yaml (rl_walk_leg, 100Hz)：obs 47 × 66 帧、history_stride 2、clip 100。
# init_state/scales 与部署配置一致；改动该 yaml 时同步此处。
OBS_DIM = 47
NUM_HIST = 66
HIST_STRIDE = 2
OBS_CLIP = 100.0
LIN_SCALE = 2.0
DOF_VEL_SCALE = 0.05
ANG_SCALE = 1.0
QUAT_SCALE = 1.0
LEG_INIT = [-0.28649936, 0.0, 0.0, 0.49, -0.20350064, 0.0] * 2
FRAME_ELEMS = OBS_DIM * NUM_HIST          # 3102
FRAME_BYTES = FRAME_ELEMS * 4             # 12408
TM_MAX_FRAMES = 1000                      # 每次进入行走 10 s @ 100 Hz
# 状态切换回调按 1 s 节拍执行（实测最长延迟 ~0.97 s），加 0.3 s 交接过渡：
# 增益检查从 walk 触发后 1.3 s 起，避开过渡段。
GAIN_WINDOW_START_MARGIN = 1.3
# rl_controller 每个 .bin 会话的收尾日志（正常/异常同一行格式）。
TM_SESSION_RE = re.compile(
    r'\[tm_obs_input\] (?P<status>finished|INCOMPLETE) '
    r'file=(?P<file>\S+) session_id=(?P<session_id>\d+) '
    r'attempted=(?P<attempted>\S+) written=(?P<written>\d+) '
    r'dropped=(?P<dropped>\S+) reason=(?P<reason>\w+)')


def read_joint_csv(path):
    rows = {}
    with open(path, encoding='utf-8') as handle:
        for row in csv.DictReader(handle):
            rows.setdefault(row['joint'], []).append((float(row['t']), float(row['position']),
                                                      float(row['effort']), float(row['stiffness']),
                                                      float(row['damping'])))
    return rows


def gain_window(series, t0, t1):
    values = [(kp, kd) for t, _, _, kp, kd in series if t0 <= t <= t1]
    return values


def diag_stats(paths):
    sessions = []
    for path in paths:
        with open(path, encoding='utf-8') as handle:
            reader = csv.DictReader(handle)
            rows = list(reader)
        stamps = [int(row['timestamp_ns']) for row in rows]
        gaps = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
        modes = {row['mode'] for row in rows}
        sessions.append({'file': path.name, 'rows': len(rows), 'modes': sorted(modes),
                         'mean_gap_ms': round(statistics.fmean(gaps), 3) if gaps else None,
                         'p99_gap_ms': round(sorted(gaps)[max(0, int(0.99 * len(gaps)) - 1)], 3) if gaps else None})
    return sessions


def read_diag_rows(path):
    with open(path, encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def raw_obs_from_rows(rows):
    """从 walk_diag 列重建每个推理拍的原始 obs（47 维，未裁剪）。"""
    raw = []
    for index, row in enumerate(rows):
        vec = [float(row['phase_sin']), float(row['phase_cos']),
               float(row['cmd_linear_x']) * LIN_SCALE, float(row['cmd_linear_y']) * LIN_SCALE,
               float(row['cmd_angular_z'])]
        vec += [float(row['pos_' + name]) - LEG_INIT[i] for i, name in enumerate(LEG_JOINTS)]
        vec += [float(row['vel_' + name]) * DOF_VEL_SCALE for name in LEG_JOINTS]
        if index == 0:
            # 每会话首帧 zero-prefix reset：上一动作段清零
            vec += [0.0] * len(LEG_JOINTS)
        else:
            vec += [float(rows[index - 1]['action_' + name]) for name in LEG_JOINTS]
        vec += [float(row['base_ang_vel_x']) * ANG_SCALE,
                float(row['base_ang_vel_y']) * ANG_SCALE,
                float(row['base_ang_vel_z']) * ANG_SCALE]
        vec += [float(row['base_euler_x']) * QUAT_SCALE,
                float(row['base_euler_y']) * QUAT_SCALE,
                float(row['base_euler_z']) * QUAT_SCALE]
        raw.append(vec)
    return raw


def expected_onnx_frame(raw, k):
    """第 k 拍 ONNX 输入窗口：k-130..k 原始帧 stride=2 抽 66 帧（不足补零），再整体 clip。"""
    frame = []
    for slot in range(NUM_HIST):
        j = k - (NUM_HIST - 1 - slot) * HIST_STRIDE
        frame.extend(raw[j] if j >= 0 else [0.0] * OBS_DIM)
    return np.clip(np.asarray(frame, dtype='f8'), -OBS_CLIP, OBS_CLIP)


def tm_session_records(log_text):
    """解析 [tm_obs_input] 会话收尾日志，按 .bin 文件名索引。"""
    records = {}
    errors = []
    for line in log_text.splitlines():
        match = TM_SESSION_RE.search(line)
        if not match:
            if '[tm_obs_input] INCOMPLETE' in line:
                errors.append(line.strip())
            continue
        item = match.groupdict()
        try:
            item['attempted'] = int(item['attempted'])
            item['dropped'] = int(item['dropped'])
        except ValueError:  # record=missing 时字段为 unknown
            item['attempted'] = -1
            item['dropped'] = -1
        item['written'] = int(item['written'])
        name = Path(item['file']).name
        if name == '-':
            errors.append(f'session {item["session_id"]}: {item["status"]} without .bin (reason={item["reason"]})')
        elif name in records:
            errors.append(f'{name}: duplicate [tm_obs_input] session log line')
        else:
            records[name] = item
    return records, errors


def tm_check(directory, diag_paths, long_mode, log_text):
    bins = sorted((directory / 'tm').glob('tm_obs_input_*.bin'))
    sessions = []
    records, detail = tm_session_records(log_text)
    if len(bins) != len(diag_paths):
        detail.append(f'session count mismatch: bin={len(bins)} diag={len(diag_paths)}')
    bin_names = {path.name for path in bins}
    for name, record in records.items():
        if name not in bin_names:
            detail.append(f'{name}: {record["status"]} without .bin (reason={record["reason"]})')
    for bin_path, diag_path in zip(bins, diag_paths):
        size = bin_path.stat().st_size
        frames = size // FRAME_BYTES
        rows = read_diag_rows(diag_path)
        raw = raw_obs_from_rows(rows)
        expect_frames = min(len(rows), TM_MAX_FRAMES)
        record = records.get(bin_path.name)
        # 完整性门（与 rl_controller 收尾日志同口径）：正常关闭、无丢帧、
        # attempted==written、字节数==written×帧字节；不满足则该 .bin 不做逐帧对齐。
        integrity_ok = (
            record is not None
            and record['status'] == 'finished'
            and record['reason'] in ('session_end', 'frame_limit', 'worker_stop')
            and record['dropped'] == 0
            and record['attempted'] == record['written'] > 0
            and size == record['written'] * FRAME_BYTES
        )
        if not record:
            detail.append(f'{bin_path.name}: no [tm_obs_input] session log line')
        elif not integrity_ok:
            detail.append(f'{bin_path.name}: integrity gate failed '
                          f'(status={record["status"]}, attempted={record["attempted"]}, '
                          f'written={record["written"]}, dropped={record["dropped"]}, bytes={size})')
        count_ok = size == frames * FRAME_BYTES and frames == expect_frames and integrity_ok
        max_err = 0.0
        finite_ok = count_ok and bool(raw) and np.isfinite(np.asarray(raw, dtype='f8')).all()
        if count_ok and frames:
            data = np.fromfile(bin_path, dtype='<f4').astype('f8').reshape(frames, FRAME_ELEMS)
            finite_ok = finite_ok and np.isfinite(data).all()
            for k in range(frames):
                expected = expected_onnx_frame(raw, k)
                if not np.isfinite(data[k]).all() or not np.isfinite(expected).all():
                    finite_ok = False
                    max_err = float('inf')
                    break
                diff = float(np.max(np.abs(data[k] - expected)))
                if diff > max_err:
                    max_err = diff
        sessions.append({'file': diag_path.name, 'bin': bin_path.name, 'bytes': size,
                         'frames': frames, 'diag_rows': len(rows),
                         'expected_frames': expect_frames,
                         'status': record['status'] if record else None,
                         'reason': record['reason'] if record else None,
                         'attempted': record['attempted'] if record else None,
                         'written': record['written'] if record else None,
                         'dropped': record['dropped'] if record else None,
                         'integrity_ok': bool(integrity_ok),
                         'count_ok': bool(count_ok), 'finite_ok': bool(finite_ok),
                         'max_abs_err': round(max_err, 8)})
    if long_mode:
        # 连续行走 > 10 s：单会话 .bin 在 1000 帧收尾，walk_diag 继续记录
        cap_ok = len(bins) == 1 and bool(sessions) and \
            sessions[0]['frames'] == TM_MAX_FRAMES and sessions[0]['diag_rows'] > TM_MAX_FRAMES and \
            sessions[0]['reason'] == 'frame_limit'
    else:
        cap_ok = len(bins) >= 2 and all(s['frames'] <= TM_MAX_FRAMES for s in sessions)
    ok = bool(cap_ok) and not detail and \
        all(s['integrity_ok'] and s['count_ok'] and s['finite_ok'] and s['max_abs_err'] <= 1e-3
            for s in sessions)
    return {'pass': ok, 'long_mode': long_mode, 'cap_ok': bool(cap_ok),
            'sessions': sessions, 'detail': detail}


def inference_cadence(joint_series):
    """Times where the serial hip-pitch position target changes, in the walk windows."""
    changes = []
    last = None
    for t, pos, _, kp, _ in joint_series:
        if last is not None and pos != last:
            changes.append(t)
        last = pos
    return changes


def main():
    long_mode = '--long' in sys.argv
    args = [arg for arg in sys.argv[1:] if not arg.startswith('--')]
    root = Path(args[0]) if args else Path('./replay_out')
    models = json.loads((HERE / 'models.json').read_text(encoding='utf-8'))
    report = {}
    for model, spec in models.items():
        directory = root / model
        entry = {'model': model, 'route': spec['route'], 'checks': {}, 'result': 'pass'}
        log_text = (directory / 'aimrt.log').read_text(encoding='utf-8', errors='replace')
        policy_name = Path(spec['policy_file']).name
        label_lines = [line for line in log_text.splitlines()
                       if '[rl_model]' in line and policy_name in line]
        model_line = label_lines[-1] if label_lines else None
        resets = log_text.count('[rl_history] zero-prefix reset')
        triggered = sum('[walk_diag] triggered' in line for line in log_text.splitlines())

        startup_ok = bool(model_line) and f'label={model}' in model_line and \
            'frame_spacing_ms=20' in model_line and 'window_ms=1300' in model_line
        entry['checks']['startup_model_line'] = {'pass': startup_ok, 'line': model_line}
        entry['checks']['yaml_policy_file'] = {'pass': bool(model_line)}

        summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
        walk_windows = []
        previous = None
        for event in summary['events']:
            if previous and previous['trigger'] == '/walk_mode' and event['trigger'] == '/stand_mode':
                walk_windows.append((previous['t'], event['t']))
            previous = event
        if previous and previous['trigger'] == '/walk_mode' and summary.get('publish_window_s'):
            walk_windows.append((previous['t'], summary['publish_window_s'][1]))
        entry['walk_windows_s'] = walk_windows

        joints = read_joint_csv(directory / 'joint_cmd.csv')
        route = spec['stiffness']
        expected = {name: (0.0, 0.0) if 'ankle' in name else (route[i % 6], spec['damping'][i % 6])
                    for i, name in enumerate(LEG_JOINTS)}
        gain_errors = []
        checked = 0
        for name, (kp, kd) in expected.items():
            series = joints.get(name, [])
            for start, end in walk_windows:
                values = gain_window(series, start + GAIN_WINDOW_START_MARGIN, end - 0.05)
                for actual_kp, actual_kd in values:
                    checked += 1
                    if abs(actual_kp - kp) > 1e-6 or abs(actual_kd - kd) > 1e-6:
                        gain_errors.append((name, actual_kp, actual_kd, kp, kd))
        entry['checks']['gain_mapping'] = {'pass': checked > 0 and not gain_errors,
                                           'samples': checked, 'errors': gain_errors[:5]}

        changes = inference_cadence(joints.get('left_hip_pitch_joint', []))
        changes = [t for t in changes
                   if any(start + 0.5 <= t <= end - 0.05 for start, end in walk_windows)]
        gaps = [1000 * (b - a) for a, b in zip(changes, changes[1:]) if 0 < b - a < 0.05]
        if long_mode:
            # 长回放（~12 s）下 feeder 的 /joint_cmd 回调会丢消息，目标变化法失真；
            # 100 Hz 节拍以 walk_diag 时间戳为准（见 walk_diag 检查）。
            cadence_ok = True
        else:
            cadence_ok = bool(gaps) and 8.5 <= statistics.fmean(gaps) <= 11.5
        entry['checks']['joint_cmd_update_cadence'] = {
            'pass': cadence_ok,
            'mean_ms': round(statistics.fmean(gaps), 3) if gaps else None,
            'p99_ms': round(sorted(gaps)[max(0, int(0.99 * len(gaps)) - 1)], 3) if gaps else None,
            'changes': len(gaps)}

        diag_paths = sorted((directory / 'diag').glob(f'walk_diag_{model}_*.csv'))
        sessions = diag_stats(diag_paths)
        min_sessions = 1 if long_mode else 2  # 长回放为单次连续行走会话
        diag_ok = len(sessions) >= min_sessions and all(s['modes'] == [model] for s in sessions) and \
            all(s['mean_gap_ms'] is not None and 8.5 <= s['mean_gap_ms'] <= 11.5 for s in sessions)
        entry['checks']['walk_diag'] = {'pass': diag_ok, 'sessions': sessions, 'triggered_log': triggered}
        entry['checks']['history_resets'] = {'pass': resets >= min_sessions, 'count': resets}
        entry['checks']['tm_obs_input'] = tm_check(
            directory, diag_paths, long_mode, log_text)

        for check in entry['checks'].values():
            if not check.get('pass'):
                entry['result'] = 'fail'
        report[model] = entry

    (root / 'acceptance_summary.json').write_text(json.dumps(report, indent=1, ensure_ascii=False) + '\n',
                                                  encoding='utf-8')
    for model, entry in report.items():
        tm = entry['checks']['tm_obs_input']
        print(f"{model}: {entry['result']}  route={entry['route']}  "
              f"resets={entry['checks']['history_resets']['count']}  "
              f"diag={entry['checks']['walk_diag']['sessions']}  "
              f"tm_sessions={[s['frames'] for s in tm['sessions']]}  max_err={[s['max_abs_err'] for s in tm['sessions']]}")

    return 0 if all(entry['result'] == 'pass' for entry in report.values()) else 1


if __name__ == '__main__':
    sys.exit(main())