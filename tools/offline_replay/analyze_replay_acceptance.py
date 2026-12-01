"""Analyze the four-model offline replay acceptance output.

Inputs (per <root>/replay_out/<model>/): aimrt.log, joint_cmd.csv, summary.json, diag/*.csv.
Checks: YAML/ONNX load + startup log fields, walk_diag sessions per model, diag
inference cadence (100 Hz), gain mapping per route, zero-prefix history resets.
"""
import csv
import json
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LEG_JOINTS = [f'{side}_{seg}_joint' for side in ('left', 'right')
              for seg in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee_pitch', 'ankle_pitch', 'ankle_roll')]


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
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('./replay_out')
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
                values = gain_window(series, start + 0.5, end - 0.05)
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
        cadence_ok = bool(gaps) and 8.5 <= statistics.fmean(gaps) <= 11.5
        entry['checks']['joint_cmd_update_cadence'] = {
            'pass': cadence_ok,
            'mean_ms': round(statistics.fmean(gaps), 3) if gaps else None,
            'p99_ms': round(sorted(gaps)[max(0, int(0.99 * len(gaps)) - 1)], 3) if gaps else None,
            'changes': len(gaps)}

        diag_paths = sorted((directory / 'diag').glob(f'walk_diag_{model}_*.csv'))
        sessions = diag_stats(diag_paths)
        diag_ok = len(sessions) >= 2 and all(s['modes'] == [model] for s in sessions) and \
            all(s['mean_gap_ms'] is not None and 8.5 <= s['mean_gap_ms'] <= 11.5 for s in sessions)
        entry['checks']['walk_diag'] = {'pass': diag_ok, 'sessions': sessions, 'triggered_log': triggered}
        entry['checks']['history_resets'] = {'pass': resets >= 2, 'count': resets}

        for check in entry['checks'].values():
            if not check.get('pass'):
                entry['result'] = 'fail'
        report[model] = entry

    (root / 'acceptance_summary.json').write_text(json.dumps(report, indent=1, ensure_ascii=False) + '\n',
                                                  encoding='utf-8')
    for model, entry in report.items():
        print(f"{model}: {entry['result']}  route={entry['route']}  "
              f"resets={entry['checks']['history_resets']['count']}  "
              f"diag={entry['checks']['walk_diag']['sessions']}")


if __name__ == '__main__':
    main()