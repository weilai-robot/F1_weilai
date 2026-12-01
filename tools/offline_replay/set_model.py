"""Switch the active rl_walk_leg model block in rl_x1.yaml in place.

Only the uncommented (active) `model_label` / `policy_file` / `stiffness` /
`damping` lines in the `rl_walk_leg` controller are rewritten; the commented
alternative groups are left untouched. Values come from models.json.
"""
import argparse
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def fmt(values):
    doubled = list(values) + list(values)
    return '[' + ', '.join(f'{v:.1f}' for v in doubled) + ']'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--yaml', required=True)
    parser.add_argument('--model', required=True)
    options = parser.parse_args()

    models = json.loads((HERE / 'models.json').read_text(encoding='utf-8'))
    if options.model not in models:
        raise SystemExit(f'unknown model {options.model}; have {sorted(models)}')
    spec = models[options.model]

    path = Path(options.yaml)
    text = path.read_text(encoding='utf-8')
    start = text.index('  rl_walk_leg:')
    end = text.index('  rl_walk_leg_shoulder:')
    head, section, tail = text[:start], text[start:end], text[end:]

    def replace(pattern, value, count=1):
        nonlocal section
        section, hits = re.subn(pattern, value, section, flags=re.M)
        if hits != count:
            raise SystemExit(f'pattern {pattern!r} matched {hits} times (expected {count})')

    replace(r'^    model_label:.*$', f'    model_label: {options.model}')
    replace(r'^    policy_file:.*$', f'    policy_file: {spec["policy_file"]}')
    replace(r'(?m)^    stiffness:\s*\[[^\]]*\]', '    stiffness:  ' + fmt(spec['stiffness']))
    replace(r'(?m)^    damping:\s*\[[^\]]*\]', '    damping:    ' + fmt(spec['damping']))

    path.write_text(head + section + tail, encoding='utf-8')
    print(f'switched {path} -> {options.model} ({spec["route"]}, {spec["policy_file"]})')


if __name__ == '__main__':
    main()