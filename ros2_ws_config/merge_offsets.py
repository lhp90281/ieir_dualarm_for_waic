#!/usr/bin/env python3
"""Merge left + right calibration files into joint_offsets_dual.yaml.

- left  entries get channel=1
- right entries get channel=2
- axis_sign: by default PRESERVED per joint name from the existing
  joint_offsets_dual.yaml (so you can re-calibrate angles without redoing the
  hand sign-verification). Pass --overwrite-sign to reset every sign to 1.
"""
import argparse
import yaml
import datetime
import pathlib

ws = pathlib.Path('/home/lhp/ros2_ws')

parser = argparse.ArgumentParser(
    description='Merge left + right calibration files into joint_offsets_dual.yaml.')
parser.add_argument(
    '--overwrite-sign', action='store_true',
    help='Reset every axis_sign to 1. By default the hand-verified axis_sign '
         'values in the existing joint_offsets_dual.yaml are preserved '
         '(matched by joint name).')
args = parser.parse_args()

left = yaml.safe_load((ws / 'joint_offsets_left.yaml').read_text())
right = yaml.safe_load((ws / 'joint_offsets_right.yaml').read_text())

dual_path = ws / 'joint_offsets_dual.yaml'
sign_map = {}
if not args.overwrite_sign and dual_path.exists():
    prev = yaml.safe_load(dual_path.read_text()) or {}
    sign_map = {e['name']: e.get('axis_sign', 1)
                for e in prev.get('offsets', []) if 'name' in e}


def tag(data, channel):
    out = []
    for e in data['offsets']:
        e = dict(e)
        e['channel'] = channel
        if args.overwrite_sign:
            e['axis_sign'] = 1
        else:
            e['axis_sign'] = sign_map.get(e['name'], e.get('axis_sign', 1))
        out.append(e)
    return out


left_entries = tag(left, 1)
right_entries = tag(right, 2)

if args.overwrite_sign:
    note = (
        'dual-arm merge of joint_offsets_left.yaml (channel 1) and '
        'joint_offsets_right.yaml (channel 2). axis_sign forced to 1 for all '
        'joints -- still required to be hand-verified after launch '
        '(push each joint by hand, /joint_states must move same direction); '
        'flip to -1 here for any joint that reads backwards.'
    )
else:
    note = (
        'dual-arm merge of joint_offsets_left.yaml (channel 1) and '
        'joint_offsets_right.yaml (channel 2). axis_sign preserved per joint '
        'name from the previous joint_offsets_dual.yaml (hand-verified); '
        'pass --overwrite-sign to reset all signs to 1.'
    )

merged = {
    'identified_at': datetime.datetime.now().isoformat(timespec='seconds'),
    'mode': 'hard-stop',
    'note': note,
    'offsets': left_entries + right_entries,
}

out = ws / 'joint_offsets_dual.yaml'
out.write_text(yaml.safe_dump(merged, sort_keys=False, allow_unicode=True))
print(f'merged -> {out}')
print(f'  left  entries (ch1): {len(left_entries)}')
print(f'  right entries (ch2): {len(right_entries)}')
if args.overwrite_sign:
    print('  axis_sign: reset to 1 for all joints')
else:
    print(f'  axis_sign: preserved {len(sign_map)} sign(s) from existing dual yaml')
