#!/usr/bin/env python3
"""Generate golden FK/IK vectors from Python reference kinematics for C++ parity tests."""
import json
import math
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'app'))
from kinematics import SO101Kinematics, MOTOR_NAMES

kin = SO101Kinematics()
rng = np.random.default_rng(20261231)
mins = {'arm_shoulder_pan': 738, 'arm_shoulder_lift': 947, 'arm_elbow_flex': 888, 'arm_wrist_flex': 1, 'arm_wrist_roll': 0}
maxs = {'arm_shoulder_pan': 3458, 'arm_shoulder_lift': 3396, 'arm_elbow_flex': 3102, 'arm_wrist_flex': 4072, 'arm_wrist_roll': 4095}
zero_raw = kin.estimate_zero_raw(mins, maxs)
zero_list = [zero_raw[m] for m in MOTOR_NAMES]

data = {'zeroRaw': zero_list, 'motorNames': MOTOR_NAMES, 'fkCases': [], 'ikCases': []}

# 300 FK raw->q and q->FK matrix cases
for _ in range(300):
    raw = [float(rng.uniform(950, 3150)) for _ in range(5)]
    q = kin.raw_to_q(dict(zip(MOTOR_NAMES, raw)), zero_raw)
    T = kin.forward(q)
    data['fkCases'].append({'raw': raw, 'q': q.tolist(), 'T': T.flatten().tolist()})

# 1000 IK cases: realistic perturbations around reachable configurations
for i in range(1000):
    # Sample seed within URDF limits with margin
    lo = kin.q_min_arr + 0.15
    hi = kin.q_max_arr - 0.15
    q_seed = rng.uniform(lo, hi)
    # Bias shoulder_lift/elbow to typical workspace for variety
    if i % 2 == 0:
        q_seed[1] = rng.uniform(-0.5, 1.2)
        q_seed[2] = rng.uniform(-0.2, 1.5)
    T_ref = kin.forward(q_seed)
    delta = rng.uniform(-0.05, 0.05, size=3)
    target = T_ref[:3, 3] + delta
    rot_ref = T_ref[:3, :3]
    q_out, err, ok = kin.ik(target, q_seed, rot_ref=rot_ref, pos_weight=1.0, rot_weight=0.025, damping=0.09, max_iters=10)
    data['ikCases'].append({
        'qSeed': q_seed.tolist(),
        'target': target.tolist(),
        'rotRef': rot_ref.flatten().tolist(),
        'qOut': q_out.tolist(),
        'fkTargetOut': kin.forward(q_out)[:3, 3].tolist(),
    })

out = Path(__file__).resolve().parents[1] / 'tests' / 'data' / 'ik_golden.json'
out.write_text(json.dumps(data))
print('Wrote', out, 'FK cases:', len(data['fkCases']), 'IK cases:', len(data['ikCases']))
