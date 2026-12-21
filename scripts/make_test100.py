#!/usr/bin/python
#
#   make_test100.py --  write 100 random test robots to Test100Robots/
#
#       python3 -m scripts.make_test100            # write the 100 files
#       python3 -m scripts.make_test100 --check    # only list what would be written
#
#   The rules each robot meets:
#
#   - Its DH STRUCTURE differs from every robot in Robot_Models/ and from every
#     other generated robot.  The structure of a row is:  the joint type
#     (revolute, prismatic), the class of alpha (0;  +-pi/2;  a non-zero
#     multiple of pi, which counts as 0 before a revolute joint), and whether
#     a and the constant d are zero.  So an arm with alpha = 0 where another
#     has +-pi/2 is a different robot, but one that only flips the sign of a
#     pi/2 is not.
#   - Every alpha is a multiple of pi/2.  The first row's alpha_0 and a_0 are
#     0:  a non-zero value there only moves the base frame.
#   - The constant lengths (every non-zero a and d) add up to 2.0 m, each at
#     least MIN_LEN.
#   - The lengths near the tip are short:  those in the last two rows (the
#     offsets among the last three axes;  for 4 and 5 joints, the last row
#     only) add up to at most WRIST_SHARE of the total, each at least
#     WRIST_MIN_LEN.  Real arms are built this way:  the first joints position
#     a compact wrist, which sets the orientation (Craig, Introduction to
#     Robotics, chapter on mechanism design;  Pieper's 1968 thesis);  every
#     joint carries the mass of everything beyond it, so length near the tip
#     costs torque everywhere (Siciliano et al., Robotics:  Modelling,
#     Planning and Control);  and wrist offsets shrink the dexterous
#     workspace.  Of the arms in Robot_Models/, the industrial ones have no
#     wrist offsets at all, Raven-II, Panda7 and RR7 put 3 to 7 percent of
#     their length there, UR5 15.  Only the size of a length changes, not
#     whether it is zero, so the symbolic and one-variable paths see the same
#     arm;  what it changes is how near the arm is to one the hybrid path can
#     simplify.  The random draws are the same as without this rule:  the
#     tip lengths are scaled down afterwards and the others scaled up.
#   - At most one prismatic joint.
#   - Joint counts:  4 joints, 10 robots;  5, 10;  6, 60;  7, 10;  8, 10.
#   - The generic Jacobian rank m (ikbtbasics/subspace.py) is min(n, 6):  an
#     arm of 6 or fewer joints is not redundant by accident, and a 7 or 8
#     joint arm reaches every end-effector-pose direction (kr = n - 6).  The
#     exact rank and its float64 cross-check must agree.
#   - No two successive axes are co-linear:  no row after the first has alpha
#     in {0, pi} with a = 0 (Craig's convention:  row i holds alpha_{i-1} and
#     a_{i-1}, the twist and distance from axis i-1 to axis i).  Two joints
#     on one line move the hand the same way, so the arm is really one joint
#     short.
#   - No alpha = pi before a revolute joint (the row of a revolute joint has
#     alpha in {0, +-pi/2}).  alpha = pi and alpha = 0 give the same arm up to
#     the sign convention of the next joint, but pi makes the FK hold a
#     difference of angles (th_1 - th_2), which the sum-of-angles scan does not
#     turn into one variable, so such arms stall.  It also
#     keeps two arms that differ only by that convention from counting as two
#     DH structures.  The row of a prismatic joint may keep pi.
#   - joint_limits:  revolute +-0.9 pi, prismatic +-0.5 m.  Only the
#     redundant solver uses limits.
#
#   Each run makes a batch of 100 with a batch tag, 6 random hex digits, that
#   is also the random seed:  names are T<n>_<k>_<tag> (n joints, k = 001 ...
#   100), so batches never share a name, and `--tag 3fa2b1` makes that batch
#   again.  The first batch had no tag and seed 20261218 (`--seed 20261218
#   --tag ''`).
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import argparse
import contextlib
import io
import json
import os
import sys
import uuid

import numpy as np
import sympy as sp

from ikbtfunctions import ik_robots
from ikbtbasics.subspace import generic_rank

OUT_DIR = 'Test100Robots'
DOF_COUNTS = [(4, 10), (5, 10), (6, 60), (7, 10), (8, 10)]
TOTAL_LEN = 2.0            # m, sum of the non-zero constant a and d
MIN_LEN = 0.05             # m, the shortest non-zero length
WRIST_SHARE = 0.10         # the most of TOTAL_LEN in the last two rows
WRIST_MIN_LEN = 0.01       # m, the shortest non-zero length there
P_PRISMATIC = 1 / 3        # chance that a robot has one prismatic joint
ALPHAS = [('0', 0.30), ('pi/2', 0.25), ('-pi/2', 0.25), ('pi', 0.20)]
P_A = 0.45                 # chance that a (rows 2...n) is non-zero
P_D = 0.40                 # chance that a constant d is non-zero
ROT_LIMIT = 0.9 * np.pi
PRIS_LIMIT = 0.5


def alpha_class(alpha):
    '''0, 'H' (+-pi/2), 'P' (a non-zero multiple of pi), or 'X' (anything else).'''
    v = float(alpha) / (np.pi / 2)
    if abs(v - round(v)) > 1e-9:
        return 'X'
    k = int(round(v)) % 4
    return '0' if k == 0 else 'P' if k == 2 else 'H'


def signature(dh, vv, pvals, unknowns):
    '''The DH structure of an arm:  one tuple per row,
       (joint type, alpha class, a non-zero, constant d non-zero).
       Before a revolute joint, alpha = pi counts as 0:  the two differ only
       by the sign convention of that joint's angle.'''
    unk = set(unknowns)
    rows = []
    for r in range(dh.shape[0]):
        al, a, d, th = [sp.sympify(c) for c in dh.row(r)]
        if d.free_symbols & unk:
            kind = 'P'
        elif th.free_symbols & unk:
            kind = 'R'
        else:
            kind = 'F'                               # a fixed row
        val = lambda e: float(e.subs(pvals)) if not (e.free_symbols & unk) else 0.0
        ac = alpha_class(al.subs(pvals))
        rows.append((kind, '0' if kind == 'R' and ac == 'P' else ac,
                     abs(val(a)) > 1e-12,
                     kind != 'P' and abs(val(d)) > 1e-12))
    return tuple(rows)


def existing_signatures():
    '''{signature: name} for every robot in Robot_Models/.'''
    out = {}
    for name, path in ik_robots._model_files().items():
        if not path.startswith(ik_robots.MODEL_DIR):
            continue
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                _, dh, vv, _, pvals, unks, _ = ik_robots.load_model(name)
        except ik_robots.RobotModelError:
            continue
        out[signature(dh, vv, pvals, unks)] = name
    return out


def lengths(rng, k):
    '''k lengths, each >= MIN_LEN, that add up to TOTAL_LEN, in mm steps.'''
    w = rng.dirichlet(np.full(k, 2.0))
    v = np.round(MIN_LEN + (TOTAL_LEN - MIN_LEN * k) * w, 3)
    v[-1] = round(TOTAL_LEN - v[:-1].sum(), 3)
    return [float(x) for x in v]


def tip_rows(n):
    '''The 1-based DH rows whose lengths count as near the tip.'''
    return {n - 1, n} if n >= 6 else {n}


def taper(pvals, n):
    '''Scale the lengths in tip_rows(n) down to WRIST_SHARE of TOTAL_LEN at
       most (each at least WRIST_MIN_LEN), and the others up to fill the
       rest, in mm steps.  Row of a cell (Craig):  a_k is in row k + 1,
       d_k in row k.  Unchanged if every length or none is near the tip.'''
    row = lambda c: int(c[2:]) + (1 if c[0] == 'a' else 0)
    tip = [c for c in pvals if row(c) in tip_rows(n)]
    arm = [c for c in pvals if c not in tip]
    w_sum = sum(pvals[c] for c in tip)
    if not tip or not arm or w_sum <= WRIST_SHARE * TOTAL_LEN:
        return pvals
    out = dict(pvals)
    k = WRIST_SHARE * TOTAL_LEN / w_sum
    for c in tip:
        out[c] = max(WRIST_MIN_LEN, np.floor(pvals[c] * k * 1000) / 1000)   # down:  stay within
    rest = round(TOTAL_LEN - sum(out[c] for c in tip), 3)
    k = rest / sum(pvals[c] for c in arm)
    for c in arm:
        out[c] = round(pvals[c] * k, 3)
    out[arm[-1]] = round(rest - sum(out[c] for c in arm[:-1]), 3)
    return out


def candidate(rng, n):
    '''One random arm of n joints, as a robot-file dict (no name yet).'''
    pris = int(rng.integers(n)) if rng.random() < P_PRISMATIC else None
    dh, unknowns, cells = [], [], []
    for i in range(1, n + 1):
        allowed = [(p, w) for p, w in ALPHAS
                   if not (p == 'pi' and i - 1 != pris)]
        names = [p for p, _ in allowed]
        probs = np.array([w for _, w in allowed]) / sum(w for _, w in allowed)
        alpha = '0' if i == 1 else names[rng.choice(len(names), p=probs)]
        a = f'a_{i-1}' if i > 1 and rng.random() < P_A else '0'
        if i - 1 == pris:
            d, th = f'd_{i}', '0'
            unknowns.append(d)
        else:
            d = f'd_{i}' if rng.random() < P_D else '0'
            th = f'th_{i}'
            unknowns.append(th)
        dh.append([alpha, a, d, th])
        cells += [c for c in (a, d) if c != '0' and c not in unknowns]
    if len(cells) < 2:
        return None
    pvals = taper(dict(zip(cells, lengths(rng, len(cells)))), n)
    limits = [[-PRIS_LIMIT, PRIS_LIMIT] if u.startswith('d_') else
              [-round(ROT_LIMIT, 6), round(ROT_LIMIT, 6)] for u in unknowns]
    return {'dh': dh, 'vv': [0 if i - 1 == pris else 1 for i in range(1, n + 1)],
            'unknowns': unknowns, 'params': sorted(pvals, key=lambda s: (s[0], int(s[2:]))),
            'pvals': pvals, 'joint_limits': limits, 'prismatic': pris}


def colinear_rows(c):
    '''Rows (1-based, after the first) whose alpha is 0 or pi and whose a is 0:
       their axis lies on the previous row's axis.'''
    return [i for i, (al, a, _, _) in enumerate(c['dh'], start=1)
            if i > 1 and a == '0' and alpha_class(sp.sympify(al)) in ('0', 'P')]


def as_sympy(c):
    dh = sp.Matrix([[ik_robots._expr(x) for x in row] for row in c['dh']])
    pvals = {sp.Symbol(k): v for k, v in c['pvals'].items()}
    return dh, pvals, [sp.Symbol(u) for u in c['unknowns']]


def make_all(seed, tag):
    rng = np.random.default_rng(seed)
    taken = existing_signatures()
    robots, k, tries = [], 0, 0
    for n, count in DOF_COUNTS:
        made = 0
        while made < count:
            tries += 1
            c = candidate(rng, n)
            if c is None:
                continue
            if colinear_rows(c):
                continue
            dh, pvals, unks = as_sympy(c)
            sig = signature(dh, c['vv'], pvals, unks)
            if sig in taken:
                continue
            r = generic_rank(dh, c['vv'], pvals, unks)
            if r['m'] != min(n, 6) or r['float_m'] != r['m']:
                continue                 # rank-deficient, or the two ranks disagree
            k += 1
            made += 1
            name = f'T{n}_{k:03d}' + (f'_{tag}' if tag else '')
            taken[sig] = name
            pris = c.pop('prismatic')
            kind = ('one prismatic joint (joint %d)' % (pris + 1)) if pris is not None \
                else 'all revolute'
            model = {'name': name,
                     'notes': [f'Generated test robot:  {n} joints, {kind}, '
                               f'generic rank m = {r["m"]}, kr = {r["kr"]}.',
                               f'scripts/make_test100.py, batch {tag or "(none)"}, seed {seed}.  Its DH structure '
                               'matches no robot in Robot_Models/ and no other generated one.',
                               'Lengths in meters;  the non-zero a and d add up to 2.0 m.'],
                     **c}
            robots.append(model)
            if k % 10 == 0:
                print(f'{k}% complete', flush=True)
    return robots, tries


def write_json(model, path):
    '''One robot file, a DH row per line like the hand-written ones.'''
    lines = ['{']
    keys = ['name', 'notes', 'dh', 'vv', 'unknowns', 'params', 'pvals', 'joint_limits']
    for i, key in enumerate(keys):
        end = ',' if i < len(keys) - 1 else ''
        v = model[key]
        if key in ('dh', 'joint_limits'):
            rows = ',\n'.join('    ' + json.dumps(r) for r in v)
            lines.append(f'  "{key}": [\n{rows}\n  ]{end}')
        else:
            lines.append(f'  "{key}": {json.dumps(v)}{end}')
    lines.append('}')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Write 100 random test robots to Test100Robots/.')
    ap.add_argument('--check', action='store_true', help='list, write nothing')
    ap.add_argument('--tag', default=uuid.uuid4().hex[:6],
                    help='batch tag, hex (default:  a new random one)')
    ap.add_argument('--seed', type=int, help='random seed (default:  the tag as a hex number)')
    a = ap.parse_args(argv)
    seed = a.seed if a.seed is not None else int(a.tag, 16)
    robots, tries = make_all(seed, a.tag)
    print(f'batch {a.tag or "(none)"}, seed {seed}')
    print(f'{len(robots)} robots from {tries} random candidates')
    if a.check:
        for m in robots:
            print(m['name'], m['notes'][0])
        return 0
    os.makedirs(OUT_DIR, exist_ok=True)
    for m in robots:
        write_json(m, os.path.join(OUT_DIR, m['name'] + '.json'))
    print(f'wrote {len(robots)} files to {OUT_DIR}/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
