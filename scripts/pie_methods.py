'''Pie chart: how the joint variables of the solved robots were found.

Counts every joint variable of every solved robot once.  A variable found in closed form counts
under the solver leaf that produced it (simultaneous eqn, algebra, arccos, ...); a variable found
by a numerical search counts in the one slice "numerical":

- one-variable path: the assumed joint (its value is searched);
- redundant path:    the free joints (chosen by the self-motion search);
- hybrid path:       every joint (damped least squares refines them all on the true arm).

Partial, unsolved and timed-out robots are left out: their variables are not part of a usable IK.
Sum-of-angles unknowns such as th_23 are left out too; only joints are counted.

A method string can carry more than the leaf (`th_4 eliminated and algebra`, `atan2(y,x),
disambiguated`, `atan2(y,x), arcsin, best ranked, atan2(y,x)`): the leaf counted is the last one
named, the one whose solutions were kept.  Leaves under 2% of the variables go into "other".

    python3 -m scripts.pie_methods ../IKBTbackground/test100_set1 -o methods.png

Records listed later override earlier ones, as in `scripts.pie_paths`.
'''

import argparse
import re
import sys

from scripts.pie_paths import COLORS as _C4, load_records, pie

# categorical colors in fixed order (validated palette); "numerical" and "other" in grays
COLORS = _C4 + ['#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
NUMERICAL, OTHER = '#7a7a7a', '#cfcfcf'
NOISE = {'disambiguated', 'best ranked', ''}


def is_sum(v):
    '''th_23, th_123: a sum of joint angles, not a joint.'''
    return re.fullmatch(r'th_\d\d+', v) is not None


def leaf(method):
    '''The solver leaf a method string ends with.'''
    s = method.rpartition(' and ')[2]          # drop 'th_4 eliminated and ', 'x2z2 transform and '
    s = s.replace('atan2(y,x)', 'atan2')        # its own comma is not a separator
    parts = [p.strip() for p in s.split(',')]
    parts = [p for p in parts if p not in NOISE]
    return parts[-1] if parts else '?'


def count_variables(robots):
    '''({leaf: n}, n_numerical, n_robots, transforms) over the solved robots.'''
    by_leaf, numerical, n, transforms = {}, 0, 0, 0
    for e in robots.values():
        if not e['status'].startswith('solved'):
            continue
        n += 1
        joints = {v: m for v, m in (e.get('methods') or {}).items() if not is_sum(v)}
        if e['branch'] == 'hybrid':
            numerical += len(joints)
            continue
        searched = []
        if e.get('onevar'):
            searched = [e['onevar']['known']]
        if e.get('redundant'):
            searched = list(e['redundant'].get('free', []))
        numerical += len(searched)
        for v, m in joints.items():
            if v in searched:
                continue
            transforms += ' and ' in m
            k = leaf(m)
            by_leaf[k] = by_leaf.get(k, 0) + 1
    return by_leaf, numerical, n, transforms


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('records', nargs='+', help='robot_tests JSON records, later ones override')
    ap.add_argument('-o', '--out', default='graphs/pie_methods.png', help='image file (.png, .pdf, .svg)')
    ap.add_argument('--title', default=None)
    ap.add_argument('--min-share', type=float, default=0.02, help='smaller leaves go into "other"')
    a = ap.parse_args()

    by_leaf, numerical, n_rob, transforms = count_variables(load_records(a.records))
    symbolic = sum(by_leaf.values())
    total = symbolic + numerical

    print(f'{n_rob} solved robots, {total} joint variables: '
          f'{symbolic} symbolic ({100 * symbolic / total:.1f}%), '
          f'{numerical} numerical ({100 * numerical / total:.1f}%)')
    ranked = sorted(by_leaf.items(), key=lambda kv: -kv[1])
    for k, c in ranked:
        print(f'  {k:20s} {c:4d}  {100 * c / total:5.1f}%')
    print(f'  {"numerical":20s} {numerical:4d}  {100 * numerical / total:5.1f}%')
    print(f'  ({transforms} of the symbolic ones came after a transform: "... eliminated and")')

    big = [(k, c) for k, c in ranked if c >= a.min_share * total][:len(COLORS)]
    small = sum(by_leaf.values()) - sum(c for _, c in big)
    rest = [k for k, _ in ranked if k not in dict(big)]
    other = rest[0] if len(rest) == 1 else 'other'
    labels = [k for k, _ in big] + ([other] if small else []) + ['numerical']
    counts = [c for _, c in big] + ([small] if small else []) + [numerical]
    colors = COLORS[:len(big)] + ([OTHER] if small else []) + [NUMERICAL]
    if not numerical:
        labels, counts, colors = labels[:-1], counts[:-1], colors[:-1]

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 6))
    pie(ax, labels, counts, colors, a.title or
        f'Joint variables by method ({n_rob} solved robots, {total} variables)\n'
        f'symbolic {100 * symbolic / total:.0f}%, numerical {100 * numerical / total:.0f}%')
    fig.tight_layout()
    fig.savefig(a.out, dpi=150, bbox_inches='tight')
    print(f'wrote {a.out}')


if __name__ == '__main__':
    sys.exit(main())
