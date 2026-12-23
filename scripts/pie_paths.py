'''Pie chart: how a set of robots came out, by solution path.

Reads one or more test-run records (the JSON that `scripts.robot_tests -o` writes) and counts
each robot once, by the path that solved it (symbolic, one-variable, hybrid, redundant), or as
partial, unsolved or timeout.  A solved robot whose closed-loop check found a flaw goes into
its own slice, solved* (see STAR_NOTE).  When a robot appears in several records the LAST one wins, so a
re-run of the timeouts, listed after the main run, replaces those robots' entries:

    python3 -m scripts.pie_paths ../IKBTbackground/test100_set1 -o paths.png

A folder stands for every record under it, oldest first (so re-runs override the main run).

It also prints the counts as a table.  With --by-dof it draws one pie per number of joints
(4, 5, ... 8) instead, since a test-robot set need not hold the same number of each:

    python3 -m scripts.pie_paths ../IKBTbackground/test100_set* --by-dof
'''

import argparse
import json
import re
import sys

# categorical colors, fixed order (validated palette); failures in grays so the
# solved paths stand out
COLORS = ['#257de0', '#f47230', '#00b894', '#f2a600']
GRAYS = ['#7a7a7a', '#a6a6a6', '#cfcfcf', '#e6e6e6']

PATHS = [('solved', 'symbolic'), ('solved (onevar)', 'one-variable'),
         ('solved (hybrid)', 'hybrid'), ('solved (redundant)', 'redundant')]


def record_files(paths):
    '''The JSON records to read, in order.  A folder stands for every *.json under it whose
       top level has 'robots', oldest file first, so a later re-run overrides the main run.'''
    import glob
    import os
    files = []
    for p in paths:
        if os.path.isdir(p):
            found = [f for f in glob.glob(os.path.join(p, '**', '*.json'), recursive=True)
                     if 'robots' in json.load(open(f))]
            files += sorted(found, key=os.path.getmtime)
        elif os.path.exists(p):
            files.append(p)
        else:
            sys.exit(f'{p}: no such file or folder')
    if not files:
        sys.exit(f'no test-run records (robot_tests JSON) in {" ".join(paths)}')
    return files


def load_records(paths):
    '''{robot name: its entry}, the last record listing a robot winning.  A folder with a
       robots/ subfolder (a saved test-robot set) counts only the robots whose files are there,
       so other runs stored beside it (the 35-robot run) are left out.'''
    import glob
    import os
    members = set()
    for p in paths:
        members |= {os.path.basename(f)[:-5] for f in glob.glob(os.path.join(p, 'robots', '*.json'))}
    robots = {}
    for p in record_files(paths):
        r = json.load(open(p))['robots']
        entries = [e for e in (r.values() if isinstance(r, dict) else r)
                   if not members or e['name'] in members]
        if entries:
            print(f'  read {len(entries):3d} robots from {p}')
        for e in entries:
            robots[e['name']] = e
    return robots


STAR = 'solved*'
STAR_NOTE = ('solved*: solved, and the caller gets only valid joint-solution-vectors, but the '
             'closed-loop check\nfound a flaw in the math (a spurious branch of the closed form, '
             'a non-optimal optimum,\nor a missed joint-solution-vector)')
COLOR = dict(zip([l for _, l in PATHS] + [STAR], COLORS + ['#ee7fac']))


def flaw(e):
    '''Why a solved robot is solved* (None if its closed-loop check was clean).'''
    c = e.get('closed_loop')
    if not c:
        return None
    why = []
    if c.get('good') != c.get('total'):
        why.append(f"{c.get('total', 0) - c.get('good', 0)} of {c.get('total')} fail the check")
    if c.get('recovered') is False:
        why.append('probe not recovered')
    if 'merit rises' in (c.get('note') or ''):
        why.append('an optimum is not a local maximum')
    return ', '.join(why) or None


def outcome(e):
    '''The slice a robot belongs to.'''
    for status, label in PATHS:
        if e['status'] == status:
            return STAR if flaw(e) else label
    s = e['status']
    if s.startswith('partial'):
        return 'partial'
    if s.startswith('unsolved'):
        return 'unsolved'
    if s == 'timeout':
        return 'timeout'
    return 'error'


def pct(c, n):
    '''A share as text; a nonzero share under 1% says so instead of 0%.'''
    return '<1%' if 0 < 100 * c / n < 0.5 else f'{100 * c / n:.0f}%'


def pie(ax, labels, counts, colors, title):
    '''One pie with name, count and percent printed by each wedge (no separate legend).'''
    n = sum(counts)
    wedges, _ = ax.pie(counts, colors=colors, startangle=90, counterclock=False,
                       wedgeprops=dict(edgecolor='white', linewidth=2),
                       labels=[f'{l}\n{c} ({pct(c, n)})' for l, c in zip(labels, counts)],
                       labeldistance=1.12, textprops=dict(color='#191919', fontsize=10))
    ax.set_title(title, color='#191919', fontsize=12, pad=28)
    ax.axis('equal')


def joints(e):
    '''The robot's number of joints:  from a generated arm's name (T6_041_be5a1c has 6),
       else from n_unknowns (0 for a timeout, which has none recorded).'''
    m = re.match(r'T(\d+)_', e['name'])
    return int(m.group(1)) if m else e.get('n_unknowns') or 0


def by_dof(robots, order, colors_of, out, title):
    '''Small multiples:  one pie per number of joints, the same colors in each, one shared
       legend.  A wedge is labeled with its count when it is at least 5% of its pie.'''
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    groups = {}
    for e in robots.values():
        groups.setdefault(joints(e), []).append(outcome(e))
    dofs = sorted(groups)
    print(f'{"":14s}' + ''.join(f'{d:>8d}j' for d in dofs))
    for l in order:
        if any(l in groups[d] for d in dofs):
            print(f'  {l:12s}' + ''.join(f'{groups[d].count(l):9d}' for d in dofs))
    print(f'  {"robots":12s}' + ''.join(f'{len(groups[d]):9d}' for d in dofs))

    cols = 3
    rows = -(-(len(dofs) + 1) // cols)
    fig, axs = plt.subplots(rows, cols, figsize=(3.6 * cols, 3.6 * rows))
    axs = axs.ravel()
    used = []
    for ax, d in zip(axs, dofs):
        labels = [l for l in order if l in groups[d]]
        counts = [groups[d].count(l) for l in labels]
        n = sum(counts)
        used += [l for l in labels if l not in used]
        ax.pie(counts, colors=[colors_of(l) for l in labels], startangle=90, counterclock=False,
               wedgeprops=dict(edgecolor='white', linewidth=2),
               labels=[str(c) if c >= 0.05 * n else '' for c in counts], labeldistance=0.7,
               textprops=dict(color='#191919', fontsize=9))
        ax.set_title(f'{d} joints ({n} robots)', color='#191919', fontsize=11)
        ax.axis('equal')
    for ax in axs[len(dofs):]:
        ax.axis('off')
    legend_order = [l for l in order if l in used]
    axs[len(dofs)].legend([Patch(color=colors_of(l)) for l in legend_order], legend_order,
                          loc='center', frameon=False, fontsize=10, title='outcome')
    fig.suptitle(title, color='#191919', fontsize=13)
    if STAR in used:
        fig.text(0.02, -0.01, STAR_NOTE, fontsize=8, color='#666666', va='top')
    fig.tight_layout()
    fig.savefig(out, dpi=150, bbox_inches='tight')
    print(f'wrote {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('records', nargs='+', help='robot_tests JSON records, later ones override')
    ap.add_argument('-o', '--out', default='graphs/pie_paths.png', help='image file (.png, .pdf, .svg)')
    ap.add_argument('--title', default=None)
    ap.add_argument('--by-dof', action='store_true',
                    help='one pie per number of joints (default -o graphs/pie_paths_by_dof.png)')
    a = ap.parse_args()

    robots = load_records(a.records)
    order = [l for _, l in PATHS] + [STAR, 'partial', 'unsolved', 'timeout', 'error']
    count = {l: 0 for l in order}
    for e in robots.values():
        count[outcome(e)] += 1
    labels = [l for l in order if count[l]]
    counts = [count[l] for l in labels]
    fails = order[order.index('partial'):]
    colors_of = lambda l: COLOR.get(l) or GRAYS[fails.index(l)]
    colors = [colors_of(l) for l in labels]

    n = len(robots)
    if a.by_dof:
        out = a.out if a.out != ap.get_default('out') else 'graphs/pie_paths_by_dof.png'
        return by_dof(robots, order, colors_of, out,
                      a.title or f'Outcome by solution path and number of joints ({n} robots)')
    print(f'{n} robots')
    for l, c in zip(labels, counts):
        print(f'  {l:14s} {c:4d}  {100 * c / n:5.1f}%')
    for e in sorted(robots.values(), key=lambda e: e['name']):
        if outcome(e) == STAR:
            print(f"    {STAR} {e['name']:8s} {e['status']:20s} {flaw(e)}")

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.5, 5.5))
    pie(ax, labels, counts, colors, a.title or f'Outcome by solution path ({n} robots)')
    if count[STAR]:
        fig.text(0.02, -0.02, STAR_NOTE, fontsize=8, color='#666666', va='top')
    fig.tight_layout()
    fig.savefig(a.out, dpi=150, bbox_inches='tight')
    print(f'wrote {a.out}')


if __name__ == '__main__':
    sys.exit(main())
