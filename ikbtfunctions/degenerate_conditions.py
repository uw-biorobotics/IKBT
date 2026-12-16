#!/usr/bin/python
#
#   "degeneracy" refers to numerical problems with closed form solutions
#   which are not due to arm kinematic singularities but rather depend on the
#   pose itself.  An example would be:
#
#       If we had the equations
#          c2s5 = l3 and c2c5 = l6
#       and c2 is known, we would solve th_5 as
#          th5 = atan2(l3/c2, l6/c2)
#
#      degeneracy refers to the case of c2=pi/2 where the arguments of atan2 blow up.
#
#      another famous degenerate case is the Puma with end effector pointing straight downwards in
#         frame Z0(!)
#
#   degenerate_conditions.py --  where a closed form is degenerate, and the
#                                report section that says so
#
#   IKdocs/degeneracy_fix_plan.md §3.2 and §3.5.  Many users never command a
#   degenerate target:  they place the base, the fixture or the task so that
#   the arm stays away from one.  They need to know WHERE the conditions are.
#   analyze() takes every watch value of IK_checked<R>.py, merges the
#   versions of one formula, and finds numerically whether each condition
#   occurs on the arm and what kind it is:
#
#       arm singularity  cond(J) is huge where it holds:  the arm itself
#                        loses a direction, and no formula can avoid it
#       formula only     cond(J) is normal:  the arm is fine there, and
#                        repaired mode handles it
#       no zero found    the watch value never vanished on the arm
#
#   The class is found twice, from two different starts, and both must
#   agree;  a disagreement is reported as such.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import importlib.util
import os
import re

import numpy as np

from ikbtfunctions.output_latex import tex_escape

from ikbtfunctions.output_python import py_identifier

SAMPLES = 400          # random joint-poses scanned per condition
ZERO = 1e-9            # a watch value this small is a zero of it
SINGULAR_COND = 1e8    # cond(J) above this:  arm singularity
MAX_MOVES = 20000      # trial joint-poses per pattern search, at most

#  Plain readings for the conditions that use only the elements of T.
#  Rows of R = [r_ij]:  r_31 = r_32 = 0 means row 3 is (0, 0, +-1), so the
#  tool z-axis is along the base z-axis;  r_13 = r_23 = 0 means column 3 is.
READINGS = [
    ({'r_13', 'r_23'}, 'tool z-axis parallel to the base z-axis (pointing straight up or down)'),
    ({'r_31', 'r_32'}, 'tool z-axis parallel to the base z-axis (pointing straight up or down)'),
    ({'r_11', 'r_21'}, 'tool x-axis parallel to the base z-axis'),
    ({'r_12', 'r_22'}, 'tool y-axis parallel to the base z-axis'),
    ({'r_12', 'r_13'}, 'tool x-axis parallel to the base x-axis'),
    ({'r_21', 'r_31'}, 'tool x-axis parallel to the base x-axis'),
    ({'Px', 'Py'},     'end-effector position on the base z-axis'),
]


def _strip(s):
    '''One formula, whichever version:  th_23v2 -> th_23.'''
    return re.sub(r"\b(\w+?)v\d+\b", r"\1", s)


def reading(condition):
    '''A plain reading of a condition, or None.'''
    names = set(re.findall(r'\b(r_\d\d|P[xyz])\b', condition))
    rest = re.sub(r'\b(r_\d\d|P[xyz])\b', '', condition)
    if re.search(r'[A-Za-z]', rest.replace('and', '')):
        return None                     # it has joints or parameters in it
    for pat, text in READINGS:
        if names == pat:
            return text
    return None


def _load(name):
    path = os.path.join('CodeGen', 'Python', f'IK_checked{name}.py')
    spec = importlib.util.spec_from_file_location(
        f'degen_{py_identifier(name)}', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _watch(mod, ident, q, ks):
    '''The smallest |watch value| among ks at T = FK(q).'''
    with np.errstate(all='ignore'):
        T = getattr(mod, f'fk_{ident}')(q)
        _, w = getattr(mod, f'_ikin_dc_{ident}')(T)
    v = [abs(w[k]) for k in ks if w[k] == w[k]]
    return min(v) if v else np.inf


def _find_zero(mod, ident, ks, rng):
    '''A joint-pose where a watch value of ks vanishes, or None.  The best of
       SAMPLES random joint-poses, then a shrinking pattern search.'''
    best, qb = np.inf, None
    for _ in range(SAMPLES):
        q = mod._random_q(rng)
        v = _watch(mod, ident, q, ks)
        if v < best:
            best, qb = v, q
    if qb is None:
        return None
    #  TO THE BOTTOM, not to ZERO:  a watch value can be quadratic in the
    #  distance from its condition (Wrist's C:  hypot = cos(B)^2), and
    #  stopping at 1e-9 would leave the joint-pose 3e-5 away, where cond(J)
    #  is only 1e4 and an arm singularity looks like a formula fault.
    #  INSIDE THE BOX _random_q samples, and at most MAX_MOVES moves:  a watch
    #  value that only tends to zero as a prismatic joint goes to infinity
    #  (Chair_Helper's th_2, through Px - l_1 with d_1 free) improves at
    #  every step, so the step never shrinks and the search never ends.
    step, moves = 0.5, 0
    while step > 1e-15 and best > 0.0 and moves < MAX_MOVES:
        moved = False
        for i in range(mod.NDOF):
            for sgn in (1.0, -1.0):
                q = qb.copy()
                q[i] += sgn * step * (1.0 if mod.REVOLUTE[i] else mod.LENGTH)
                if not mod.REVOLUTE[i] and abs(q[i]) > mod.LENGTH:
                    continue
                moves += 1
                v = _watch(mod, ident, q, ks)
                if v < best:
                    best, qb, moved = v, q, True
        if not moved:
            step *= 0.5
    return qb if best <= ZERO else None


def analyze(name, seed=0):
    '''One entry per distinct degenerate condition of robot `name`'s closed
       form:  {variable, form, condition, reading, kind, q, cond_J, agree}.'''
    mod = _load(name)
    ident = py_identifier(name)
    groups = {}
    for k, (var, form, cond, _) in enumerate(mod.WATCHES):
        groups.setdefault((var, form, _strip(cond)), []).append(k)
    rng = np.random.default_rng(seed)
    out = []
    for (var, form, cond), ks in groups.items():
        kinds = []
        for _ in range(2):                      # two starts must agree
            q = _find_zero(mod, ident, ks, rng)
            if q is None:
                kinds.append(('no zero found', None, None))
                continue
            c = getattr(mod, f'cond_{ident}')(q)
            kinds.append(('arm singularity' if c > SINGULAR_COND
                          else 'formula only', q, c))
        kind, q, c = kinds[0] if kinds[0][1] is not None else kinds[1]
        out.append({'variable': var, 'form': form, 'condition': cond,
                    'reading': reading(cond), 'kind': kind, 'q': q,
                    'cond_J': c, 'agree': kinds[0][0] == kinds[1][0],
                    'second': kinds[1][0]})
    return out, list(mod.JOINT_NAMES), mod.B


###############################################################################
#
#    The report sections
#

def degenerate_section(entries, jnames, name='<R>'):
    '''*Degenerate conditions* (degeneracy_fix_plan.md §3.5).'''
    L = [r'\section{Degenerate conditions}\label{sec:degenerate}', '',
         r' Degenerate conditions are joint poses where a solution of the closed form breaks.',
         r' For example, a denominator vanishes,'
         r' both arguments of an atan2 are zero, or two branches meet (an arccosine'
         r' or arcsine argument of $\pm1$, a square root of zero).  At such a'
         r' target, IKBT symbolic mode can return a wrong joint-solution-vector or'
         r' lose a solution. In  ``checked'' mode, the user is warned, and in ``repaired mode'' IKBT  returns  corrected solutions.'
         r'   Each degenerate condition is given a cause:  \emph{arm'
         r' singularity} (singular Jacobian matrix where $\mathrm{cond}(J)$ is huge,)'
         r' and \emph{formula only} where the arm is'
         r' not singular but only the solution formula is at fault.', '']
    if not entries:
        return L + ['This closed form has no formula that can degenerate.']
    #  Only the conditions found to occur.  "No zero found" almost always
    #  means the condition cannot happen on this arm (Puma's Px = Py = 0,
    #  ruled out by d_3 != 0);  listing them buried the ones that matter.
    #  graphs/<R>_degenerate.txt keeps the full list.
    found = [e for e in entries if e['kind'] != 'no zero found']
    rest = [e for e in entries if e['kind'] == 'no zero found']
    if found:
        L.append(r'\begin{itemize}')
    for e in found:
        cond = e['condition']
        if len(cond) > 300:
            cond = cond[:297] + '...'
        item = (r'\item \texttt{' + tex_escape(e['variable']) + r'}, ' + tex_escape(e['form'])
                + r': \texttt{' + tex_escape(cond) + r'}')
        if e['reading']:
            item += r' --- ' + tex_escape(e['reading'])
        item += r'.  \emph{' + e['kind'] + r'}'
        if e['q'] is not None:
            qs = ', '.join(f'{j}={x:.3g}' for j, x in zip(jnames, e['q']))
            item += (r', for example at \texttt{' + tex_escape(qs) + r'}, '
                     + f'cond(J) = {e["cond_J"]:.2g}')
        if not e['agree']:
            item += r' (a second start found: ' + e['second'] + ')'
        L.append(item + '.')
    if found:
        L.append(r'\end{itemize}')
    else:
        L.append(r'No such condition was found on this arm.')
    if rest:
        vs = sorted({e['variable'] for e in rest})
        n = len(rest)
        L += ['', (f'{n} other formula{"s" if n > 1 else ""}, for '
                   + ', '.join(r'\texttt{' + tex_escape(v) + '}' for v in vs)
                   + (r', could break in principle, but no joint-pose of this'
                      r' arm was found where they do' if n > 1 else
                      r', could break in principle, but no joint-pose of this'
                      r' arm was found where it does')
                   + r';  checked mode still watches '
                   + ('them' if n > 1 else 'it') + r' at run time.  All are'
                   r' listed in \nolinkurl{graphs/' + name + '_degenerate.txt}.')]
    return L


def write_text(name, entries, jnames, dirname='graphs'):
    '''The same list as plain text, graphs/<name>_degenerate.txt, readable
       without LaTeX.'''
    if not os.path.isdir(dirname):
        os.makedirs(dirname)
    path = os.path.join(dirname, f'{name}_degenerate.txt')
    with open(path, 'w') as f:
        print(f'Degenerate conditions of the closed form for {name}', file=f)
        print(f'(IK_checked{name}.py watches each one at run time)', file=f)
        for e in entries:
            print(file=f)
            print(f"{e['variable']}  {e['form']}:  {e['condition']}", file=f)
            if e['reading']:
                print(f"    {e['reading']}", file=f)
            line = f"    {e['kind']}"
            if e['q'] is not None:
                qs = ', '.join(f'{j}={x:.4g}' for j, x in zip(jnames, e['q']))
                line += f'  at {qs}  (cond(J) = {e["cond_J"]:.3g})'
            if not e['agree']:
                line += f"  [second start: {e['second']}]"
            print(line, file=f)
    return path
