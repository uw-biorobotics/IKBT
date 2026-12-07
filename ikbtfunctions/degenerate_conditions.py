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
#   degenerate_conditions.py --  where a closed form is degenerate, and two
#                                report sections that say so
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

from ikbtfunctions.output_cpp_common import cpp_identifier
from ikbtfunctions.output_python import py_identifier
from ikbtfunctions.solution_keys import keys_for, codes_for

SAMPLES = 400          # random joint-poses scanned per condition
ZERO = 1e-9            # a watch value this small is a zero of it
SINGULAR_COND = 1e8    # cond(J) above this:  arm singularity
MAX_MOVES = 20000      # trial joint-poses per pattern search, at most

#  The clean test (redundancy_design.md §4.7):  a condition is a JOINT AT A
#  FIXED VALUE when its watch values vanish at every one of CLEAN_SAMPLES
#  random joint-poses with that joint held at that value.
CLEAN_SAMPLES = 12
CLEAN_ZERO = 1e-10     # a watch value this small is zero but for rounding
JOINT_VALUES = (0.0, np.pi / 2, np.pi, -np.pi / 2)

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


def _load(name, dirname=os.path.join('CodeGen', 'Python')):
    path = os.path.join(dirname, f'IK_checked{name}.py')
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


def clean_joint_values(mod, ident, ks, seed=0):
    '''The (joint name, value) pairs at which the watch values ks vanish
       whatever the other joints do:  a JOINT AT A FIXED VALUE, one kind of
       clean condition (redundancy_design.md §4.7).  Each candidate value in
       JOINT_VALUES of each revolute joint must give a watch value below
       CLEAN_ZERO at every one of CLEAN_SAMPLES random joint-poses with that
       joint held there.  The smallest over ks, which are one condition's
       copies in every branch:  at a joint-pose with th_1 = pi/2 the copy
       that vanishes is the branch whose th_1 is pi/2, which need not be
       the first.'''
    rng = np.random.default_rng(seed)
    out = []
    for i, joint in enumerate(mod.JOINT_NAMES):
        if not mod.REVOLUTE[i]:
            continue
        for c in JOINT_VALUES:
            for _ in range(CLEAN_SAMPLES):
                q = mod._random_q(rng)
                q[i] = c
                if not _watch(mod, ident, q, ks) < CLEAN_ZERO:
                    break
            else:
                out.append((joint, float(c)))
    return out


def analyze(name, seed=0, dirname=os.path.join('CodeGen', 'Python')):
    '''One entry per distinct degenerate condition of robot `name`'s closed
       form:  {variable, form, condition, reading, kind, q, cond_J, agree,
       ks}, ks the indices of its watch values in WATCHES.  dirname is
       where IK_checked<name>.py is (the special-cases catalog writes one to
       a temporary directory).'''
    mod = _load(name, dirname)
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
                    'second': kinds[1][0], 'ks': ks})
    return out, list(mod.JOINT_NAMES), mod.B


###############################################################################
#
#    The report sections
#

def _tt(s):
    '''Text for \\texttt, with LaTeX specials escaped.'''
    for a, b in (('\\', r'\textbackslash{}'), ('_', r'\_'), ('&', r'\&'),
                 ('%', r'\%'), ('#', r'\#'), ('{', r'\{'), ('}', r'\}'),
                 ('^', r'\^{}'), ('~', r'\~{}'), ('$', r'\$'),
                 ('|', r'\textbar{}'), ('<', r'\textless{}'), ('>', r'\textgreater{}')):
        s = s.replace(a, b)
    return s


def _key_list(path):
    '''The keys of a dict on path, as a LaTeX description list.'''
    keys, empty = keys_for(path)
    L = [r'\begin{description}']
    for k, typ, cpp, _, meaning in keys:
        if k not in empty:
            L.append(r'\item[\texttt{' + _tt(k) + r'}] (' + _tt(typ)
                     + r'; \texttt{' + _tt(cpp) + r'}) ' + _tt(meaning))
    L.append(r'\end{description}')
    if empty:
        L.append(r'The keys ' + ', '.join(r'\texttt{' + _tt(k) + '}' for k in empty)
                 + r' are there too, always \texttt{[]} or False on this path:'
                 r'  the symbolic path fills them.')
    L.append(r'The C++ struct also has the members of the other paths'
             r' (\texttt{known\_value}, \texttt{n\_samples}, \texttt{q\_seed},'
             r' \texttt{iterations}), holding NaN, $-1$ or an empty vector'
             r' where they are not filled.')
    #  The symbolic report covers closest_<R> too:  it is in the same file.
    paths = ('symbolic', 'closest') if path == 'symbolic' else (path,)
    L += ['', r'\texttt{warnings} holds only these codes, each at most once'
              r' (python \texttt{WARNING\_MEANING} in the same module, C++'
              r' \texttt{ikbt::warning\_meaning(code)}):', r'\begin{description}']
    L += [r'\item[\texttt{' + _tt(c) + r'}] ' + _tt(m) for c, _, m in codes_for(paths)]
    L.append(r'\end{description}')
    return L


def calling_section(name, B=None, path='symbolic', derived=None):
    '''*Calling the IK: what it returns* (degeneracy_fix_plan.md §3.2), for
       whichever path solved name.  B is the number of rows of the symbolic
       closed form;  derived is the hybrid path's simplified arm.'''
    ident = _tt(py_identifier(name))
    cid = _tt(cpp_identifier(name))
    nm = _tt(name)
    cpp_file = r'\texttt{CodeGen/Cpp/' + nm + r'CppCode/' + nm + r'.cpp}'
    L = [r'\section{Calling the IK: what it returns}\label{sec:calling}', '']
    if path == 'onevar':
        L += [r'\texttt{solve\_' + ident + r'(T)} in \texttt{IK\_onevar' + nm
              + r'.py} takes the target end-effector-pose $T$ (a $4\times4$'
              r' transform) and returns a list of dictionaries, one for each'
              r' joint-solution-vector the search found.  The C++ in '
              + cpp_file + r' has \texttt{solve(T)} in \texttt{namespace ikbt::'
              + cid + r'}, returning \texttt{std::vector<ikbt::IKSolution>},'
              r' one member for each key below, of the same name.', '',
              r'Each dictionary has these keys (python type; C++ member type):',
              '']
    elif path == 'hybrid':
        L += [r'\texttt{refine\_all\_' + ident + r'(T)} in \texttt{IK\_hybrid\_'
              + nm + r'.py} returns a list of dictionaries, entry $b$ refined'
              r' from row $b$ of the closed form of '
              + _tt(derived or 'the simplified arm') + r', whatever $T$;  a row'
              r' that does not exist at $T$ comes back with \texttt{exists}'
              r' False.  \texttt{refine\_seed\_' + ident + r'(T, q\_seed)}'
              r' returns one such dictionary, with \texttt{branch} $-1$.'
              r'  The C++ in ' + cpp_file + r' has \texttt{refine\_all(T)} and'
              r' \texttt{refine\_seed(T, q\_seed)} in \texttt{namespace ikbt::'
              + cid + r'}, returning \texttt{ikbt::IKSolution}, one member for'
              r' each key below, of the same name.', '',
              r'Each dictionary has these keys (python type; C++ member type):',
              '']
    else:
        L += [r'Three IK modes, each a function of the target end-effector-pose $T$'
              r' (a $4\times4$ transform):', '',
              r'\begin{description}',
              r'\item[symbolic] \texttt{ikin\_' + ident + r'(T)} in \texttt{IK\_equations'
              + nm + r'.py}: the closed form above, nothing else.  It returns ' + str(B)
              + r' joint-solution-vectors, one per row of the solution set, in that'
              r' order, whatever $T$.  A row that holds NaN is a branch that does not'
              r' exist at $T$, or a joint its formula leaves undefined there;  reject'
              r' it with \texttt{np.all(np.isfinite(q))}.  At a degenerate condition'
              r' (below) this mode returns what the formula gives, which can be wrong.',
              r'\item[checked] \texttt{solve\_' + ident + r'(T)} in \texttt{IK\_checked'
              + nm + r'.py}: the same ' + str(B) + r' vectors, slot for slot, NaN'
              r' where a formula is undefined, each in a dictionary that says how far'
              r' to trust it.',
              r'\item[repaired] \texttt{solve\_' + ident + r'(T, repair=True)}: as checked,'
              r' but at a degenerate condition a wrong or undefined vector is replaced'
              r' by one polished by damped least squares on this arm, which passes the'
              r' forward kinematics check.',
              r'\end{description}', '',
              r'For a target the arm cannot reach -- off the set of'
              r' end-effector-poses it can reach (an arm with fewer than six'
              r' joints), or out of reach -- \texttt{closest\_' + ident
              + r'(T)} in the same file returns the joint-solution-vectors whose'
              r' forward kinematics come \emph{nearest} $T$:  damped least squares'
              r' from the real part of each branch of the closed form evaluated in'
              r' complex arithmetic (so a branch that does not exist at $T$ still'
              r' gives a start), one local minimum per branch, then any nearer one'
              r' a random start finds.  Its \texttt{fk\_error} is the distance'
              r' that remains, $\sqrt{\|dp\|^2 + (L\,\theta)^2}$ with'
              r' $L = L_{\mathrm{reach}}$, half the arm stretched out, and 0'
              r' where $T$ is reachable;'
              r'  it also fills \texttt{q\_seed} and \texttt{iterations}.'
              r'  The C++ has it as \texttt{closest(T)}.', '',
              r'The C++ in ' + cpp_file
              + r' has the same three modes in \texttt{namespace ikbt::' + cid + r'}:'
              r' \texttt{ikin(T)} returns the same ' + str(B) + r' rows as'
              r' \texttt{std::vector<Eigen::VectorXd>}, NaN rows in place, and'
              r' \texttt{solve(T)} and \texttt{solve(T, true)} return'
              r' \texttt{std::vector<ikbt::IKSolution>}, one member for each key'
              r' below, of the same name.', '',
              r'Each dictionary has these keys (python type; C++ member type):', '']
    return L + _key_list(path)


def degenerate_section(entries, jnames):
    '''*Degenerate conditions* (degeneracy_fix_plan.md §3.5).'''
    L = [r'\section{Degenerate conditions}\label{sec:degenerate}', '',
         r'Where a formula of the closed form breaks:  a denominator vanishes,'
         r' both arguments of an atan2 do, or two branches meet (an arccosine'
         r' or arcsine argument of $\pm1$, a square root of zero).  At such a'
         r' target symbolic mode can return a wrong joint-solution-vector or'
         r' lose one;  checked mode warns, and repaired mode returns correct'
         r' ones.  Each condition is classed numerically:  \emph{arm'
         r' singularity} where $\mathrm{cond}(J)$ is huge (the arm itself'
         r' loses a direction there), \emph{formula only} where the arm is'
         r' regular (only the formula is at fault), or \emph{no zero found}.', '']
    if not entries:
        return L + ['This closed form has no formula that can degenerate.']
    L.append(r'\begin{itemize}')
    for e in entries:
        cond = e['condition']
        if len(cond) > 300:
            cond = cond[:297] + '...'
        item = (r'\item \texttt{' + _tt(e['variable']) + r'}, ' + _tt(e['form'])
                + r': \texttt{' + _tt(cond) + r'}')
        if e['reading']:
            item += r' --- ' + _tt(e['reading'])
        item += r'.  \emph{' + e['kind'] + r'}'
        if e['q'] is not None:
            qs = ', '.join(f'{j}={x:.3g}' for j, x in zip(jnames, e['q']))
            item += (r', for example at \texttt{' + _tt(qs) + r'}, '
                     + f'cond(J) = {e["cond_J"]:.2g}')
        if not e['agree']:
            item += r' (a second start found: ' + e['second'] + ')'
        L.append(item + '.')
    L.append(r'\end{itemize}')
    return L


def special_section(report, cases):
    '''*Special cases* (redundancy_design.md §4.7):  each formula-only
       condition, and what became of it -- a special case, with its closed
       form;  not clean;  dropped by the check, and why;  over the cap.
       report and cases are the special-cases loop's 'special_report' and
       'special_cases' (special_cases.py).'''
    import sympy as sp
    L = [r'\section{Special cases}\label{sec:special}', '',
         r'Where a formula-only degenerate condition (Section~\ref{sec:degenerate})'
         r' is \emph{clean} --- the formula breaks whenever one joint is at one'
         r' value --- the arm was solved again with that value substituted.  The'
         r' result is a second closed form, exact on the condition.  Only'
         r' repaired mode uses it:  where $T$ is on or near the condition, its'
         r' rows are polished on the arm and returned with \texttt{source}'
         r' \texttt{special} and the warning code \texttt{special\_case}.', '']
    if not report:
        return L + ['This closed form has no formula-only degenerate condition.']
    L.append(r'\begin{itemize}')
    for r in report:
        item = r'\item \texttt{' + _tt(r['condition'][:300]) + '}'
        if r.get('subs'):
            subs = ', '.join(f'{k} = {sp.latex(sp.nsimplify(v, [sp.pi]))}'
                             for k, v in r['subs'].items())
            item += r', with $' + subs.replace('th_', r'\theta_') + '$'
        item += r':  \emph{' + _tt(r['outcome']) + '}.'
        L.append(item)
    L.append(r'\end{itemize}')
    for c in cases:
        subs = ', '.join(f'{k} = {sp.latex(sp.nsimplify(v, [sp.pi]))}'
                         for k, v in c['subs'].items())
        L += ['', r'\subsection*{Special case $' + subs.replace('th_', r'\theta_') + '$}', '']
        for u in c['unknowns']:
            for i, sol in enumerate(u.solutions):
                L += [r'\begin{dmath*}',
                      sp.latex(u.symbol) + ' = ' + sp.latex(sol),
                      r'\end{dmath*}']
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
