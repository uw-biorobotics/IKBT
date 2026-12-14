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

def _tt(s):
    '''Text for \\texttt, with LaTeX specials escaped.'''
    for a, b in (('\\', r'\textbackslash{}'), ('_', r'\_'), ('&', r'\&'),
                 ('%', r'\%'), ('#', r'\#'), ('{', r'\{'), ('}', r'\}'),
                 ('^', r'\^{}'), ('~', r'\~{}'), ('$', r'\$'),
                 ('|', r'\textbar{}'), ('<', r'\textless{}'), ('>', r'\textgreater{}')):
        s = s.replace(a, b)
    return s


#  WHAT THE DICTIONARIES HOLD IS DEFINED ONCE, in the USER_MANUAL, whose key
#  and warning-code tables TestSolver036 holds to solution_keys.py.  A report
#  names the calls its robot has and points there.
MANUAL_REF = (r'The IKBT User Manual (\texttt{IKdocs/USER\_MANUAL.pdf}) lists every'
              r' key these dictionaries can hold, with its meaning, in Section'
              r' \emph{Return values};  in C++ each key is a member of the same'
              r' name (of \texttt{ikbt::IKSolution}, or \texttt{ikbt::IKFamily}'
              r' for a redundant arm).  Its Section \emph{Warning codes} lists'
              r' the codes the \texttt{warnings} list can hold.  Both are the'
              r' same for every robot.')


def calling_section(name, B=None, path='symbolic', derived=None):
    '''*Calling the IK: what it returns* (degeneracy_fix_plan.md §3.2), for
       whichever path solved name.  B is the number of rows of the symbolic
       closed form;  derived is the hybrid path's simplified arm.'''
    ident = _tt(py_identifier(name))
    cid = _tt(cpp_identifier(name))
    nm = _tt(name)
    cpp_file = r'\texttt{CodeGen/Cpp/' + nm + r'CppCode/' + nm + r'.cpp}'
    L = [r'\section{Calling the IK}\label{sec:calling}', '']
    if path == 'onevar':
        L += [r'\texttt{solve\_' + ident + r'(T)} in \texttt{IK\_onevar' + nm
              + r'.py} takes the target end-effector-pose $T$ (a $4\times4$'
              r' transform) and returns a list of dictionaries, one for each'
              r' joint-solution-vector the search found.  The C++ in '
              + cpp_file + r' has \texttt{solve(T)} in \texttt{namespace ikbt::'
              + cid + r'}, returning \texttt{std::vector<ikbt::IKSolution>},'
              r' one member for each key, of the same name.', '',
              '']
    elif path == 'redundant':
        rows = [
            ('source', r'\texttt{"redundant"}'),
            ('m, kr', r'the rank of the Jacobian, and the number of free joints'),
            ('free', r'the names of the free joints'),
            ('ikin_given', r'\texttt{ikin\_' + ident + r'\_given}, the closed form'
             r' above, for a caller who chooses the free joints'),
            ('nullspace', r'\texttt{nullspace\_' + ident + r'(q)}:  how to move'
             r' every joint without moving the end effector'),
            ('merit', r'what was maximized:  \texttt{"manipulability"}, or'
             r' \texttt{"manipulability x joint limits"} when limits are given'),
            ('optima', r'a list of dictionaries, one for each best joint-pose the'
             r' search found, best first;  empty when no joint-pose reaches $T$'),
            ('warnings', r'codes that apply to the answer as a whole'),
        ]
        orows = [
            ('q', r'the joint-pose, every joint in chain order'),
            (r'psi', r'$\psi$, the values of the free joints in \texttt{q}'),
            ('merit', r'its merit (larger is better)'),
            ('cond_Js', r'large where the free joints stop being a good'
             r' coordinate on the self-motion manifold'),
        ]

        def table(rs):
            out = [r'\par\noindent\begin{tabular}{lp{0.7\textwidth}}\hline']
            out += [r'\texttt{' + _tt(k) + r'} & ' + v + r' \\' for k, v in rs]
            return out + [r'\hline\end{tabular}\par', '']

        L += [r'\texttt{solve\_' + ident + r'(T)} in \texttt{IK\_redundant' + nm
              + r'.py} takes the goal end-effector-pose $T$ (a $4\times4$'
              r' transform) and returns one dictionary describing the'
              r' joint-poses that reach it.  \texttt{solve\_' + ident
              + r'(T, limits)} also scores joint limits (a list of (low, high),'
              r' one per joint).  Its keys:', '']
        L += table(rows)
        L += [r'Each dictionary in \texttt{optima} has the keys of every IKBT'
              r' answer (User Manual, Section \emph{Return values}), and also:', '']
        L += table(orows)
        L += [r'The C++ in ' + cpp_file + r' has \texttt{solve(T)} and'
              r' \texttt{solve(T, limits)} in \texttt{namespace ikbt::' + cid
              + r'}, returning an \texttt{ikbt::IKFamily} with a member for each'
              r' key above (\texttt{ikin\_given} and \texttt{nullspace} are'
              r' functions in the namespace instead);  each element of its'
              r' \texttt{optima} is an \texttt{ikbt::IKSolution}.  \texttt{limits}'
              r' is an \texttt{Eigen::MatrixXd} with one (low, high) row per joint.',
              '', '']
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
              r' each key, of the same name.', '',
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
              r', of the same name.', '',
              '']
    return L + [MANUAL_REF]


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
