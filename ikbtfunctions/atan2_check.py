#!/usr/bin/python
#
#   atan2_check.py --  catch branches whose atan2 arguments disagree
#
#   A solver leaf often writes u = atan2(y, x) with y = k*sin(u) taken from one
#   equation and x = k*cos(u) from another.  On a true branch y^2 + x^2 = k^2.
#   On a branch that does not exist -- an upstream variable took the wrong root,
#   and the equations that would rule it out were never used -- y and x come
#   from inconsistent values, y^2 + x^2 is something else, and atan2 still
#   returns an angle.  The row then misses T by centimeters or more.
#
#   Example, test robot T4_002 (4 joints):  sin(th_2) comes from an arcsine,
#   so th_2 has two roots;  then
#
#       th_3 = atan2(-Pz/a_3, (|P|^2 - ...(th_2)...) / (2 a_3 (a_1 cos(th_2) + a_2)))
#
#   On the right th_2, y^2 + x^2 = 1.  On the other it is 0.36 to 1.76, and the
#   row it gives misses T by up to 0.45 m.  The arm has one solution, not two.
#
#   WHICH atan2s TO CHECK is decided once, after the solve, numerically:  at a
#   few random joint-poses q, T = FK(q), every branch of the closed form is
#   evaluated.  On the branch that reproduces q, y^2 + x^2 must be the same
#   constant k^2 at every q (1, or a_4^2 when the leaf left a factor a_4 in
#   both arguments).  An atan2 is checked only if some other branch gives a
#   different value.  An arm whose branches all agree keeps the code it had.
#
#   THE CHECK replaces atan2(y, x) by atan2_chk(y, x, k^2), which is NaN when
#   |y^2 + x^2 - k^2| > ATAN2_CHK_TOL * k^2.  A branch that does not exist
#   then comes back as a NaN row in its own place, like an arccosine out of
#   range.  The report still prints atan2.
#
#   Symbolic path only.  On the one-variable path the closed form is correct
#   only at a root of the search, so y^2 + x^2 = k^2 fails everywhere else and
#   the check would erase the error curve;  on the hybrid path the closed form
#   belongs to a simplified arm and is evaluated at targets it cannot reach.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import unittest

import numpy as np
import sympy as sp

#  Relative tolerance of the check.  Rounding error in y^2 + x^2 is about
#  1e-15 here;  branches that do not exist were measured 1e-2 or more away
#  (seven 4- and 5-joint test robots, 2026-12-18).
ATAN2_CHK_TOL = 1e-6

N_POSES = 8           # random joint-poses for the decision
REF_SPREAD = 1e-8     # k^2 must agree to this (relative) across them


class atan2_chk(sp.Function):
    '''atan2(y, x), NaN unless y^2 + x^2 = k2 (relative ATAN2_CHK_TOL).'''
    nargs = 3

    def _latex(self, printer):
        return printer._print(sp.atan2(self.args[0], self.args[1]))


def strip(e):
    '''e with every atan2_chk written back as atan2.'''
    return sp.sympify(e).replace(lambda a: isinstance(a, atan2_chk),
                                 lambda a: sp.atan2(a.args[0], a.args[1]))


def _atan2_nodes(e):
    '''The distinct atan2 sub-expressions of e, in a fixed order.'''
    out = []
    for a in sp.preorder_traversal(e):
        if isinstance(a, sp.atan2) and a not in out:
            out.append(a)
    return out


def find_checks(R):
    '''{(unknown name, solution index): {atan2 node: atan2_chk node}} for the
       atan2s of R's closed form that need the check.  Empty when R has none,
       or when the decision cannot be made (a parameter with no value, no
       joint-pose reproduced).  Never raises.'''
    try:
        return _find_checks(R)
    except Exception as e:                 # an improvement must not break a solve
        print(f'atan2_check: skipped ({type(e).__name__}: {e})')
        return {}


def _find_checks(R):
    import ikbtbasics.numeric_ik as nik
    from ikbtleaves.disambiguate import _Checker

    M = R.Mech
    nik.pvals_numeric(M)                   # raises if a parameter has no value
    jsyms = list(nik.joint_symbols(M))
    revolute = {s for s, v in zip(jsyms, M.vv) if v == 1}
    nodes = R.solution_nodes               # columns, in solve order
    cols = [n.unknown for n in nodes]

    #  Every solution and every atan2 argument, as a numpy function.
    def fn(e):
        syms = sorted(e.free_symbols, key=str)
        return syms, sp.lambdify(syms, e, modules='numpy')

    sol_f, sites = {}, {}
    for c, u in enumerate(cols):
        for s, sol in enumerate(u.solutions):
            sol_f[(c, s)] = fn(sol)
            sites[(c, s)] = [(a, fn(a.args[0]), fn(a.args[1]))
                             for a in _atan2_nodes(sol)]

    def call(f, vals):
        syms, g = f
        return complex(g(*[vals[x] for x in syms]))

    ref, seen = {}, {}       # (c, s, i) -> [r2 on the q branch], [r2 on any branch]
    checker = _Checker(R)
    checker.rng = np.random.default_rng(20261218)
    with np.errstate(all='ignore'):
        for _ in range(N_POSES):
            pose = checker._pose()
            for row in R.solIdxMatrix:
                v = dict(pose)
                r2s = []
                ok = True
                for c, (u, s) in enumerate(zip(cols, row)):
                    for i, (a, fy, fx) in enumerate(sites[(c, s)]):
                        y, x = call(fy, v), call(fx, v)
                        if abs(y.imag) + abs(x.imag) < 1e-9:
                            r2s.append(((c, s, i), y.real ** 2 + x.real ** 2))
                    val = call(sol_f[(c, s)], v)
                    if not np.isfinite(val) or abs(val.imag) > 1e-9:
                        ok = False
                        break
                    v[u.symbol] = val.real
                if not ok:
                    continue
                is_q = True
                for j in jsyms:
                    if j not in {u.symbol for u in cols}:
                        continue
                    d = v[j] - pose[j]
                    if j in revolute:
                        d = (d + np.pi) % (2 * np.pi) - np.pi
                    if abs(d) > 1e-6:
                        is_q = False
                for key, r2 in r2s:
                    if np.isfinite(r2):
                        seen.setdefault(key, []).append(r2)
                        if is_q:
                            ref.setdefault(key, []).append(r2)

    checks = {}
    for key, r in ref.items():
        r = np.array(r)
        if len(r) < 3:
            continue
        k2 = float(np.mean(r))
        if k2 < 1e-12 or np.ptp(r) > REF_SPREAD * k2:
            continue                       # not a constant:  cannot check it
        if all(abs(x - k2) <= ATAN2_CHK_TOL * k2 for x in seen[key]):
            continue                       # no branch disagrees:  no check needed
        c, s, i = key
        a = sites[(c, s)][i][0]
        k2s = sp.Integer(1) if abs(k2 - 1) < REF_SPREAD else sp.Float(k2, 17)
        checks.setdefault((cols[c].name, s), {})[a] = atan2_chk(*a.args, k2s)
    for (name, s), m in sorted(checks.items(), key=str):
        print(f'atan2_check: {name} solution {s + 1}:  {len(m)} atan2 checked')
    return checks


#######################################################################
#  Test code

class TestSolver040(unittest.TestCase):
    '''atan2_chk itself:  printing, stripping, and the generated helper.'''

    def runTest(self):
        y, x = sp.symbols('y x')
        e = atan2_chk(y, x, sp.Integer(1)) + 2
        self.assertEqual(sp.latex(e), sp.latex(sp.atan2(y, x) + 2))
        self.assertEqual(strip(e), sp.atan2(y, x) + 2)
        self.assertEqual(str(e), 'atan2_chk(y, x, 1) + 2')
        self.assertEqual(_atan2_nodes(sp.atan2(y, x) + sp.atan2(y, x) ** 2),
                         [sp.atan2(y, x)])


if __name__ == '__main__':
    unittest.main()
