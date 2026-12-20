#!/usr/bin/python
#
#   cs_quad_solver --  solve  p cos^2 x + q cos x sin x + r sin^2 x + k = 0
#   for x  (p, q, r, k known).
#
#   cs_elim_transform writes such equations (for example after
#   eliminating th_5 from c5 = r13 s1 - r23 c1 and a5 s5 = Px s1 - Py c1).  Writing k as k (cos^2 x + sin^2 x) makes the equation
#   homogeneous:
#
#        (p + k) cos^2 x + q cos x sin x + (r + k) sin^2 x = 0
#
#   so  t = tan x  solves  (r + k) t^2 + q t + (p + k) = 0.  Each root gives two
#   angles, x and x + pi, written without a division as
#
#        x = atan2( n,  m)   and   atan2(-n, -m),
#        n = -q +- sqrt(q^2 - 4 (p + k)(r + k)),   m = 2 (r + k)
#
#   Four solutions.  Negative discriminant:  sqrt gives NaN in the generated
#   code, and those branches do not exist at that end-effector-pose.  When
#   r + k is identically zero the roles of sin and cos swap (cot x instead).
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import unittest

import numpy as np
import sympy as sp

import b3 as b3
import ikbtbasics.kin_cl as kc
import ikbtbasics.eqn_sanity as _eqsan
from ikbtleaves.cs_elim_transform import classify

METHOD = 'cos sin quadratic'


def quad_coeffs(expr, x):
    '''(p, q, r, k) of a quadratic form in cos x, sin x, or None.'''
    got = classify(expr, x)
    if got is None or got[0] != 'quad':
        return None
    c, s = sp.Dummy('c'), sp.Dummy('s')
    P = sp.Poly(got[1].subs({sp.cos(x): c, sp.sin(x): s}), c, s)
    g = lambda i, j: P.coeff_monomial(c**i * s**j)
    return g(2, 0), g(1, 1), g(0, 2), g(0, 0)


def quad_solutions(p, q, r, k):
    '''The four angles, as sympy expressions (see the file header).'''
    P, Q = sp.expand(p + k), sp.expand(r + k)
    sq = sp.sqrt(q**2 - 4*P*Q)
    out = []
    if Q != 0:
        for n in (-q + sq, -q - sq):          # tan x = n / (2 Q)
            out += [sp.atan2(n, 2*Q), sp.atan2(-n, -2*Q)]
    else:
        for n in (-q + sq, -q - sq):          # cot x = n / (2 P)
            out += [sp.atan2(2*P, n), sp.atan2(-2*P, -n)]
    return out


class cs_quad_id(b3.Action):
    '''SUCCESS when a one-unknown equation in the current unknown is a quadratic
       form in its cos and sin with no linear terms.'''

    def tick(self, tick):
        bb = tick.blackboard
        u = bb.get('curr_unk')
        if u is None or u.solved:
            return b3.FAILURE
        for e in bb.get('eqns_1u') or []:
            expr = e.RHS - e.LHS
            if not expr.has(u.symbol):
                continue
            if quad_coeffs(expr, u.symbol) is not None:
                u.readytosolve = True
                u.eqntosolve = kc.kequation(sp.Integer(0), expr)
                u.add_solvemethod(METHOD)
                return b3.SUCCESS
        return b3.FAILURE


class cs_quad_solve(b3.Action):
    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')
        unknowns = bb.get('unknowns')
        u = bb.get('curr_unk')
        if u.solved or not u.readytosolve or METHOD not in u.solvemethod:
            return b3.FAILURE
        if not _eqsan.constrains(u.eqntosolve, u.name, R):
            _eqsan.reject(u, 'cos sin quadratic solver')
            return b3.FAILURE
        p, q, r, k = quad_coeffs(u.eqntosolve.RHS, u.symbol)
        u.solutions += quad_solutions(p, q, r, k)
        u.nsolutions = len(u.solutions)
        u.set_solved(R, unknowns)
        if self.BHdebug:
            print('cs_quad_solve:', u.symbol, u.solutions)
        bb.set('Robot', R)
        return b3.SUCCESS


#####################################################################
#
#   Test code
#

class TestSolver044(unittest.TestCase):
    '''cs_quad_solver:  every returned angle satisfies the equation, and the
       angle used to build the equation is among them.'''

    def runTest(self):
        self.test_cqA_roundtrip()
        self.test_cqB_cot_form()
        self.test_cqC_linear_terms_are_not_quad()

    def _roundtrip(self, p, q, r, k, x0):
        x = sp.Symbol('x')
        e = p*sp.cos(x)**2 + q*sp.cos(x)*sp.sin(x) + r*sp.sin(x)**2 + k
        got = quad_coeffs(e, x)
        self.assertIsNotNone(got)
        for g, w in zip(got, (p, q, r, k)):
            self.assertLess(abs(float(g - w)), 1e-12)
        sols = [float(s) for s in quad_solutions(p, q, r, k)]
        for v in sols:
            self.assertLess(abs(float(e.subs(x, v))), 1e-9)
        d = [abs(np.angle(np.exp(1j*(v - x0)))) for v in sols]
        self.assertLess(min(d), 1e-9)

    def test_cqA_roundtrip(self):
        x0 = 0.83
        p, q, r = sp.Rational(3, 2), sp.Rational(-1, 3), sp.Rational(2, 5)
        k = -(p*np.cos(x0)**2 + q*np.cos(x0)*np.sin(x0) + r*np.sin(x0)**2)
        self._roundtrip(p, q, r, sp.Float(k, 17), x0)

    def test_cqB_cot_form(self):
        #  r + k == 0:  the tan quadratic degenerates, the cot one does not
        x0 = -2.1
        p, r = sp.Integer(2), sp.Integer(1)
        q = sp.Float((r - p*np.cos(x0)**2 - r*np.sin(x0)**2)
                     / (np.cos(x0)*np.sin(x0)), 17)
        self._roundtrip(p, q, r, -r, x0)

    def test_cqC_linear_terms_are_not_quad(self):
        x = sp.Symbol('x')
        e = sp.cos(x)**2 + 2*sp.sin(x)*sp.cos(x) + sp.cos(x) - 1
        self.assertIsNone(quad_coeffs(e, x))


if __name__ == '__main__':
    suite = unittest.TestSuite()
    suite.addTest(TestSolver044())
    unittest.TextTestRunner(verbosity=2).run(suite)
