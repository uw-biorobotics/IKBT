#!/usr/bin/python
#
#   cs_elim_transform --  eliminate one unknown y from a PAIR of equations that
#   are both linear in cos(y) and sin(y), leaving one equation in x alone.
#
#   A transform, not a solver:  it writes a new one-unknown equation to
#   R.kequation_aux_list and leaves solving it to the other leaves.
#
#   THE ALGEBRA.  Two equations in unknowns x (the variable being worked on)
#   and y, both of the form
#
#        A1(x) cos y + B1(x) sin y = C1(x)
#        A2(x) cos y + B2(x) sin y = C2(x)
#
#   are a 2x2 linear system in (cos y, sin y).  With D = A1 B2 - A2 B1,
#   Cramer's rule gives  D cos y = C1 B2 - C2 B1  and  D sin y = A1 C2 - A2 C1,
#   and cos^2 + sin^2 = 1 removes y:
#
#        (C1 B2 - C2 B1)^2 + (A1 C2 - A2 C1)^2 = D^2               (1)
#
#   Two cases come out simple enough to keep:
#
#   - C1 = C2 = 0 (both equations homogeneous in cos y, sin y).  Each fixes
#     tan y, so they agree exactly when D = 0:  the new equation is D = 0.
#     Test robot T6_080:   r33 c2 + (r13 c1 + r23 s1) s2 = 0  and
#     -Pz c2 + (a1 - Px c1 - Py s1) s2 = 0  give an equation linear in c1, s1.
#   - Otherwise (1), kept only when it is linear in cos x, sin x, or a
#     quadratic form  p c^2 + q c s + r s^2 + k = 0  (no linear terms), which
#     cs_quad_solver solves.  T6_044:  c5 = r13 s1 - r23 c1  and
#     a5 s5 = Px s1 - Py c1  give  a5^2 (r13 s1 - r23 c1)^2 + (Px s1 - Py c1)^2
#     = a5^2.  Craig's x^2 + y^2 step (eq. 4.65) is the special case
#     A1 = B2 = 1, A2 = B1 = 0.
#
#   Anything else (1) can give -- a quartic in tan(x/2) in general -- is not
#   kept:  no leaf here solves it.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import unittest

import sympy as sp

import b3 as b3
import ikbtbasics.kin_cl as kc
from ikbtfunctions.helperfunctions import count_unknowns, get_unknowns
from ikbtleaves.two_eqn_m7 import split_sums


def cs_coeffs(expr, y):
    '''(A, B, C) with expr == A*cos(y) + B*sin(y) - C, or None when y appears
       any other way (a square, a sum of angles left over, y itself).'''
    e = sp.expand(split_sums(expr, y))
    A = e.coeff(sp.cos(y))
    B = e.coeff(sp.sin(y))
    C = sp.expand(A*sp.cos(y) + B*sp.sin(y) - e)
    if A == 0 and B == 0:
        return None
    if any(t.has(y) for t in (A, B, C)):
        return None
    return A, B, C


def classify(expr, x):
    '''How a one-unknown equation 0 == expr in x can be solved.

           ('linear', e)   e == a cos x + b sin x + k:  sinANDcos and the others
           ('quad',   e)   e == p c^2 + q c s + r s^2 + k:  cs_quad_solver
           None            anything else (higher degree, linear AND squared
                           terms, x outside sin and cos)

       c^2 + s^2 = 1 is used once:  equal c^2 and s^2 coefficients with no cs
       term fold into the constant, and the result is linear.'''
    c, s = sp.Dummy('c'), sp.Dummy('s')
    e = sp.expand(split_sums(expr, x))
    e = e.subs({sp.cos(x): c, sp.sin(x): s})
    if e.has(x):
        return None
    try:
        P = sp.Poly(e, c, s)
    except sp.PolynomialError:
        return None
    if P.total_degree() > 2 or P.total_degree() < 1:
        return None
    g = lambda i, j: P.coeff_monomial(c**i * s**j)
    p, q, r, a, b, k = g(2, 0), g(1, 1), g(0, 2), g(1, 0), g(0, 1), g(0, 0)
    z = lambda v: bool(sp.sympify(v).is_zero)     # Float(0.0) == 0 is False
    if z(p) and z(q) and z(r):
        return ('linear', sp.expand(a*sp.cos(x) + b*sp.sin(x) + k))
    if z(q) and z(sp.simplify(p - r)):
        return ('linear', sp.expand(a*sp.cos(x) + b*sp.sin(x) + k + p))
    if z(a) and z(b):
        return ('quad', sp.expand(p*sp.cos(x)**2 + q*sp.cos(x)*sp.sin(x)
                                  + r*sp.sin(x)**2 + k))
    return None


def eliminate(e1, e2, y, x):
    '''The equation in x alone that two equations linear in cos(y), sin(y)
       leave once y is removed, classified as in classify(), or None.
       e1 and e2 are expressions, each equal to zero.'''
    c1 = cs_coeffs(e1, y)
    c2 = cs_coeffs(e2, y)
    if c1 is None or c2 is None:
        return None
    A1, B1, C1 = c1
    A2, B2, C2 = c2
    D = sp.expand(A1*B2 - A2*B1)
    if D == 0:
        return None                 # one equation is a multiple of the other
    if C1 == 0 and C2 == 0:
        new = D
    else:
        new = sp.expand((C1*B2 - C2*B1)**2 + (A1*C2 - A2*C1)**2 - D**2)
    if new == 0 or not new.has(x):
        return None
    return classify(new, x)


class cs_elim_transform(b3.Action):
    '''A transform, not a solver:  it emits equations, it does not set_solved().

       SUCCESS  a new one-unknown equation in the current unknown was appended
       FAILURE  no pair of two-unknown equations eliminates to a usable one, or
                every pair that does has already been used

       x is the current unknown (curr_unk);  y is any other unsolved unknown
       that shares two equations with it in eqns_2u.  Each pair is used once:
       the pair's two equations are remembered on the blackboard under
       'cs_elim_done'.'''

    def __init__(self):
        super(cs_elim_transform, self).__init__()
        self.Name = 'Cos Sin Elimination Transform'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')
        unknowns = bb.get('unknowns')
        two_unk = bb.get('eqns_2u') or []
        u = bb.get('curr_unk')
        if R is None or u is None or u.solved:
            return b3.FAILURE
        x = u.symbol
        done = bb.get('cs_elim_done') or set()

        #  the two-unknown equations holding x, grouped by the other unknown
        groups = {}
        for e in two_unk:
            expr = e.RHS - e.LHS
            us = get_unknowns(unknowns, expr)
            if len(us) != 2 or u not in us:
                continue
            other = us[0] if us[1] is u else us[1]
            groups.setdefault(other.symbol, []).append(e)

        for y, eqs in groups.items():
            for i in range(len(eqs)):
                for j in range(i + 1, len(eqs)):
                    key = (str(x), str(eqs[i]), str(eqs[j]))
                    if key in done:
                        continue
                    done.add(key)
                    e1 = eqs[i].RHS - eqs[i].LHS
                    e2 = eqs[j].RHS - eqs[j].LHS
                    got = eliminate(e1, e2, y, x)
                    if got is None or count_unknowns(unknowns, got[1]) != 1:
                        continue
                    kind, expr = got
                    new = kc.kequation(sp.Integer(0), expr)
                    R.kequation_aux_list.append(new)
                    R.register(new, f'eliminating {y} from two equations '
                                    '(Cramer\'s rule, then cos^2 + sin^2 = 1)',
                               parents=[eqs[i], eqs[j]])
                    u.add_solvemethod(f'{y} eliminated and ')
                    print(f'cs_elim: eliminated {y}, new equation in {x} ({kind})')
                    if self.BHdebug:
                        print('   ', new)
                    bb.set('cs_elim_done', done)
                    bb.set('Robot', R)
                    return b3.SUCCESS

        bb.set('cs_elim_done', done)
        return b3.FAILURE


#####################################################################
#
#   Test code
#

class TestSolver043(unittest.TestCase):
    '''cs_elim_transform:  the algebra on the two test-robot equation pairs that
       motivated it, then the leaf on a fake blackboard.  No pickle, no solve.'''

    def runTest(self):
        self.test_ceA_homogeneous_pair_gives_linear()
        self.test_ceB_scaled_squares_give_quad()
        self.test_ceC_rejects_y_outside_cos_sin()
        self.test_ceD_leaf_emits_one_equation_once()

    def setUp(self):
        self.th_1, self.th_2, self.th_5 = sp.symbols('th_1 th_2 th_5')
        (self.r13, self.r23, self.r33, self.Px, self.Py, self.Pz,
         self.a1, self.a5) = sp.symbols('r_13 r_23 r_33 Px Py Pz a_1 a_5')

    def test_ceA_homogeneous_pair_gives_linear(self):
        '''T6_080's pair:  both homogeneous in cos th_2, sin th_2, so the result
           is D = 0, linear in cos th_1, sin th_1.'''
        c1, s1 = sp.cos(self.th_1), sp.sin(self.th_1)
        c2, s2 = sp.cos(self.th_2), sp.sin(self.th_2)
        e1 = self.r33*c2 + (self.r13*c1 + self.r23*s1)*s2
        e2 = -self.Pz*c2 + (self.a1 - self.Px*c1 - self.Py*s1)*s2
        kind, new = eliminate(e1, e2, self.th_2, self.th_1)
        self.assertEqual(kind, 'linear')
        self.assertFalse(new.has(self.th_2))
        #  numeric:  choose th_1, th_2 and knowns making e1 = e2 = 0
        t1, t2 = 0.4, -1.1
        vals = {self.th_1: t1, self.th_2: t2, self.r13: 0.3, self.r23: -0.7,
                self.Px: 0.9, self.Py: 0.2, self.a1: 0.5}
        vals[self.r33] = float(-(0.3*sp.cos(t1) - 0.7*sp.sin(t1))*sp.tan(t2))
        vals[self.Pz] = float((0.5 - 0.9*sp.cos(t1) - 0.2*sp.sin(t1))*sp.tan(t2))
        self.assertLess(abs(float(e1.subs(vals))), 1e-12)
        self.assertLess(abs(float(e2.subs(vals))), 1e-12)
        self.assertLess(abs(float(new.subs(vals))), 1e-9)

    def test_ceB_scaled_squares_give_quad(self):
        '''T6_044's pair:  c5 = r13 s1 - r23 c1,  a5 s5 = Px s1 - Py c1.'''
        c1, s1 = sp.cos(self.th_1), sp.sin(self.th_1)
        e1 = sp.cos(self.th_5) - (self.r13*s1 - self.r23*c1)
        e2 = self.a5*sp.sin(self.th_5) - (self.Px*s1 - self.Py*c1)
        kind, new = eliminate(e1, e2, self.th_5, self.th_1)
        self.assertEqual(kind, 'quad')
        t1, t5, a5 = 0.7, 2.0, 0.3
        vals = {self.th_1: t1, self.a5: a5, self.r13: 0.4, self.Px: 0.1}
        #  solve the two equations for r23, Py at these angles
        vals[self.r23] = float((0.4*sp.sin(t1) - sp.cos(t5))/sp.cos(t1))
        vals[self.Py] = float((0.1*sp.sin(t1) - a5*sp.sin(t5))/sp.cos(t1))
        self.assertLess(abs(float(new.subs(vals))), 1e-9)

    def test_ceC_rejects_y_outside_cos_sin(self):
        c1 = sp.cos(self.th_1)
        e1 = sp.cos(self.th_2)**2 - c1
        e2 = sp.sin(self.th_2) - self.Px*c1
        self.assertIsNone(eliminate(e1, e2, self.th_2, self.th_1))
        e3 = self.th_2 + sp.sin(self.th_2) - c1
        self.assertIsNone(cs_coeffs(e3, self.th_2))

    def test_ceD_leaf_emits_one_equation_once(self):
        c1, s1 = sp.cos(self.th_1), sp.sin(self.th_1)
        c2, s2 = sp.cos(self.th_2), sp.sin(self.th_2)
        e1 = kc.kequation(sp.Integer(0), self.r33*c2 + (self.r13*c1 + self.r23*s1)*s2)
        e2 = kc.kequation(sp.Integer(0), -self.Pz*c2 + (self.a1 - self.Px*c1 - self.Py*s1)*s2)
        from ikbtbasics.ik_classes import Robot
        R = Robot()
        u1, u2 = kc.unknown(self.th_1), kc.unknown(self.th_2)
        bb = b3.Blackboard()
        for k, v in (('Robot', R), ('unknowns', [u1, u2]), ('eqns_2u', [e1, e2]),
                     ('curr_unk', u1)):
            bb.set(k, v)
        leaf = cs_elim_transform()
        tree = b3.BehaviorTree()
        tree.root = leaf
        self.assertEqual(tree.tick('cs_elim', bb), b3.SUCCESS)
        self.assertEqual(len(R.kequation_aux_list), 1)
        new = R.kequation_aux_list[0]
        self.assertEqual(count_unknowns([u1, u2], new.RHS), 1)
        #  the same pair is not used twice
        self.assertEqual(tree.tick('cs_elim again', bb), b3.FAILURE)


if __name__ == '__main__':
    suite = unittest.TestSuite()
    suite.addTest(TestSolver043())
    unittest.TextTestRunner(verbosity=2).run(suite)
