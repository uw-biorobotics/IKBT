#!/usr/bin/python
#
#   nullspace.py --  numeric tools for a redundant arm at one joint-pose
#
#       row_space(J, m)              J_m:  the m independent rows of J
#       null_basis(J, free, m)       N = dq/dpsi = [I ; -J_s^-1 J_p]   (n x kr)
#       cond_pair(J, m, free)        cond(J_m), cond(J_s):  the two guards
#       manipulability(J, m)         w = sqrt(det(J_m J_m^T))
#       jl_merit(q, limits, beta)    M = prod of smootherstep joint-limit merits
#       nullspace(J, m, free, w_rot) all of the above at once, as a dict
#       merit(J, m, q, limits, ...)  w, or w * M when limits are given
#
#   IKdocs/redundancy_design.md §4.4, IKdocs/redundant_arms_feasibility.md
#   §2-§6.  Everything needs only the Jacobian at q:  no closed form, no
#   target, no branch index.  This module is the TEST ORACLE for the
#   generated nullspace_<R>(q), in the role numeric_ik plays for the DLS.
#
#   N IS A NULL-SPACE BASIS IN CHART COORDINATES.  The free joints psi label
#   the self-motion (a chart);  moving q along N changes the joint-pose
#   without moving the end effector, and N is exactly the derivative dq/dpsi
#   of the closed form q(psi) on whichever branch passes through q.  Its rows
#   for the free joints are the identity.
#
#   TWO GUARDS, BOTH ADVISORY.  cond_J = cond(J_m) says whether the ARM is
#   near a singularity (the hand cannot move some way).  cond_Js = cond(J_s)
#   says whether psi is a good COORDINATE here:  where J_s is singular the
#   self-motion turns back with respect to psi, N blows up, and two branches
#   of q(psi) merge -- while the arm itself may be perfectly regular.  An arm
#   singularity is always a chart singularity;  not the reverse.
#
#   THE SCALED JACOBIAN.  J's top rows are lengths and its bottom rows are
#   dimensionless, so a condition number or a manipulability of the raw J
#   changes with the length unit.  cond_pair, manipulability and merit take
#   J as given;  nullspace() and merit() scale its rotation rows by w_rot
#   first, as cond_<R>() and the DLS do.  N does not depend on the scaling:
#   scaling rows does not change a null space.
#
#   m < 6:  J has 6 rows but rank m, so J_m is taken from the SVD,
#   J_m = U_m^T J (m x n).  Its null space is J's, wherever J has rank m.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import unittest

import numpy as np

BETA = 0.1          # joint-limit band:  the outer 10% of each range at each end


def scale_rows(J, w_rot):
    '''J with its rotation rows (3..5) multiplied by w_rot.'''
    J = np.array(J, dtype=float)
    if J.shape[0] == 6:
        J[3:] *= w_rot
    return J


def row_space(J, m):
    '''J_m = U_m^T J (m x n):  J's m dominant rows, from the SVD.  For a J
       that already has m rows, J itself.'''
    J = np.asarray(J, dtype=float)
    if J.shape[0] == m:
        return J
    U, s, Vt = np.linalg.svd(J, full_matrices=False)
    return s[:m, None] * Vt[:m]


def _free_solved(n, free):
    free = list(free)
    return free, [i for i in range(n) if i not in free]


def null_basis(J, free, m=None):
    '''N = dq/dpsi (n x kr), joint order:  the rows of the free joints (the
       indices in `free`) are the identity, the rest -J_s^-1 J_p, by a linear
       solve.  m defaults to n - len(free).  All NaN where J_s is singular
       (a chart singularity:  N does not exist there).'''
    J = np.asarray(J, dtype=float)
    n = J.shape[1]
    free, solved = _free_solved(n, free)
    m = n - len(free) if m is None else m
    Jm = row_space(J, m)
    N = np.zeros((n, len(free)))
    N[free, :] = np.eye(len(free))
    try:
        N[solved, :] = -np.linalg.solve(Jm[:, solved], Jm[:, free])
    except np.linalg.LinAlgError:
        N[:] = np.nan
    return N


def _cond(A):
    s = np.linalg.svd(A, compute_uv=False)
    return float(s[0] / s[-1]) if s[-1] > 0 else float('inf')


def cond_pair(J, m, free):
    '''(cond(J_m), cond(J_s)):  is the arm near a singularity, and is psi a
       good coordinate here.  inf where singular.'''
    Jm = row_space(J, m)
    free, solved = _free_solved(Jm.shape[1], free)
    return _cond(Jm), _cond(Jm[:, solved])


def manipulability(J, m):
    '''Yoshikawa's w = sqrt(det(J_m J_m^T)):  the product of the m largest
       singular values.  (sqrt(det(J J^T)) itself is 0 when m < 6.)'''
    s = np.linalg.svd(np.asarray(J, dtype=float), compute_uv=False)
    return float(np.prod(s[:m]))


def smootherstep(t):
    '''6t^5 - 15t^4 + 10t^3 on [0, 1], clamped:  0 at 0, 1 at 1, with zero
       first and second derivatives at both ends.'''
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (t * (6 * t - 15) + 10)


def jl_merit(q, limits, beta=BETA):
    '''M = prod_i mu_i:  1 while every joint is in the middle (1 - 2 beta) of
       its range, falling smoothly to 0 at a limit (feasibility §6.1).  Each
       joint is normalized to u in [0, 1], so revolute and prismatic joints
       compare.  limits None:  1.0, no preference.'''
    if limits is None:
        return 1.0
    lim = np.asarray(limits, dtype=float)
    u = (np.asarray(q, dtype=float) - lim[:, 0]) / (lim[:, 1] - lim[:, 0])
    mu = np.minimum(smootherstep(u / beta), smootherstep((1 - u) / beta))
    return float(np.prod(mu))


def nullspace(J, m, free, w_rot=1.0):
    '''The analysis of one joint-pose, from its Jacobian:  a dict of

           N                dq/dpsi, n x kr (null_basis)
           cond_J, cond_Js  the two guards, on the scaled Jacobian
           manipulability   w, on the scaled Jacobian'''
    Js = scale_rows(J, w_rot)
    cJ, cJs = cond_pair(Js, m, free)
    return {'N': null_basis(J, free, m), 'cond_J': cJ, 'cond_Js': cJs,
            'manipulability': manipulability(Js, m)}


def merit(J, m, q=None, limits=None, w_rot=1.0, beta=BETA):
    '''What the redundant search maximizes:  w, or w * M when limits are
       given (redundancy_design.md §4.4).'''
    w = manipulability(scale_rows(J, w_rot), m)
    return w if limits is None else w * jl_merit(q, limits, beta)


#####################################################################
#
#   Test code
#

def _planar_J(q, L):
    '''Planar nR, by hand:  rows x, y, phi.  Column i is
       [-(y_e - y_i), x_e - x_i, 1], the joint origins at the partial sums.'''
    c = np.cumsum(q)
    px = np.concatenate([[0], np.cumsum(L * np.cos(c))])
    py = np.concatenate([[0], np.cumsum(L * np.sin(c))])
    n = len(q)
    return np.array([[-(py[-1] - py[i]) for i in range(n)],
                     [px[-1] - px[i] for i in range(n)],
                     [1.0] * n])


def _planar4r_given_th1(x, y, phi, th1, L, elbow):
    '''Planar4R's closed form with th_1 given, by hand:  the wrist (joint 4)
       is fixed by T, joint 2 by th_1, and th_2, th_3 are a two-link IK
       between them;  th_4 closes the orientation.'''
    wx, wy = x - L[3] * np.cos(phi), y - L[3] * np.sin(phi)
    j2x, j2y = L[0] * np.cos(th1), L[0] * np.sin(th1)
    dx, dy = wx - j2x, wy - j2y
    c3 = (dx * dx + dy * dy - L[1] ** 2 - L[2] ** 2) / (2 * L[1] * L[2])
    th3 = elbow * np.arccos(c3)
    a = np.arctan2(dy, dx) - np.arctan2(L[2] * np.sin(th3),
                                        L[1] + L[2] * np.cos(th3))
    th2 = a - th1
    return np.array([th1, th2, th3, phi - th1 - th2 - th3])


def _model(name):
    from ikbtfunctions.ik_robots import robot_params
    from ikbtbasics.subspace import arm_numeric
    dh, vv, params, pvals, unks = robot_params(name)
    return arm_numeric(dh, vv, pvals, unks)


class TestSolver039(unittest.TestCase):
    '''Null space, guards and merits, against arms worked by hand.'''

    rng = np.random.default_rng(39)

    def runTest(self):
        self.test_nsA_jacobian_from_dh()
        self.test_nsB_basis_annihilates_and_is_a_chart()
        self.test_nsC_basis_is_dq_dpsi()
        self.test_nsD_cauchy_binet()
        self.test_nsE_spatial_and_kr2()
        self.test_nsF_unit_invariance()
        self.test_nsG_chart_singularity()
        self.test_nsH_joint_limit_merit()

    def test_nsA_jacobian_from_dh(self):
        '''subspace.arm_numeric on Planar4R:  its x, y, wz rows are the
           hand-written planar Jacobian, and its columns a finite difference
           of its FK.'''
        fk, jac = _model('Planar4R')
        for _ in range(5):
            q = self.rng.uniform(-np.pi, np.pi, 4)
            J = jac(q)
            np.testing.assert_allclose(J[[0, 1, 5]], _planar_J(q, np.ones(4)),
                                       atol=1e-12)
            np.testing.assert_allclose(J[[2, 3, 4]], 0, atol=1e-12)
            h = 1e-7
            for i in range(4):
                dq = np.zeros(4)
                dq[i] = h
                dp = (fk(q + dq)[:3, 3] - fk(q - dq)[:3, 3]) / (2 * h)
                np.testing.assert_allclose(J[:3, i], dp, atol=1e-7)

    def test_nsB_basis_annihilates_and_is_a_chart(self):
        '''J N = 0, and N's free rows are the identity, for every free joint
           of Planar4R, from the full 6-row J (m = 3 by the SVD).'''
        fk, jac = _model('Planar4R')
        q = self.rng.uniform(-np.pi, np.pi, 4)
        J = jac(q)
        for f in range(4):
            N = null_basis(J, [f], 3)
            self.assertEqual(N.shape, (4, 1))
            self.assertEqual(N[f, 0], 1.0)
            np.testing.assert_allclose(J @ N, 0, atol=1e-12)
        #  the planar 3-row J gives the same N:  row_space of a 3-row J is J
        np.testing.assert_allclose(null_basis(J[[0, 1, 5]], [0]),
                                   null_basis(J, [0], 3), atol=1e-12)

    def test_nsC_basis_is_dq_dpsi(self):
        '''N = dq/dpsi of the closed form:  a finite difference of Planar4R's
           q(th_1), worked by hand, on both elbow branches.'''
        L = np.ones(4)
        fk, jac = _model('Planar4R')
        q0 = np.array([0.3, 0.7, -0.9, 0.4])
        T = fk(q0)
        x, y, phi = T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])
        for elbow in (1, -1):
            q = _planar4r_given_th1(x, y, phi, q0[0], L, elbow)
            np.testing.assert_allclose(fk(q), T, atol=1e-12)
            h = 1e-6
            dq = (_planar4r_given_th1(x, y, phi, q0[0] + h, L, elbow) -
                  _planar4r_given_th1(x, y, phi, q0[0] - h, L, elbow)) / (2 * h)
            np.testing.assert_allclose(null_basis(jac(q), [0], 3)[:, 0], dq,
                                       atol=1e-7)

    def test_nsD_cauchy_binet(self):
        '''kr = 1:  the generalized cross product nu of J_m's rows,
           nu_i = (-1)^i det(J_m without column i), is a null vector with no
           division;  ||nu|| = w (Cauchy-Binet) and N = nu / nu_psi.'''
        for _ in range(5):
            q = self.rng.uniform(-np.pi, np.pi, 4)
            Jm = _planar_J(q, np.array([1.0, 0.8, 0.6, 0.3]))
            nu = np.array([(-1) ** i * np.linalg.det(np.delete(Jm, i, 1))
                           for i in range(4)])
            self.assertAlmostEqual(manipulability(Jm, 3), np.linalg.norm(nu),
                                   places=12)
            self.assertAlmostEqual(manipulability(Jm, 3),
                                   np.sqrt(np.linalg.det(Jm @ Jm.T)), places=12)
            for f in range(4):
                np.testing.assert_allclose(null_basis(Jm, [f])[:, 0],
                                           nu / nu[f], atol=1e-10)

    def test_nsE_spatial_and_kr2(self):
        '''Planar5R (kr = 2) and the spatial arms RR7, Panda7, RailPanda8:
           J N = 0, and N spans the SVD null space (principal angles 0).'''
        for name, m, n in [('Planar5R', 3, 5), ('RR7', 6, 7),
                           ('Panda7', 6, 7), ('RailPanda8', 6, 8)]:
            fk, jac = _model(name)
            q = self.rng.uniform(-1.5, 1.5, n)
            J = jac(q)
            kr = n - m
            free = list(range(kr)) if name != 'RailPanda8' else [0, 3]
            N = null_basis(J, free, m)
            np.testing.assert_allclose(J @ N, 0, atol=1e-10, err_msg=name)
            V = np.linalg.svd(J)[2][m:].T                  # n x kr
            Q = np.linalg.qr(N)[0]
            cosines = np.linalg.svd(V.T @ Q, compute_uv=False)
            np.testing.assert_allclose(cosines, 1, atol=1e-10, err_msg=name)

    def test_nsF_unit_invariance(self):
        '''Planar4R in millimetres, with w_rot scaled to match:  the guards
           do not change, w grows by 1000^m, N does not change.'''
        fk, jac = _model('Planar4R')
        q = self.rng.uniform(-np.pi, np.pi, 4)
        J = jac(q)
        Jmm = J.copy()
        Jmm[:3] *= 1000
        a = nullspace(J, 3, [0], w_rot=1.0)
        b = nullspace(Jmm, 3, [0], w_rot=1000.0)
        self.assertAlmostEqual(a['cond_J'], b['cond_J'], places=8)
        self.assertAlmostEqual(a['cond_Js'], b['cond_Js'], places=8)
        self.assertAlmostEqual(b['manipulability'] / a['manipulability'],
                               1e9, delta=1e-3)
        np.testing.assert_allclose(a['N'], b['N'], atol=1e-12)

    def test_nsG_chart_singularity(self):
        '''Planar4R with th_1 free, at th_3 = 0:  links 2 and 3 in line, so
           J_s (joints 2..4) is singular -- th_1 is a bad coordinate there --
           while the arm itself is regular.  cond_J does not see it;
           cond_Js does.'''
        fk, jac = _model('Planar4R')
        q = np.array([0.4, 0.9, 0.0, 0.6])
        ns = nullspace(jac(q), 3, [0])
        self.assertLess(ns['cond_J'], 100)
        self.assertGreater(ns['cond_Js'], 1e12)
        #  th_4 free instead:  a fine coordinate at the same joint-pose
        self.assertLess(nullspace(jac(q), 3, [3])['cond_Js'], 100)

    def test_nsH_joint_limit_merit(self):
        '''1 in the middle, 0 at a limit, smootherstep between, product over
           joints, flat to second order at the band edge.'''
        lim = [[-1.0, 1.0], [0.0, 10.0]]
        self.assertEqual(jl_merit([0.0, 5.0], lim), 1.0)
        self.assertEqual(jl_merit([-1.0, 5.0], lim), 0.0)
        self.assertEqual(jl_merit([0.0, 10.0], lim), 0.0)
        self.assertEqual(jl_merit([0.0, 5.0], None), 1.0)
        #  u = beta / 2 on joint 1 (q = -0.9), u = 1 - beta / 2 on joint 2:
        #  each mu = smootherstep(0.5) = 0.5
        self.assertAlmostEqual(jl_merit([-0.9, 9.5], lim), 0.25, places=12)
        #  C2 at the band edge u = beta (q = -0.8):  difference quotients.
        #  Inside the band mu' ~ 30 (1 - t)^2 / (beta * range), so the
        #  quotient goes as h^2.
        h = 1e-5
        f = lambda x: jl_merit([x, 5.0], lim)
        self.assertLess(abs(f(-0.8 + h) - f(-0.8 - h)) / (2 * h), 1e-6)
        #  and the polynomial itself:  s' and s'' vanish at 0 and 1
        p = np.poly1d([6, -15, 10, 0, 0, 0])
        for t in (0.0, 1.0):
            self.assertEqual(p.deriv(1)(t), 0.0)
            self.assertEqual(p.deriv(2)(t), 0.0)
        for t in (0.0, 0.3, 0.5, 1.0):
            self.assertAlmostEqual(smootherstep(t), p(t), places=15)
        #  merit:  w alone, or w * M
        J = _planar_J(np.array([0.2, 0.5, 0.7, 0.1]), np.ones(4))
        lim4 = [[-1, 1]] * 4
        q = [0.2, 0.5, 0.95, 0.1]
        self.assertEqual(merit(J, 3), manipulability(J, 3))
        self.assertAlmostEqual(merit(J, 3, q, lim4),
                               manipulability(J, 3) * jl_merit(q, lim4))


def run_test():
    print('\n\n==========  Test null space, guards and merits  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver039)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
