#!/usr/bin/python
#
#   numeric_ik.py --  numerical inverse kinematics by damped least squares
#
#   The numeric half of the hybrid method:  the hybrid solves a SIMPLIFIED arm
#   in closed form, and this module corrects that answer against the TRUE arm's
#   forward kinematics.  It is standalone -- it takes an FK callable, a Jacobian
#   callable, a seed and a target pose, and knows nothing about behavior trees,
#   blackboards or the hybrid branch -- so it can be validated on robots that
#   already solve exactly:  perturb a known-good solution, confirm it comes back.
#
#   Damped least squares (Levenberg-Marquardt):
#
#       dq = J'(JJ' + lam^2 I)^-1 e
#
#   behaves like Newton away from singularities and degrades gracefully to
#   gradient descent as lam grows, which is what a 6R arm needs at a wrist
#   singularity.  Convergence data and design notes: IKdocs/DEV_NOTES.md.
#
#   Two properties this module relies on:
#
#     - Sum-of-angle symbols never appear in T_06 or J66.  Every link carries
#       exactly one joint variable, so a DH link transform has nothing for a
#       th_23 to be;  SOA terms arise in the MATRIX equations
#       (matrix_equation.Ts) as the SOA scan rewrites them, and T_06 and J66
#       stay in raw joint variables.
#     - Every pvals entry is numeric (forward_kinematics() evaluates ca_i/sa_i).
#       pvals_numeric() below is the guard, not the conversion.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import numpy as np
import sympy as sp

import ikbtbasics.dh_analysis as da


#  The weight on the orientation error, w_rot, is a length per radian, and it
#  is an explicit argument everywhere:  the numerics cannot know the arm.
#  L_reach(M) is the one value every generated module uses -- half the arm's
#  stretched-out length, so a radian costs one mean reach (dh_analysis).


###############################################################################
#
#    Turning a pickled Mech into numeric callables
#

def pvals_numeric(M):
    '''Every entry of M.pvals as a float, with 'np.cos(...)' strings RESOLVED
       rather than dropped.

       Returns {Symbol: float}, and raises ValueError naming any entry that
       could not be reduced -- a silently-missing param becomes an extra
       lambdify argument and then an arity error a long way from here.

       A string entry references either another pvals entry ('np.cos(al_1)') or
       a literal ('np.sin(pi/4)'), so strings are resolved after the plainly
       numeric entries;  two passes, since one string could reference another.'''

    raw = dict(M.pvals or {})
    out = {}

    #  Pass 1: the entries that are already numbers.
    leftover = {}
    for k, v in raw.items():
        if isinstance(v, str):
            leftover[k] = v
            continue
        try:
            out[sp.sympify(k)] = float(v)
        except (TypeError, ValueError):
            leftover[k] = v

    #  Pass 2 (and 3): resolve the rest against what is known so far.
    for _ in range(2):
        if not leftover:
            break
        still = {}
        for k, v in leftover.items():
            expr = v
            if isinstance(expr, str):
                #  'np.cos(al_1)' -> 'cos(al_1)';  sympify maps pi to sp.pi.
                expr = expr.replace('np.', '')
            try:
                e = sp.sympify(expr).subs(out)
                out[sp.sympify(k)] = float(e)
            except (TypeError, ValueError, sp.SympifyError):
                still[k] = v
        if len(still) == len(leftover):
            break                      # made no progress; stop looping
        leftover = still

    if leftover:
        raise ValueError('pvals_numeric: could not reduce to numbers: %s'
                         % {str(k): v for k, v in leftover.items()})
    return out


#  dof_of() lived here.  The joint count is a fixed property of the DH table,
#  so it is now computed once in mechanism.__init__ and read as M.ndof.


def joint_symbols(M, ndof=None):
    '''The joint variables in CHAIN ORDER, one per real DH row.

       Read from the DH table via dh_analysis.joint_cell(), not R.variables:
       the unknown list has been extended with sum-of-angle variables, and the
       DH table is what fixes the order a q vector must be in.'''

    if ndof is None:
        ndof = M.ndof
    syms = []
    for r in range(ndof):
        (jr, jc), kind = da.joint_cell(M.DH, M.vv, r)
        cell = sp.sympify(M.DH[jr, jc])
        #  The cell is not always the bare joint variable:  Wrist's DH table
        #  holds 'B + pi/2', where the constant is a fixed part of the mechanism
        #  and the JOINT is the symbol inside.
        fs = sorted(cell.free_symbols, key=str)
        if len(fs) != 1:
            raise ValueError('joint_symbols: DH row %d joint cell %s does not '
                             'contain exactly one joint variable' % (r, cell))
        syms.append(fs[0])
    return syms


def _lambdify_checked(expr_matrix, syms, what):
    # TODO: verify this guard is EVER needed with current version of everything else.
    '''lambdify, after proving nothing is left un-substituted.

       A leftover free symbol is the failure this guards:  lambdify would accept
       it as a positional argument, and the caller would then be passing joint
       angles into a link-length slot.

       The nested [syms] makes lambdify generate a function of ONE sequence
       argument that unpacks itself, so the callable takes a q vector directly.
       (The flat form gives one parameter per symbol.)'''

    extra = sorted((expr_matrix.free_symbols - set(syms)), key=str)
    if extra:
        raise ValueError('numeric_ik: %s still contains %s -- pvals did not '
                         'resolve every parameter' % (what, [str(s) for s in extra]))
    return sp.lambdify([syms], expr_matrix, 'numpy')


def fk_callable(M, ndof=None):
    '''q -> 4x4 homogeneous transform, as pure numpy.  len(q) == M.ndof.'''
    pv = pvals_numeric(M)
    syms = joint_symbols(M, ndof)
    return _lambdify_checked(sp.Matrix(M.T_06).subs(pv), syms, 'T_06')


def jacobian_callable(M, ndof=None):
    '''q -> 6 x ndof Jacobian EXPRESSED IN THE HAND FRAME, frame N (that is what J66 is).

       ONLY THE FIRST ndof COLUMNS.  J66 is stored 6 x N (N DH rows), and the
       surplus columns are not zero -- a padded DH row of a 4-DOF arm, or
       Panda7's fixed flange row, still gets a column, as though its joint
       cell held a joint.  Handing those
       to the solver would let it move joints the arm does not have.

       Use jacobian_base() to rotate the result into the base frame, where the
       pose error lives.'''
    if ndof is None:
        ndof = M.ndof
    pv = pvals_numeric(M)
    syms = joint_symbols(M, ndof)
    J = sp.Matrix(M.J66).subs(pv)[:, :ndof]
    return _lambdify_checked(J, syms, 'J66')


def jacobian_base(T, J66):
    '''J_0 = blkdiag(R_06, R_06) . J_66.

       J66 is expressed in the hand frame N;  the residual is expressed in the base
       frame, so the two must be brought into the same frame or every step is
       rotated by an arbitrary amount.'''

    R = np.asarray(T)[:3, :3]
    Z = np.zeros((3, 3))
    Rot = np.vstack([np.hstack([R, Z]), np.hstack([Z, R])])
    return Rot @ np.asarray(J66)


###############################################################################
#
#    The residual and the metric
#

def rotation_angle_axis(Rerr):
    '''(theta, axis) of a rotation matrix, theta in [0, pi].

       Returns axis = [0,0,0] when theta is 0, so theta*axis is a usable
       rotation vector with no special case at the caller.

       Both degenerate cases are explicit:  near theta = 0 the axis is
       numerically meaningless (and the rotation vector vanishes anyway), and
       near theta = pi the skew part vanishes, so the axis must come from the
       symmetric part.'''

    Rerr = np.asarray(Rerr, dtype=float)

    #  theta via atan2 of the skew norm, NOT arccos((tr-1)/2).  arccos has an
    #  infinite derivative at R = I, so O(1e-16) rounding in the trace comes
    #  back as O(1e-8) radians -- times w_rot, an O(1e-6) floor on the metric,
    #  which is the regime the last DLS passes live in.  atan2 is linear in
    #  the perturbation and returns exactly 0.0 at R = I.
    skew = np.array([Rerr[2, 1] - Rerr[1, 2],
                     Rerr[0, 2] - Rerr[2, 0],
                     Rerr[1, 0] - Rerr[0, 1]])
    s = float(np.linalg.norm(skew))
    theta = float(np.arctan2(0.5 * s, (np.trace(Rerr) - 1.0) / 2.0))

    if theta < 1e-12:
        return 0.0, np.zeros(3)

    if theta < np.pi - 1e-6:
        return theta, skew / s                 # s = 2*sin(theta), never 0 here

    #  theta ~ pi:  the skew part is ~0, so use  R + I = 2 a a'  and take the
    #  best-conditioned column.
    Msym = Rerr + np.eye(3)
    j = int(np.argmax(np.linalg.norm(Msym, axis=0)))
    axis = Msym[:, j]
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return theta, np.zeros(3)
    return theta, axis / n


def pose_error(T, T_d, w_rot):
    '''(residual, metric) between the current pose T and the target T_d.

       residual is the 6-vector  e = [dp ; w_rot * theta * axis]  used by the
       LM step.  metric is its 2-norm,  sqrt(||dp||^2 + (w_rot*theta)^2),
       which convergence is thresholded on.

       THE METRIC IS THE NORM OF THE RESIDUAL, so the step (which minimises
       ||e||^2) and the acceptance and stopping tests minimise the same
       thing.  With an exact target the distinction does not matter;  at a
       target the arm cannot reach (m < 6, or out of reach) the minimum of
       ||dp|| + w_rot*theta and the minimum of ||e|| are at different
       joint-poses, and only one of them is where the step stops.  A norm,
       not its square, so it is in length units and one threshold means the
       same thing near and far from convergence.'''

    T = np.asarray(T, dtype=float)
    T_d = np.asarray(T_d, dtype=float)

    dp = T_d[:3, 3] - T[:3, 3]
    theta, axis = rotation_angle_axis(T_d[:3, :3] @ T[:3, :3].T)

    residual = np.concatenate([dp, w_rot * theta * axis])
    return residual, float(np.linalg.norm(residual))


def L_reach(M):
    '''The arm's length, dh_analysis.L_reach():  half its stretched-out
       length.  The rotation weight w_rot (one L_reach per radian), and every
       tolerance and range that must scale with the arm, use it.'''

    return float(da.L_reach(M.DH, M.pvals))


###############################################################################
#
#    The solver
#

#  THE `stationary` STOP.  At a target the arm cannot reach, the answer is
#  the joint-pose where no direction reduces ||e||:  the gradient J'e is zero
#  there.  J'e is EXACTLY the gradient of ||e||^2 / 2 with the geometric
#  Jacobian, rotation rows included (the rotation vector phi satisfies
#  phi' dphi = phi' omega), so this is a test of the real minimum, not of the
#  Gauss-Newton model of it.  Relative, ||J'e|| / (||J||_F ||e||), so it has
#  no units.  TWO LEVELS, because a step is accepted only if the metric goes
#  down, and a function-value test resolves a minimum only to about
#  sqrt(machine eps) ~ 1.5e-8:  measured on ICP5p5_A21, Brad and ArmRobo at
#  off-subspace targets, the relative gradient bottoms out anywhere from
#  1e-11 to 1.2e-8.
#    STATIONARY_REL    checked every iteration:  stop here, it is a minimum.
#                      Same distance to every printed digit in 12-20
#                      iterations, where waiting took 50-60.
#    STATIONARY_FLOOR  checked when no step improves (lam at lam_max):  a
#                      gradient this small is a minimum the float floor kept
#                      from reaching STATIONARY_REL;  a larger one is a real
#                      'lam_max' failure.
STATIONARY_REL = 1e-8
STATIONARY_FLOOR = 1e-6

def solve_numeric(fk, jac, q0, T_d, w_rot, tol=1e-9,
                  max_iter=100, lam0=1e-3, lam_min=1e-12, lam_max=1e12):
    '''Refine the seed q0 so that fk(q) matches T_d.  Damped least squares.

           fk    q -> 4x4        (from fk_callable)
           jac   q -> 6 x ndof in the hand frame  (from jacobian_callable)

       Returns a dict:  q, metric, iterations, converged, history, reason.
       reason is 'converged' (metric <= tol), 'stationary' (a local minimum
       of the metric that is not zero:  the target is out of reach, and
       metric is the remaining distance -- data, not a failure), 'lam_max'
       (no step improves and the gradient is not zero) or 'max_iter'.

       Never raises on a bad step:  a singular solve or a non-finite FK is a
       REJECTED step, which raises lam and tries again.  That is what the
       damping is for.

       The Jacobian's rotation rows are scaled by w_rot to match the residual's
       rotation block;  weighting one and not the other would solve a different
       problem than the one being measured.'''

    q = np.array(q0, dtype=float).flatten()
    lam = float(lam0)
    I6 = np.eye(6)
    #  For ndof < 6 the arm cannot reach a general 6-DOF pose, so DLS returns
    #  the best achievable step and `converged` may legitimately stay False.
    ndof = q.size
    W = np.diag([1.0, 1.0, 1.0, w_rot, w_rot, w_rot])

    def measure(qq):
        T = fk(qq)
        if not np.all(np.isfinite(T)):
            return None, np.inf
        return pose_error(T, T_d, w_rot=w_rot)

    e, m = measure(q)
    history = [m]
    reason = 'max_iter'

    for it in range(max_iter):
        if m <= tol:
            reason = 'converged'
            break

        T = fk(q)
        J = W @ jacobian_base(T, jac(q))
        grel = (np.linalg.norm(J.T @ e) / (np.linalg.norm(J) * m)
                if np.isfinite(m) else np.inf)
        if grel <= STATIONARY_REL:
            reason = 'stationary'
            break
        try:
            A = J @ J.T + (lam ** 2) * I6
            dq = J.T @ np.linalg.solve(A, e)
        except np.linalg.LinAlgError:
            lam = min(lam * 10.0, lam_max)
            if lam >= lam_max:
                reason = 'stationary' if grel <= STATIONARY_FLOOR else 'lam_max'
                break
            continue

        if not np.all(np.isfinite(dq)):
            lam = min(lam * 10.0, lam_max)
            if lam >= lam_max:
                reason = 'stationary' if grel <= STATIONARY_FLOOR else 'lam_max'
                break
            continue

        q_try = q + dq
        e_try, m_try = measure(q_try)

        if m_try < m:
            q, e, m = q_try, e_try, m_try
            lam = max(lam / 3.0, lam_min)
        else:
            lam = min(lam * 3.0, lam_max)
            if lam >= lam_max:
                reason = 'stationary' if grel <= STATIONARY_FLOOR else 'lam_max'
                break

        history.append(m)

    return {'q': q,
            'metric': m,
            'iterations': len(history) - 1,
            'converged': bool(m <= tol),
            'reason': reason if m > tol else 'converged',
            'history': history}


#####################################################################
#
#   Test code
#

import unittest


def _robot(name):
    '''Load a robot with the FK chatter suppressed.'''
    import contextlib
    import io
    from ikbtfunctions.ik_driver import load_robot
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        return load_robot(name)


class TestSolver022(unittest.TestCase):
    '''Numerical IK:  the callables, the residual, and convergence.

       Slow on a cold fk_eqns/ cache, since it loads Craig417 and Raven-II.'''

    def setUp(self):
        print('\n\n===============  Test numeric_ik  =====================')
        return

    def runTest(self):
        self.test_nikA_pvals_resolves_the_string_entries()
        self.test_nikB_fk_matches_the_independent_oracle()
        self.test_nikC_pose_error_is_zero_at_the_target()
        self.test_nikD_rotation_angle_axis_edge_cases()
        self.test_nikD2_generated_pose_error_is_the_same()
        self.test_nikE_converges_from_a_perturbed_exact_solution()
        self.test_nikF_jacobian_predicts_the_pose_change()
        self.test_nikG_convergence_is_quadratic()
        self.test_nikH_survives_the_wrist_singularity()
        self.test_nikI_sub_six_dof_arm()
        self.test_nikJ_stationary_at_an_unreachable_target()

    #  ---------------------------------------------------------------- pvals

    def test_nikA_pvals_resolves_the_string_entries(self):
        '''Craig417 and Raven-II are the two robots whose pvals carry invented
           ca_i/sa_i entries, and those symbols really do appear in T_06 -- so
           they must be RESOLVED to numbers.  dh_analysis.numeric_pvals() drops
           a non-numeric one, which would leave ca1 as a free symbol and a
           spurious lambdify argument.  (kin_cl has evaluated them since
           2026-09-03;  this asserts the property rather than the mechanism, so
           it still holds if the string fallback is ever taken.)'''

        fs = ' numeric_ik pvals FAIL'
        for name in ('Craig417', 'Raven-II'):
            M, R, unks = _robot(name)
            pv = pvals_numeric(M)
            for k, v in pv.items():
                self.assertTrue(np.isfinite(v),
                                fs + ' (%s: %s is not finite)' % (name, k))
            #  the whole point: T_06 has nothing left over
            left = sp.Matrix(M.T_06).subs(pv).free_symbols - set(joint_symbols(M))
            self.assertEqual(left, set(),
                             fs + ' (%s left %s unresolved)'
                             % (name, sorted(str(s) for s in left)))

        #  and a clean robot is unaffected
        M, R, unks = _robot('Puma')
        self.assertEqual(len(pvals_numeric(M)), len(M.pvals), fs + ' (Puma)')

    #  ------------------------------------------------------------------- FK

    def test_nikB_fk_matches_the_independent_oracle(self):
        '''The lambdified T_06 must agree with dh_analysis's pure-numpy Link_N
           chain.  Two independent paths to the same matrix is cheap insurance:
           a sign error or a transposed link would otherwise show up much later
           as "the numerics do not converge".'''

        fs = ' numeric_ik FK-vs-oracle FAIL'
        rng = np.random.RandomState(0)

        for name in ('Puma', 'KinovaLite', 'Craig417', 'ICP5p5_A21'):
            M, R, unks = _robot(name)
            ndof = M.ndof
            fk = fk_callable(M, ndof)
            rows, slots, kinds, defaulted = da.compile_rows(M.DH, M.pvals,
                                                            M.vv, ndof)
            for _ in range(4):
                q = [rng.uniform(-np.pi, np.pi) if k == 'rot'
                     else rng.uniform(-1.0, 1.0) for k in kinds]
                #  oracle: write the joint values into their DH slots
                rr = rows.copy()
                for r, (jr, jc) in enumerate(slots):
                    rr[jr, jc] = q[r]
                T_oracle = np.asarray(da.fk_numeric(rr, ndof), dtype=float)
                T_lam = fk(q)
                err = np.max(np.abs(T_lam - T_oracle))
                self.assertLess(err, 1e-9,
                                fs + ' (%s: max elementwise error %g)'
                                % (name, err))

    #  --------------------------------------------------------------- metric

    def test_nikC_pose_error_is_zero_at_the_target(self):
        fs = ' numeric_ik pose_error FAIL'
        M, R, unks = _robot('Puma')
        fk = fk_callable(M)
        q = [0.3, -0.4, 0.5, 0.6, -0.7, 0.8]
        T = fk(q)
        e, m = pose_error(T, T, 1.0)
        self.assertLess(np.max(np.abs(e)), 1e-12, fs + ' (residual not zero)')
        self.assertLess(m, 1e-12, fs + ' (metric not zero)')

        #  a pure translation of 0.1 must read as exactly 0.1
        T2 = T.copy()
        T2[0, 3] += 0.1
        e, m = pose_error(T, T2, 1.0)
        self.assertAlmostEqual(m, 0.1, places=9,
                               msg=fs + ' (translation not measured in length units)')

        #  a pure rotation of 0.2 rad must read as w_rot * 0.2
        c, s = np.cos(0.2), np.sin(0.2)
        Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        T3 = T.copy()
        T3[:3, :3] = Rz @ T[:3, :3]
        e, m = pose_error(T, T3, w_rot=3.0)
        self.assertAlmostEqual(m, 3.0 * 0.2, places=9,
                               msg=fs + ' (w_rot not applied to the angle)')

        #  both at once:  the metric is the 2-norm of the residual, so a
        #  0.3 translation and a rotation worth 0.4 read as 0.5, not 0.7
        T4 = T3.copy()
        T4[0, 3] += 0.3
        e, m = pose_error(T, T4, w_rot=2.0)
        self.assertAlmostEqual(m, 0.5, places=9,
                               msg=fs + ' (metric is not the norm of the residual)')
        self.assertAlmostEqual(m, float(np.linalg.norm(e)), places=12,
                               msg=fs + ' (metric and residual disagree)')

    def test_nikD_rotation_angle_axis_edge_cases(self):
        '''Identity and the theta = pi case, which is where the skew part
           vanishes and a naive axis extraction divides by zero.'''

        fs = ' numeric_ik angle/axis FAIL'
        th, ax = rotation_angle_axis(np.eye(3))
        self.assertEqual(th, 0.0, fs + ' (identity should be 0)')
        self.assertLess(np.linalg.norm(ax), 1e-15, fs + ' (identity axis)')

        #  exactly pi about x
        Rpi = np.diag([1.0, -1.0, -1.0])
        th, ax = rotation_angle_axis(Rpi)
        self.assertAlmostEqual(th, np.pi, places=6, msg=fs + ' (pi angle)')
        self.assertAlmostEqual(abs(ax[0]), 1.0, places=6,
                               msg=fs + ' (pi axis should be +-x, got %s)' % ax)

        #  round trip a known rotation
        for angle in (0.05, 0.7, 2.5, np.pi - 1e-3):
            c, s = np.cos(angle), np.sin(angle)
            Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
            th, ax = rotation_angle_axis(Rz)
            self.assertAlmostEqual(th, angle, places=6,
                                   msg=fs + ' (angle %g)' % angle)
            self.assertAlmostEqual(abs(ax[2]), 1.0, places=6,
                                   msg=fs + ' (axis for %g)' % angle)

    def test_nikD2_generated_pose_error_is_the_same(self):
        '''The generated IK carries its own copy of pose_error()
           (POSE_ERROR_CORE, output_numeric_common.py), since it cannot import
           IKBT.  Both copies must give the same residual and metric, or the
           generated fk_error and the checks that test it measure different
           things.  Random pairs, plus a rotation of exactly pi and one just
           under it, where the axis is found a different way.'''

        from ikbtfunctions.output_numeric_common import POSE_ERROR_CORE
        fs = ' numeric_ik vs generated pose_error FAIL'
        ns = {'np': np, 'W_ROT': 1.0}
        exec(POSE_ERROR_CORE.replace('from math import', '#'), ns)

        def rot(axis, angle):
            a = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K

        rng = np.random.RandomState(11)
        cases = []
        for _ in range(20):
            cases.append((rng.randn(3), rng.uniform(0, np.pi), rng.randn(3)))
        cases += [([1, 0, 0], np.pi, [0.1, 0, 0]),
                  ([0, 1, 1], np.pi - 1e-7, [0, 0, 0]),
                  ([0, 0, 1], 0.0, [0, 0, 0])]
        for axis, angle, dp in cases:
            T = np.eye(4)
            T[:3, :3] = rot(rng.randn(3), rng.uniform(0, np.pi))
            T[:3, 3] = rng.randn(3)
            T_d = T.copy()
            T_d[:3, :3] = rot(axis, angle) @ T[:3, :3]
            T_d[:3, 3] += dp
            for w in (0.5, 1.7):
                e1, m1 = pose_error(T, T_d, w)
                e2, m2 = ns['pose_error'](T, T_d, w)
                self.assertLess(np.max(np.abs(e1 - e2)), 1e-14, fs + ' (residual)')
                self.assertLess(abs(m1 - m2), 1e-14, fs + ' (metric)')

    #  ----------------------------------------------------------- the solver

    def test_nikE_converges_from_a_perturbed_exact_solution(self):
        '''The core claim.  Take a pose generated BY the FK, perturb the joints,
           and confirm the solver walks back to that pose.

           Uses a pose the arm can certainly reach, so a failure here is the
           solver's and not the target's.'''

        fs = ' numeric_ik convergence FAIL'
        rng = np.random.RandomState(7)

        for name in ('Puma', 'KinovaLite'):
            M, R, unks = _robot(name)
            fk = fk_callable(M)
            jac = jacobian_callable(M)

            #  w_rot and the tolerance both scale with the arm (L_reach), so
            #  the same demand is made of a large arm and a small one.
            w = L_reach(M)
            tol = 1e-8 * w

            q_true = np.array([0.4, -0.6, 0.7, 0.9, -0.5, 0.3])
            T_d = fk(q_true)

            for trial in range(3):
                q0 = q_true + rng.uniform(-0.15, 0.15, 6)
                res = solve_numeric(fk, jac, q0, T_d, w_rot=w, tol=tol,
                                    max_iter=200)
                self.assertTrue(res['converged'],
                                fs + ' (%s trial %d: metric %g after %d iters, %s)'
                                % (name, trial, res['metric'],
                                   res['iterations'], res['reason']))
                #  the metric must be monotone non-increasing -- LM rejects
                #  any step that would make it worse
                h = res['history']
                self.assertTrue(all(h[i + 1] <= h[i] + 1e-12
                                    for i in range(len(h) - 1)),
                                fs + ' (%s: metric went UP)' % name)

    def test_nikF_jacobian_predicts_the_pose_change(self):
        '''J_0 must actually be the derivative of the pose, in the base frame.

           Checked by finite difference, because a Jacobian in the WRONG FRAME
           still looks plausible -- it has the right size and it changes with q
           -- and would show up only as slow or failed convergence.  This is the
           test that catches a missing blkdiag(R,R).'''

        fs = ' numeric_ik Jacobian FAIL'
        M, R, unks = _robot('Puma')
        fk = fk_callable(M)
        jac = jacobian_callable(M)

        q = np.array([0.35, -0.55, 0.65, 0.85, -0.45, 0.25])
        T0 = fk(q)
        J0 = jacobian_base(T0, jac(q))

        h = 1e-7
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = h
            T1 = fk(q + dq)

            #  finite-difference twist, base frame
            dp = (T1[:3, 3] - T0[:3, 3]) / h
            th, ax = rotation_angle_axis(T1[:3, :3] @ T0[:3, :3].T)
            dw = (th / h) * ax

            self.assertLess(np.linalg.norm(dp - J0[:3, i]), 1e-4,
                            fs + ' (column %d translation: fd %s vs J %s)'
                            % (i, dp, J0[:3, i]))
            self.assertLess(np.linalg.norm(dw - J0[3:, i]), 1e-4,
                            fs + ' (column %d rotation: fd %s vs J %s)'
                            % (i, dw, J0[3:, i]))


    def test_nikG_convergence_is_quadratic(self):
        """The error must roughly SQUARE each step near the solution.

           This is what distinguishes a real Gauss-Newton step from any old
           descent direction:  a wrong-but-plausible Jacobian (mis-scaled, or
           in the wrong frame) still converges, just linearly.  Measured
           sequence on Puma:  1.9e-01  1.6e-02  3.4e-04  1.0e-07  2.3e-15."""

        fs = ' numeric_ik quadratic FAIL'
        M, R, unks = _robot('Puma')
        fk, jac = fk_callable(M), jacobian_callable(M)
        q_true = np.array([0.4, -0.6, 0.7, 0.9, -0.5, 0.3])
        T_d = fk(q_true)
        q0 = q_true + np.array([.15, -.12, .1, .13, -.11, .09])

        res = solve_numeric(fk, jac, q0, T_d, w_rot=1.0, tol=1e-13,
                            max_iter=60)
        self.assertTrue(res['converged'], fs + ' (did not converge)')
        h = [x for x in res['history'] if x > 0]
        self.assertGreaterEqual(len(h), 4, fs + ' (too few steps to judge)')

        #  e_{k+1} <= C e_k^2 over the middle of the run.  Loose C, because the
        #  point is the ORDER, not the constant.
        ok = 0
        for i in range(1, len(h) - 1):
            if h[i + 1] <= 100.0 * h[i] ** 2 + 1e-14:
                ok += 1
        self.assertGreaterEqual(ok, 2,
                                fs + ' (no quadratic steps in %s)'
                                % ['%.1e' % x for x in h])

    def test_nikH_survives_the_wrist_singularity(self):
        """th_5 = 0 makes Puma joints 4 and 6 colinear, so J loses rank and an
           undamped Newton step is singular by construction.  Damped least
           squares must still get there -- this is the whole reason the plan
           specified LM rather than plain gradient descent."""

        fs = ' numeric_ik singularity FAIL'
        M, R, unks = _robot('Puma')
        fk, jac = fk_callable(M), jacobian_callable(M)

        q_s = np.array([0.3, -0.5, 0.6, 0.7, 0.0, 0.2])   # th_5 = 0
        T_d = fk(q_s)

        #  confirm the premise: the Jacobian really is rank-deficient there
        J = jacobian_base(fk(q_s), jac(q_s))
        self.assertLess(np.linalg.matrix_rank(J, tol=1e-9), 6,
                        fs + ' (test premise: J should be singular at th_5=0)')

        rng = np.random.RandomState(3)
        for t in range(4):
            q0 = q_s + rng.uniform(-0.1, 0.1, 6)
            res = solve_numeric(fk, jac, q0, T_d, w_rot=1.0, tol=1e-9,
                                max_iter=300)
            self.assertTrue(res['converged'],
                            fs + ' (trial %d: metric %g, %s)'
                            % (t, res['metric'], res['reason']))

    def test_nikI_sub_six_dof_arm(self):
        """A 4-DOF table padded to 6 rows must use 4 joints, not 6.

           ICP5p5_A21 is the case:  M.ndof must say 4, the Jacobian must be
           6x4 (J66 is stored 6x6 with NON-zero surplus columns), and a
           reachable target must still converge."""

        fs = ' numeric_ik sub-6-DOF FAIL'
        M, R, unks = _robot('ICP5p5_A21')
        n = M.ndof
        self.assertEqual(n, 4, fs + ' (M.ndof said %d)' % n)

        fk, jac = fk_callable(M), jacobian_callable(M)
        q = np.array([0.3, 0.2, 0.4, 0.5])
        self.assertEqual(jac(q).shape, (6, 4),
                         fs + ' (Jacobian should be 6x%d)' % n)

        T_d = fk(q)
        res = solve_numeric(fk, jac, q + 0.1, T_d, w_rot=1.0, tol=1e-9,
                            max_iter=200)
        self.assertTrue(res['converged'],
                        fs + ' (reachable target: metric %g)' % res['metric'])


    def test_nikJ_stationary_at_an_unreachable_target(self):
        """A 4-DOF arm cannot reach a general end-effector-pose.  DLS must
           stop as 'stationary' (not 'lam_max'), at a joint-pose that is a
           local minimum of the metric:  no small move of any joint, either
           way, gets closer."""

        fs = ' numeric_ik stationary FAIL'
        M, R, unks = _robot('ICP5p5_A21')
        fk, jac = fk_callable(M), jacobian_callable(M)
        w = L_reach(M)
        rng = np.random.RandomState(3)
        for trial in range(3):
            q0 = rng.uniform(-np.pi, np.pi, M.ndof)
            T_d = fk(q0).copy()
            #  off the subspace:  turn the hand 0.3 rad about a random axis
            a = rng.normal(size=3)
            a /= np.linalg.norm(a)
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            T_d[:3, :3] = (np.eye(3) + np.sin(0.3) * K
                           + (1 - np.cos(0.3)) * K @ K) @ T_d[:3, :3]
            res = solve_numeric(fk, jac, q0, T_d, w_rot=w, max_iter=200)
            self.assertEqual(res['reason'], 'stationary',
                             fs + ' (trial %d: %s, metric %g after %d)'
                             % (trial, res['reason'], res['metric'],
                                res['iterations']))
            self.assertFalse(res['converged'], fs + ' (an unreachable target converged)')
            self.assertGreater(res['metric'], 1e-3, fs + ' (distance should not be 0)')
            m = res['metric']
            for i in range(M.ndof):
                for h in (1e-4, -1e-4):
                    q = res['q'].copy()
                    q[i] += h
                    m2 = pose_error(fk(q), T_d, w)[1]
                    self.assertGreaterEqual(m2, m - 1e-12 * w,
                                            fs + ' (joint %d moved %g got closer:'
                                            ' %.15g < %.15g)' % (i, h, m2, m))


def run_test():
    print('\n\n===============  Test numeric_ik  =====================')
    unittest.main(module=__name__, exit=False, argv=['numeric_ik'])


if __name__ == '__main__':
    run_test()
