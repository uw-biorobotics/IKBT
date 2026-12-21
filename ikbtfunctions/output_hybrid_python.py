#!/usr/bin/python
#
#   output_hybrid_python.py --  generated python for the HYBRID method
#
#   The hybrid method answers a robot IKBT cannot solve in closed form by
#   solving a SIMPLIFIED arm -- one DH parameter moved, cheapest in task-space
#   displacement -- and then correcting that answer numerically against the arm
#   the user actually asked about.  Neither half is an answer on its own:  the
#   closed form is exact for the wrong robot, and the numeric step needs a seed
#   good enough to land in the right basin.
#
#   WHAT THE USER GETS, for a hybrid robot called KinovaLite:
#
#       IK_hybrid_KinovaLite.py            <- the top level, both phases
#         imports IK_equationsKinovaLite_d_5_0.py    approximate arm, closed form
#         imports FK_numericKinovaLite_d_5_0.py      approximate arm, FK
#         imports FK_numericKinovaLite.py            TRUE arm, FK *and Jacobian*
#
#   FOUR FILES, NOT ONE.  The thing that goes wrong with this method is
#   confusing the two arms.  A file per arm, named for the arm it describes,
#   makes that mistake visible, and leaves the top level short enough to read
#   in one sitting.
#
#   THE ENTRY POINTS:
#
#       ikin_<Robot>_approx(T)              PHASE I.  Every closed-form
#                                           solution of the APPROXIMATE arm
#                                           for the goal pose T.
#       refine_seed_<Robot>(T, q_seed)      PHASE IIa.  Damped least squares
#                                           against the TRUE arm's forward
#                                           kinematics, starting from q_seed.
#       refine_all_<Robot>(T)               PHASE II.  Phase IIa applied to
#                                           every seed Phase I returned.
#
#   WHY PHASE IIa TAKES A JOINT VECTOR AND NOT AN INDEX.  A serial arm's IK
#   branches -- elbow up and down, wrist flipped -- are genuinely different
#   postures, and which one is wanted depends on obstacles, joint limits and
#   where the arm is now, none of which this code knows.  Damped least squares
#   stays near the posture it starts from, so the seed IS the choice of
#   posture, and it is the caller's to make.  Normally the seed is the branch
#   nearest where the arm is now, which need not be any of Phase I's.
#
#   PHASE I FILTERS ITS OWN ANSWERS.  IKBT enumerates every combination of the
#   unknowns' solution branches without checking which ones survive the
#   original equations, so what comes back is a list of candidates.  Phase I
#   runs each through the approximate arm's own forward kinematics and keeps
#   the ones that reach T -- which is why the approximate arm's FK is imported
#   and not just its IK.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os

import sympy as sp

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_python import py_identifier
from ikbtfunctions.solution_keys import docstring_lines, warning_block_py

#  These live in output_numeric_common, because the one-variable method needs
#  them too.  Imported here so that a caller spelling them ohp.<name> still
#  finds them.
from ikbtfunctions.output_numeric_common import (DIR_NAME, ALLOWED_FUNCS,
                                                 MODULE_HEADER, POSE_ERROR_CORE,
                                                 expr_py, _matrix_py,
                                                 write_fk_module)


###############################################################################
#
#    The hybrid top level
#

#  The numerics, written straight into the generated module:  damped least
#  squares, copied from ikbtbasics/numeric_ik.py.  It has to be a copy,
#  because a generated module runs on numpy alone and cannot import IKBT.
#
#  Keeping a copy in step by hand would not work, so it is checked instead:
#  TestSolver024 runs this generated refinement and numeric_ik.solve_numeric()
#  on the same robot from the same starting point and requires the same
#  answer.
#
#  How far one pose is from another is needed by the one-variable method too,
#  so that half lives in output_numeric_common as POSE_ERROR_CORE and is
#  written out ahead of this.
DLS_CORE = '''

#############################################################
#
#   Phase II numerics:  damped least squares (Levenberg-Marquardt)
#
#   dq = J'(JJ' + lam^2 I)^-1 e,  with the residual  e = [dp ; w_rot*theta*axis]
#   and the scalar metric ||e||, its 2-norm -- so the step and the stopping
#   test minimise the same thing.  The Jacobian's rotation rows are scaled by
#   w_rot to match.  At a target the arm cannot reach it stops as
#   'stationary' where the gradient J'e vanishes, and the metric is then the
#   remaining distance.
#
#   This is a copy of ikbtbasics/numeric_ik.py, which is where it is tested.
#
#############################################################


def jacobian_base(T, J66):
    """J_0 = blkdiag(R_0N, R_0N) . J_N -- the hand frame N into the base frame."""
    R = np.asarray(T)[:3, :3]
    Z = np.zeros((3, 3))
    return np.vstack([np.hstack([R, Z]), np.hstack([Z, R])]) @ np.asarray(J66)


STATIONARY_REL = 1e-8     # ||J'e|| / (||J|| ||e||) below this:  a local minimum
STATIONARY_FLOOR = 1e-6   # ... or below this once no step improves (float floor)


def solve_numeric(fk, jac, q0, T_d, w_rot=W_ROT, tol=1e-9, max_iter=100,
                  lam0=1e-3, lam_min=1e-12, lam_max=1e12):
    """Refine the starting joint vector q0 until fk(q) matches T_d.
       Returns a dict.

       A bad step never raises.  If the linear solve is singular, or the
       forward kinematics comes back non-finite, the step is REJECTED:  the
       damping lam goes up and it tries again.  That is what the damping is
       for -- at a singular arm posture an undamped Newton step does not
       exist at all, and this routine has to keep working there."""
    q = np.array(q0, dtype=float).flatten()
    lam = float(lam0)
    I6 = np.eye(6)
    W = np.diag([1.0, 1.0, 1.0, w_rot, w_rot, w_rot])

    def measure(qq):
        T = fk(qq)
        if not np.all(np.isfinite(T)):
            return None, np.inf
        return pose_error(T, T_d, w_rot=w_rot)

    e, m = measure(q)
    history = [m]
    reason = 'max_iter'

    for _ in range(max_iter):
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

    return {'q': q, 'metric': m, 'iterations': len(history) - 1,
            'converged': bool(m <= tol),
            'reason': reason if m > tol else 'converged',
            'history': history}
'''

#  What the hybrid module actually emits:  the shared pose metric, then the
#  damped-least-squares loop that uses it.
REFINE_CORE = POSE_ERROR_CORE + DLS_CORE


def write_hybrid_top(M_true, true_name, derived_name, edits_text, cost_text,
                     dirname=DIR_NAME):
    '''Write IK_hybrid_<true_name>.py -- the two-phase top level.

       M_true        the TRUE arm's mechanism, for w_rot and the joint names
       true_name     the robot the user asked about
       derived_name  the simplified arm that was actually solved in closed form
       edits_text    human-readable list of the DH changes ('d_5: 57 -> 0')
       cost_text     the task-space cost of those changes, or ''

       Returns the path written.'''

    ident = py_identifier(true_name)
    dident = py_identifier(derived_name)
    ndof = M_true.ndof
    jnames = [str(s) for s in nik.joint_symbols(M_true, ndof)]

    #  w_rot is baked in per robot rather than defaulted in the numerics:
    #  one L_reach per radian, so a radian of orientation error costs the
    #  same, relative to the arm's size, on a small arm as on a large one.
    w_rot = nik.L_reach(M_true)

    if not os.path.isdir(dirname):      #  generated dir, not in a fresh clone
        os.makedirs(dirname)

    path = os.path.join(dirname, 'IK_hybrid_%s.py' % true_name)
    with open(path, 'w') as f:
        hdr = MODULE_HEADER.replace('**WHAT**',
                          'HYBRID inverse kinematics for %s' % true_name)
        print(hdr, file=f)

        #  Siblings are loaded by PATH, as output_onevar_python does:  robot
        #  names are not always python identifiers ('Raven-II'), and
        #  `import IK_equationsRaven-II_a_5_0` is a syntax error.
        print('import os', file=f)
        print('import importlib.util', file=f)
        print('', file=f)
        print('_HERE = os.path.dirname(os.path.abspath(__file__))', file=f)
        print('''

def _sibling(filename, modname):
    """Load a generated module sitting next to this one, by PATH.

       Robot names are not always python identifiers ('Raven-II'), so the
       file name cannot be an import statement."""
    spec = importlib.util.spec_from_file_location(
        modname, os.path.join(_HERE, filename))
    if spec is None:
        raise ImportError('cannot find %s next to %s' % (filename, __file__))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

''', file=f)
        print("approx_ik = _sibling('IK_equations%s.py', 'hybrid_ik_%s')"
              "    # approximate arm, closed form" % (derived_name, dident), file=f)
        print("true_fk = _sibling('FK_numeric%s.py', 'hybrid_fk_%s')"
              "        # TRUE arm, FK and Jacobian" % (true_name, ident), file=f)
        print(SEED_CLAMPS_PY, file=f)

        print('''
#############################################################
#
#   READ THIS FIRST.
#
#   %s could not be solved in closed form.  What is solved here
#   is a SIMPLIFIED arm, %s, obtained by changing
#
#       %s%s
#
#   The closed form is EXACT for that simplified arm and only APPROXIMATE for
#   %s.  Phase II corrects it, by damped least squares against the
#   true arm's own forward kinematics.  A joint vector that has not been
#   through Phase II does not put the real robot at the pose you asked for.
#
#############################################################
''' % (true_name, derived_name, edits_text,
       ('   (%s)' % cost_text) if cost_text else '', true_name), file=f)

        print('TRUE_ROBOT      = %r' % true_name, file=f)
        print('APPROXIMATE_ARM = %r' % derived_name, file=f)
        print('DH_CHANGES      = %r' % edits_text, file=f)
        print('JOINT_NAMES     = %r' % jnames, file=f)
        print('NDOF            = %d' % ndof, file=f)
        print('', file=f)
        print('#  The weight that puts position error and orientation error', file=f)
        print('#  into comparable units:  one L_reach (half the arm stretched', file=f)
        print('#  out) per radian, in meters, so the trade-off is the same', file=f)
        print('#  relative to the arm\'s size on a small arm as on a large one.', file=f)
        print('W_ROT           = %r' % float(w_rot), file=f)
        print('', file=f)
        print('#  Phase II has converged when the TRUE arm reaches the goal pose', file=f)
        print('#  this closely, in the pose_error metric:  the default tol of', file=f)
        print('#  refine_seed() and refine_all().', file=f)
        print('REFINE_TOL      = 1e-9', file=f)

        print(REFINE_CORE, file=f)

        #####################################################################
        #  PHASE I
        #####################################################################
        print('''
#############################################################
#
#   PHASE I -- every closed-form solution of the APPROXIMATE arm
#
#############################################################


def ikin_**IDENT**_approx(T):
    """Goal pose T (4x4) -> the APPROXIMATE arm's B closed-form rows.

       Row b is branch b of the approximate arm's closed form, NDOF floats in
       JOINT_NAMES order, at every T:  a row with NaN is a branch that does
       not exist at T, kept in place so that position means branch.

       THESE ARE SEEDS, NOT ANSWERS.  Pass the one you want to
       refine_seed_**IDENT**(), or all of them to refine_all_**IDENT**()."""

    def solve():
        rows = approx_ik.ikin_**DIDENT**(np.matrix(np.asarray(T, dtype=float)))
        return [np.asarray(row, dtype=float).flatten() for row in rows]

    rows = solve()
    if not any(np.all(np.isfinite(r)) for r in rows):
        #  T is just out of the approximate arm's reach:  clamp, for seeds
        _use(_CLAMPED)
        try:
            rows = solve()
        finally:
            _use(_EXACT)
    return rows
'''.replace('**IDENT**', ident).replace('**DIDENT**', dident), file=f)

        #####################################################################
        #  PHASE II
        #####################################################################
        print(warning_block_py(('hybrid',)), file=f)
        print('''
#############################################################
#
#   PHASE IIa -- refine ONE seed against the TRUE arm
#
#   This is the operational call.  You pick the posture you want -- normally
#   the branch nearest where the arm is now -- and refine that one seed.
#
#############################################################


def _measure_**IDENT**(q, T):
    """(fk_error, cond_J) of the TRUE arm at q;  NaN where q has NaN."""
    q = np.asarray(q, dtype=float)
    if not np.all(np.isfinite(q)):
        return float('nan'), float('nan')
    fk_error = float(pose_error(np.asarray(true_fk.fk_**IDENT**(q), dtype=float),
                                np.asarray(T, dtype=float), w_rot=W_ROT)[1])
    return fk_error, float(true_fk.cond_**IDENT**(q))


def refine_seed_**IDENT**(T, q_seed, tol=REFINE_TOL, max_iter=100):
    """Correct one seed against the TRUE arm's FK.  Damped least squares.

           T       the goal pose, 4x4, in the DH table's length units
           q_seed  NDOF joint values to start from, in JOINT_NAMES order --
                   normally one row of ikin_**IDENT**_approx(T), but any
                   joint vector will do (the arm's current joint-pose, say)

       Returns one dict (ikbtfunctions/solution_keys.py):

**KEYS**

       branch is -1:  the seed is the caller's, not a row of the closed form
       (refine_all_**IDENT**() sets it).  A seed with NaN is a branch that
       does not exist at T:  exists is False and q is all NaN.

       CONVERGED MEANS fk_error <= tol.  Otherwise q is all NaN and warnings
       holds 'misses_target':  the search got lost (a seed from a branch of
       the approximate arm that the true arm does not have near T), or the
       true arm does not reach T from this seed.  fk_error still says how
       close it came.

       REFINEMENT STAYS IN THE BASIN OF ITS SEED, which is the whole reason
       this takes a seed rather than choosing one:  the branches are different
       postures (elbow up or down, wrist flipped), and which is wanted depends
       on obstacles, joint limits and where the arm is now.  None of that is
       known here."""

    q_seed = np.asarray(q_seed, dtype=float).flatten()
    if q_seed.size != NDOF:
        raise ValueError('refine_seed_**IDENT**: seed has %d joints, %s has %d'
                         % (q_seed.size, TRUE_ROBOT, NDOF))

    out = {'q': np.full(NDOF, np.nan), 'branch': -1, 'exists': True,
           'undefined': [], 'source': 'hybrid', 'alternates': [],
           'fk_error': float('nan'), 'cond_J': float('nan'),
           'degenerate': False, 'watch': [], 'warnings': [],
           'q_seed': q_seed, 'iterations': 0}
    if not np.all(np.isfinite(q_seed)):
        out['exists'] = False
        _warn(out, 'no_seed')
        return out

    r = solve_numeric(true_fk.fk_**IDENT**, true_fk.jacobian_**IDENT**,
                      q_seed, np.asarray(T, dtype=float),
                      w_rot=W_ROT, tol=tol, max_iter=max_iter)
    out['q'] = np.asarray(r['q'], dtype=float)
    out['iterations'] = int(r['iterations'])
    out['fk_error'], out['cond_J'] = _measure_**IDENT**(out['q'], T)
    if not out['fk_error'] <= tol:
        #  lost:  NaN, like a branch that does not exist;  fk_error stays
        _warn(out, 'misses_target')
        out['q'] = np.full(NDOF, np.nan)
    return out


#############################################################
#
#   PHASE II -- refine EVERY seed, to see which postures survive
#
#   A wrapper around Phase IIa, for finding out which branches the true arm
#   can actually reach.  Run it once, then call refine_seed_**IDENT** on the
#   posture you want from then on.
#
#############################################################


def refine_all_**IDENT**(T, seeds=None, tol=REFINE_TOL, max_iter=100):
    """Phase IIa over every seed:  a list of refine_seed_**IDENT**() dicts,
       entry b refined from seed b, with branch = b.

       seeds defaults to ikin_**IDENT**_approx(T), all B rows, so entry b is
       branch b of the approximate arm's closed form;  a row with NaN comes
       back with exists False.  Pass your own seeds to avoid re-solving
       Phase I, or to score candidates of your own.

       If any entry has no q (no seed, or its refinement missed T), every
       entry carries the warning may_be_incomplete:  the true arm may have
       a posture that this list does not."""

    if seeds is None:
        seeds = ikin_**IDENT**_approx(T)

    out = []
    for b, q_seed in enumerate(seeds):
        try:
            r = refine_seed_**IDENT**(T, q_seed, tol=tol, max_iter=max_iter)
        except Exception as e:
            r = {'q': np.full(NDOF, np.nan), 'branch': -1, 'exists': True,
                 'undefined': [], 'source': 'hybrid', 'alternates': [],
                 'fk_error': float('nan'), 'cond_J': float('nan'),
                 'degenerate': False, 'watch': [],
                 'warnings': ['bad_seed'],
                 'q_seed': np.asarray(q_seed, dtype=float), 'iterations': 0}
        r['branch'] = b
        out.append(r)
    #  A seed that gave no q may be a posture the true arm has:  say so in
    #  every entry, so one look tells the caller the list may be short.
    if not all(np.all(np.isfinite(r['q'])) for r in out):
        for r in out:
            _warn(r, 'may_be_incomplete')
    return out
'''.replace('**IDENT**', ident).replace('**KEYS**', '\n'.join(
            docstring_lines(path='hybrid'))), file=f)

        #####################################################################
        #  demo
        #####################################################################
        print('''
if __name__ == '__main__':
    #  Round trip:  pick joints, build the pose they produce on the TRUE arm,
    #  and see whether the two phases recover them.
    q_demo = [0.4, -0.6, 0.7, 0.9, -0.5, 0.3][:NDOF]
    T_goal = true_fk.fk_**IDENT**(q_demo)

    print('')
    print('  %s -- hybrid IK via %s' % (TRUE_ROBOT, APPROXIMATE_ARM))
    print('  approximated by: %s' % DH_CHANGES)
    print('  goal pose T_goal is FK(%s) on the TRUE arm'
          % ' '.join('%.2f' % v for v in q_demo))
    print('')

    #  PHASE I -- the postures on offer.  Your own code supplies T_goal from
    #  wherever the task comes from;  this demo manufactures one so the answer
    #  is known.
    seeds = ikin_**IDENT**_approx(T_goal)
    print('  PHASE I: %d branch(es) of the approximate arm, NaN where a branch'
          % len(seeds))
    print('           does not exist at T_goal')
    print('           joints: %s' % '  '.join(JOINT_NAMES))
    for b, q in enumerate(seeds):
        print('     [%d]  %s' % (b, ' '.join('%8.4f' % v for v in q)))

    #  PHASE II -- score them all, to see which postures the TRUE arm reaches.
    #  Run once;  in operation you would remember the answer.
    print('')
    print('  PHASE II: every seed scored against the true arm')
    for r in refine_all_**IDENT**(T_goal, seeds=seeds):
        if not r['exists']:
            print('     [%d]  does not exist at T_goal' % r['branch'])
            continue
        print('     [%d]  %s   fk_error %.2e  %2d iters  %s'
              % (r['branch'], ' '.join('%8.4f' % v for v in r['q']),
                 r['fk_error'], r['iterations'],
                 '; '.join(r['warnings']) or 'converged'))

    #  PHASE IIa -- the operational call.  Pick the posture you want (usually
    #  the one nearest where the arm is now) and refine that seed alone.
    first = next((q for q in seeds if np.all(np.isfinite(q))), None)
    if first is not None:
        print('')
        print('  PHASE IIa: refining the first finite seed on its own -- this is')
        print('             the call you use in operation, once you know which')
        print('             posture you want')
        r = refine_seed_**IDENT**(T_goal, first)
        print('     q         %s' % ' '.join('%8.4f' % v for v in r['q']))
        print('     fk_error  %.3e   iterations %d' % (r['fk_error'],
                                                      r['iterations']))
    print('')
'''.replace('**IDENT**', ident), file=f)

    return path


#  Phase I needs a seed NEAR the answer, not an exact branch.  The goal pose
#  comes from the TRUE arm, which the approximate arm often cannot quite reach:
#  an arccos or arcsin argument lands just outside [-1, 1], or a square root
#  just below 0, and the branch would be NaN with nothing for Phase II to
#  refine.  So when no branch is finite, Phase I solves again with these
#  clamped versions swapped into the hybrid module's private copy of the
#  approximate arm's closed form.  Only then:  a branch that is NaN while
#  others are finite does not exist on the true arm either, and a clamped seed
#  for it would stall in Phase II (Raven-II).  The IK_equations file itself is
#  unchanged and exact.  (output_cpp_hybrid.SEED_CLAMPS_CPP is the C++ twin.)
SEED_CLAMPS_PY = '''
#  Phase I needs a seed NEAR the answer, not an exact branch:  the goal pose
#  comes from the TRUE arm, which the approximate arm often cannot quite reach.
#  When no branch is finite, ikin_*_approx() solves again with arccos, arcsin
#  and sqrt clamped, on this private copy;  the IK_equations file is unchanged.
_EXACT = (approx_ik.acos_dc, approx_ik.asin_dc, approx_ik.sqrt_dc)
_CLAMPED = (lambda x: np.arccos(min(1.0, max(-1.0, x))),
            lambda x: np.arcsin(min(1.0, max(-1.0, x))),
            lambda x: np.sqrt(max(0.0, x)))


def _use(fns):
    approx_ik.acos_dc, approx_ik.asin_dc, approx_ik.sqrt_dc = fns
'''


#####################################################################
#
#   Test code
#

import unittest


class TestSolver024(unittest.TestCase):
    '''The hybrid code generator.

       Two properties, and both are about a COPY staying honest.  This module
       emits kinematics and an algorithm into a standalone file;  nothing else
       in IKBT then reads that file, so an error in it is invisible to every
       other test.  These two compare the emitted thing against the tested
       thing it was copied from.'''

    def setUp(self):
        print('\n\n===============  Test hybrid code generator  =====================')
        return

    def runTest(self):
        self.test_hgA_generated_fk_matches_the_library()
        self.test_hgB_generated_refine_matches_the_library()
        self.test_hgC_expr_py_refuses_what_it_cannot_emit()
        self.test_hgD_phase_one_clamps_python()
        self.test_hgE_phase_one_clamps_cpp()

    _puma_M = None                 # loaded once, shared by every test below

    def puma(self):
        '''The Puma mechanism, loaded once and reused.

           Puma because it solves exactly and its pickle is always warm.  The
           generator does not care that Puma is not a hybrid robot:  what is
           under test is the emitted kinematics, not which branch produced them.

           stdout is redirected because robot_params() and kinematics_pickle()
           narrate at length, and that narration is not what these tests are
           about.'''
        if TestSolver024._puma_M is None:
            import io as _io
            import contextlib as _cl
            from ikbtfunctions.ik_robots import robot_params
            from ikbtbasics.ik_classes import kinematics_pickle

            buf = _io.StringIO()
            with _cl.redirect_stdout(buf):
                dh, vv, params, pvals, unks = robot_params('Puma')
                M, R, unks = kinematics_pickle('Puma', dh, params, pvals, vv,
                                               unks)
            TestSolver024._puma_M = M
        return TestSolver024._puma_M

    def test_hgA_generated_fk_matches_the_library(self):
        '''The EMITTED fk/jacobian must agree with numeric_ik's lambdified ones.

           NOT a one-off regression guard:  the two constructions are written
           and maintained separately (one emits numpy source, the other
           lambdifies sympy), so they drift independently and only a comparison
           catches it.  Everything downstream uses the GENERATED FK, so nothing
           else in the suite can notice it going wrong.

           Phase II refines against the generated FK, so if that FK is not the
           true arm's, the method converges confidently on the wrong pose --
           and every check downstream that uses the same generated FK would
           agree with it.  This is the one comparison against an independent
           construction of the same kinematics.'''
        import importlib.util
        import tempfile
        import numpy as np

        fs = ' hybrid codegen FK FAIL'
        M = self.puma()

        with tempfile.TemporaryDirectory() as d:
            path = write_fk_module(M, 'Puma', jacobian=True, dirname=d)
            spec = importlib.util.spec_from_file_location('gen_fk_puma', path)
            gen = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(gen)

            fk_ref = nik.fk_callable(M)
            jac_ref = nik.jacobian_callable(M)

            self.assertEqual(gen.JOINT_NAMES,
                             [str(s) for s in nik.joint_symbols(M)],
                             fs + ' (joint order differs from numeric_ik)')

            rng = np.random.default_rng(20260902)
            for _ in range(8):
                q = list(rng.uniform(-2.0, 2.0, gen.NDOF))
                dT = np.max(np.abs(np.asarray(gen.fk_Puma(q), dtype=float)
                                   - np.asarray(fk_ref(q), dtype=float)))
                dJ = np.max(np.abs(np.asarray(gen.jacobian_Puma(q), dtype=float)
                                   - np.asarray(jac_ref(q), dtype=float)))
                self.assertLess(dT, 1e-9, fs + ' (FK differs by %g)' % dT)
                self.assertLess(dJ, 1e-9, fs + ' (Jacobian differs by %g)' % dJ)

    def test_hgB_generated_refine_matches_the_library(self):
        '''REFINE_CORE must solve identically to numeric_ik.solve_numeric().

           WHY THE GENERATED MODULE CANNOT IMPORT ikbtbasics:  it is a
           DELIVERABLE.  A user is handed CodeGen/Python/*.py to drop into
           their own robot code, where IKBT is not installed and will not be;
           the only dependency it may assume is numpy.  So the
           damped-least-squares loop cannot be imported and is emitted as a
           copy of the library one.  A copy that drifts is worse than no copy:  the
           library stays green while what ships to users quietly stops
           converging.  This runs both on the same problem from the same seed
           and requires the same answer.'''
        import numpy as np

        fs = ' hybrid codegen refine FAIL'
        M = self.puma()
        fk = nik.fk_callable(M)
        jac = nik.jacobian_callable(M)
        ndof = M.ndof
        w_rot = 1.0                      # Puma is in meters

        #  Exec the emitted source in a bare namespace.  numpy and W_ROT are
        #  all the generated module gives it, so that is all it gets here --
        #  a missing name would otherwise be masked by this file's globals.
        ns = {'np': np, 'W_ROT': w_rot}
        exec(REFINE_CORE, ns)
        self.assertIn('solve_numeric', ns, fs + ' (REFINE_CORE emitted no solver)')

        q_true = np.array([0.4, -0.6, 0.7, 0.9, -0.5, 0.3][:ndof])
        T_d = np.asarray(fk(q_true), dtype=float)

        rng = np.random.default_rng(24)
        for k in range(4):
            seed = list(q_true + rng.uniform(-0.3, 0.3, ndof))
            ref = nik.solve_numeric(fk, jac, seed, T_d, w_rot=w_rot)
            got = ns['solve_numeric'](fk, jac, seed, T_d, w_rot=w_rot)

            self.assertEqual(bool(got['converged']), bool(ref['converged']),
                             fs + ' (seed %d: converged differs)' % k)
            self.assertEqual(got['iterations'], ref['iterations'],
                             fs + ' (seed %d: iteration count differs, %d vs %d)'
                             % (k, got['iterations'], ref['iterations']))
            dq = float(np.max(np.abs(np.asarray(got['q']) - np.asarray(ref['q']))))
            self.assertLess(dq, 1e-12,
                            fs + ' (seed %d: answers differ by %g)' % (k, dq))

    def test_hgC_expr_py_refuses_what_it_cannot_emit(self):
        '''A function the generated module does not import must RAISE here.

           Emitting it instead would produce a file that imports cleanly and
           then dies with a NameError inside generated code, naming neither the
           expression nor the robot.'''
        fs = ' hybrid codegen guard FAIL'
        x = sp.Symbol('th_1')

        self.assertEqual(expr_py(sp.cos(x) + 2), 'cos(th_1) + 2',
                         fs + ' (ordinary expression did not emit)')
        with self.assertRaises(ValueError, msg=fs + ' (accepted a sympy-only '
                               'function the module cannot call)'):
            expr_py(sp.sinh(x))

    def test_hgD_phase_one_clamps_python(self):
        '''Phase I's private copy of the approximate closed form is exact
           until it is switched to clamping, and exact again after.  Clamped,
           an argument just outside the domain gives the boundary value, not
           NaN, and one inside gives the exact value.'''
        import math
        import types
        import numpy as np
        fs = ' hybrid Phase I clamp (python) FAIL'
        exact = (math.acos, math.asin, math.sqrt)
        fake = types.SimpleNamespace(acos_dc=exact[0], asin_dc=exact[1],
                                     sqrt_dc=exact[2])
        ns = {'approx_ik': fake, 'np': np}
        exec(SEED_CLAMPS_PY, ns)
        self.assertEqual((fake.acos_dc, fake.asin_dc, fake.sqrt_dc), exact,
                         fs + ' (clamped before it was asked to)')
        ns['_use'](ns['_CLAMPED'])
        self.assertEqual(fake.acos_dc(1.0 + 1e-6), 0.0, fs)
        self.assertEqual(fake.acos_dc(-1.2), math.pi, fs)
        self.assertEqual(fake.asin_dc(1.3), math.pi / 2, fs)
        self.assertEqual(fake.asin_dc(-1.0 - 1e-9), -math.pi / 2, fs)
        self.assertEqual(fake.sqrt_dc(-1e-9), 0.0, fs)
        for x in (-0.7, 0.0, 0.3, 1.0):
            self.assertEqual(fake.acos_dc(x), math.acos(x), fs)
            self.assertEqual(fake.asin_dc(x), math.asin(x), fs)
        self.assertEqual(fake.sqrt_dc(2.25), 1.5, fs)
        ns['_use'](ns['_EXACT'])
        self.assertEqual((fake.acos_dc, fake.asin_dc, fake.sqrt_dc), exact,
                         fs + ' (exact functions not restored)')

    def test_hgE_phase_one_clamps_cpp(self):
        '''The C++ twin:  seed_calls() sends acos, asin and sqrt (and nothing
           else) to the clamped versions, and those compile, return NaN out of
           domain while seed_clamping is off, and clamp while it is on.  The
           compile is skipped where there is no g++.'''
        import shutil
        import subprocess
        import tempfile
        from ikbtfunctions.output_cpp_hybrid import SEED_CLAMPS_CPP, seed_calls
        fs = ' hybrid Phase I clamp (C++) FAIL'
        body = 'x = std::acos(a) + std::asin(b) + std::sqrt(c) + std::atan2(d, e);'
        self.assertEqual(seed_calls(body), 'x = seed_acos(a) + seed_asin(b) + '
                         'seed_sqrt(c) + std::atan2(d, e);', fs)
        if shutil.which('g++') is None:
            return
        prog = ('#include <cmath>\n#include <algorithm>\n#include <cstdio>\n'
                + SEED_CLAMPS_CPP +
                '\nint main() { std::printf("%d\\n", (int) std::isnan(seed_acos(1.000001)));'
                ' seed_clamping = true;'
                ' std::printf("%.17g %.17g %.17g %.17g\\n", '
                'seed_acos(1.000001), seed_asin(-1.3), seed_sqrt(-1e-9), '
                'seed_acos(0.3)); return 0; }\n')
        with tempfile.TemporaryDirectory() as d:
            src, exe = d + '/t.cpp', d + '/t'
            with open(src, 'w') as f:
                f.write(prog)
            subprocess.run(['g++', '-std=c++17', src, '-o', exe, '-lm'], check=True)
            out = subprocess.run([exe], capture_output=True, text=True,
                                 check=True).stdout.split()
        import math
        got = [float(v) for v in out]
        self.assertEqual(got[0], 1.0, fs + ' (clamps while seed_clamping is off)')
        self.assertEqual(got[1:4], [0.0, -math.pi / 2, 0.0], fs)
        self.assertAlmostEqual(got[4], math.acos(0.3), places=15, msg=fs)


if __name__ == '__main__':
    unittest.main()
