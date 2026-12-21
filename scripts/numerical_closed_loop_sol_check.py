#!/usr/bin/python
#
#   numerical_closed_loop_sol_check.py --  is the generated IK actually correct?
#
#   Verifies that a branch produces a correct solution set.  Built on nothing
#   but `ikSolver.py` and the FK pickle, so it runs on ANY branch.
#
#       python3 -m scripts.numerical_closed_loop_sol_check                 # default robots
#       python3 -m scripts.numerical_closed_loop_sol_check Puma Stanford    # just these
#       python3 -m scripts.numerical_closed_loop_sol_check --keep           # don't re-solve
#       python3 -m scripts.numerical_closed_loop_sol_check Puma --degenerate --keep
#                       # ... at DEGENERATE targets instead (scripts/degenerate_targets.py)
#
#   WHAT IT PROVES, and why it needs no hand-checked answers:
#
#       pick joints q  ->  T = FK(q)  ->  generated ikin_*(T)  ->
#
#         1) SOUND     every returned joint vector satisfies  FK(vector) == T
#         2) COMPLETE  q itself is among the returned vectors (mod 2*pi on
#                      revolute joints)
#
#   T comes from the robot's own forward kinematics, so it is reachable by
#   construction:  a failure is the solver's, never the target's.  Any valid IK
#   branch has to land back on T, and q is one solution known to exist, so
#   neither check needs anything looked up or trusted.  The same two checks
#   apply on all three paths.
#
#   A robot failing either one FAILS.  There is NO per-robot expectation
#   table (scripts/expected.py was removed 2026-10-15):  a table of accepted
#   partial scores is a table of hidden flaws.  Every robot that has generated
#   IK is held to the same two rules, and generated IK that cannot be run at
#   all is a failure too.  A robot with no generated IK was not solved, which
#   is reported and is not a failure of the generated code.
#
#   This is the only check on the GENERATED CODE.  check_solution_sets.py
#   checks the same property one stage earlier, on the symbolic version matrix
#   in memory;  this runs what a user would actually import.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import argparse
import importlib.util
import io
import contextlib
import os
import re
import subprocess
import sys

import numpy as np
import sympy as sp

from ikbtfunctions.ik_robots import ROBOT_LIST


#  With no robots named, check every robot;  the ones with no generated IK are
#  reported as not solved.
DEFAULT_ROBOTS = sorted(ROBOT_LIST)

GEN_DIR = os.path.join('CodeGen', 'Python')

#  Both tolerances are on fk_miss() (below), in meters.
#
#  Symbolic path:  an EVALUATED EXPRESSION either reproduces the
#  end-effector-pose or it does not, so this is float noise and nothing else.
TOL = 1e-7

#  Hybrid path:  looser on purpose.  This answer is the output of an ITERATIVE
#  solve, not an evaluated expression:  solve_numeric() stops at
#  metric <= 1e-9.  Holding it to 1e-7 would fail runs that converged
#  perfectly well.
HYBRID_TOL = 1e-6

#  The joint vector used to build the target pose.  Arbitrary, but fixed, so a
#  failure is reproducible.  Truncated to the arm's real DOF;  the 7th and
#  8th values (S6) serve arms with more than 6 joints, and leave every
#  shorter arm's probe as it was.
Q_PROBE = [0.4, -0.6, 0.7, 0.9, -0.5, 0.3, 0.8, -0.2]

#  Joint-space tolerance for "this returned solution IS the probe".  Looser
#  than TOL because the hybrid answer is iterative (see HYBRID_TOL), and a
#  pose error of 1e-9 can be a joint error a few orders larger.
PROBE_TOL = 1e-5

#  --closest:  how far a joint is moved to test that a returned q is a local
#  minimum (radians;  times L_reach for a prismatic joint), and how many
#  independent random starts the nearest q returned must not lose to.
CLOSEST_STEP = 1e-4
CLOSEST_STARTS = 40


###############################################################################
#
#    COMPLETENESS:  is the joint vector the pose was BUILT from among the answers?
#
#  Reproducing T is SOUNDNESS:  every returned solution is a real one.  It says
#  nothing about whether a real one is MISSING.  The probe is the one solution
#  known for certain to exist, so its absence is a defect on every path, with
#  no stored expectation needed:  a closed form whose branches exclude it has a
#  wrong expression, a 1-D search that misses it stepped over its basin, and a
#  hybrid that misses it had no seed in its basin.
#

def probe_recovered(solutions, q_true, revolute):
    '''Is q_true among `solutions` (joint vectors, DH chain order)?

       Revolute joints are compared MOD 2*pi:  th and th + 2*pi are the same
       posture, and a closed form is free to return either.'''

    for q in solutions:
        d = np.asarray(q, dtype=float) - np.asarray(q_true, dtype=float)
        d = np.where(revolute, (d + np.pi) % (2 * np.pi) - np.pi, d)
        if np.all(np.abs(d) < PROBE_TOL):
            return True
    return False


def load_mechanism(name):
    '''The robot's mechanism M, from the FK pickle cache.'''

    from ikbtfunctions.ik_robots import robot_params
    from ikbtbasics.ik_classes import kinematics_pickle

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        dh, vv, params, pvals, unks = robot_params(name)
        M, R, unks = kinematics_pickle(name, dh, params, pvals, vv, unks)
    return M


#  HOW FAR FK(q) IS FROM T:  one measure for every check here, the metric of
#  pose_error(),  sqrt(|dp|^2 + (w_rot*theta)^2)  with w_rot = L_reach, in
#  meters.  It is the fk_error the generated IK reports, so "sound" here
#  means the same number a user sees.  (A max over the 16 matrix entries
#  would mix meters with unitless rotation entries.)
_W_ROT = {}


def w_rot_of(name):
    '''L_reach of robot `name` (meters per radian), from its FK cache.'''
    if name not in _W_ROT:
        import ikbtbasics.numeric_ik as nik
        _W_ROT[name] = nik.L_reach(load_mechanism(name))
    return _W_ROT[name]


def fk_miss(fk, q, T, w_rot):
    '''How far FK(q) is from the end-effector-pose T, in meters.'''
    import ikbtbasics.numeric_ik as nik
    return nik.pose_error(np.asarray(fk(q), dtype=float), T, w_rot)[1]


def revolute_joints(name):
    '''One bool per joint, DH chain order:  True for a revolute joint.

       From the DH table's vv, not from joint names:  Wrist's joints are
       A, B and C.'''

    M = load_mechanism(name)
    return [M.vv[r] == 1 for r in range(M.ndof)]


def probe_note(recovered, n):
    return 'probe recovered' if recovered else f'PROBE NOT FOUND among {n}'


def solve_robot(name, quiet=True):
    '''Run the solver as a subprocess.

       Subprocess, not import:  on some branches ikSolver.py does its work at
       module level, and several helpers call quit() when something goes
       wrong, which would take this checker down with them.'''

    cmd = [sys.executable, 'ikSolver.py', name]
    env = dict(os.environ, PYTHONHASHSEED='0')
    r = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if r.returncode != 0:
        tail = (r.stdout or '')[-300:]
        return False, 'ikSolver.py exited %d  %s' % (r.returncode,
                                                     tail.replace('\n', ' '))
    return True, ''


def robot_fk(name):
    """Load robot `name` and return (fk, joint_names).

       fk:          q -> 4x4 numpy matrix, from the pickled T_06
       joint_names: the joints q must hold, in DH chain order

       Both jobs belong to ikbtbasics.numeric_ik and are NOT repeated here:
       resolving M.pvals (kin_cl stores a number for ca_i/sa_i since
       2026-09-03, but still falls back to an 'np.cos(al_1)' string for an
       alpha it cannot evaluate) and naming the joints (a DH cell can be
       'B + pi/2', so the joint is the symbol inside the cell, not the
       cell)."""

    import ikbtbasics.numeric_ik as nik

    M = load_mechanism(name)
    jnames = [str(s) for s in nik.joint_symbols(M)]
    return nik.fk_callable(M), jnames


def returned_joint_order(mod, path):
    """Which joint each column of a returned solution row holds.

       mod:   the imported generated module
       path:  its source file, for the fallback below
       returns: list of joint names, one per column, in column order

       The generator now states this itself as JOINT_NAMES.  A module generated
       before that landed has to be read for it, so fall back to the version
       names in the emitted solution_list."""

    names = getattr(mod, 'JOINT_NAMES', None)
    if names:
        return list(names)

    src = open(path).read()
    m = re.search(r'solution_list\.append\(\s*\[(.*?)\]\s*\)', src, re.S)
    if not m:
        return None
    return [n.rsplit('v', 1)[0]
            for n in re.findall(r'[A-Za-z_]\w*v\d+', m.group(1))]


def import_generated_ik(name):
    """Load the generated IK module for robot `name` and its column order.

       name:    robot name, as CodeGen/Python/IK_equations<name>.py
       returns: (ikin function, list of joint names in column order)
       raises:  IOError if no module was generated, ValueError if it defines
                no ikin_* function or its column order cannot be determined."""

    path = os.path.join(GEN_DIR, 'IK_equations%s.py' % name)
    if not os.path.exists(path):
        raise IOError('no generated code at %s' % path)

    spec = importlib.util.spec_from_file_location('genik_' + name, path)
    mod = importlib.util.module_from_spec(spec)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        spec.loader.exec_module(mod)

    fns = [getattr(mod, a) for a in dir(mod)
           if a.startswith('ikin_') and not a.endswith('_labeled')]
    if not fns:
        raise ValueError('%s defines no ikin_* function' % path)

    cols = returned_joint_order(mod, path)
    if not cols:
        raise ValueError('could not determine the column order of %s' % path)
    return fns[0], cols


def check_symbolic(name, verbose=False):
    '''Round-trip one robot through its GENERATED CLOSED-FORM python IK.

       name:    robot name
       returns: (branches that reproduced the pose, branches returned, note)
       Never raises:  a robot that could not be checked comes back with 0
       branches and a note saying why.

       Solving is the DISPATCHER's job, not this function's:  which checker to
       run cannot be known until the artifacts exist, so the solve has to
       happen before the choice is made and must not be repeated after it.'''

    try:
        fk, jnames = robot_fk(name)
    except Exception as e:
        return 0, 0, 'FK unavailable -- %s' % str(e)[:70], None

    try:
        fn, cols = import_generated_ik(name)
    except Exception as e:
        return 0, 0, '%s: %s' % (type(e).__name__, str(e)[:70]), None

    try:
        jcol = [cols.index(j) for j in jnames]
    except ValueError as e:
        return 0, 0, 'joint %s not among returned columns %s' % (e, cols), None

    q_true = [float(x) for x in Q_PROBE[:len(jnames)]]
    T = np.asarray(fk(q_true), dtype=float)

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            sols = fn(np.matrix(T))
        except Exception as e:
            return 0, 0, ('ikin_*() raised %s: %s'
                          % (type(e).__name__, str(e)[:70])), None
    #  ikin_*() returns all B branches, a non-finite one in its slot:  that
    #  branch does not exist at T.  Check and count the ones that do.
    sols = [r for r in sols if np.all(np.isfinite(np.asarray(r, dtype=float)))]
    if not sols:
        return 0, 0, 'ikin_*() returns no finite branch at a reachable end-effector-pose', None

    good = 0
    qs = []
    for i, row in enumerate(sols):
        try:
            q = [float(row[k]) for k in jcol]
            err = fk_miss(fk, q, T, w_rot_of(name))
        except Exception as e:
            if verbose:
                print('      branch %-3d unusable (%s)' % (i, type(e).__name__))
            continue
        qs.append(q)
        if err < TOL:
            good += 1
        elif verbose:
            print('      branch %-3d FK error %.2e' % (i, err))

    recovered = probe_recovered(qs, q_true, revolute_joints(name))
    return good, len(sols), probe_note(recovered, len(sols)), recovered


###############################################################################
#
#    The HYBRID path:  Phase I seeds, Phase II corrects, the TRUE arm judges
#
#  WHY THE APPROXIMATE ARM CANNOT BE THE JUDGE.  Phase I's branches solve the
#  simplified arm exactly, so checking them against the simplified arm's FK
#  would pass no matter how bad the approximation was -- it would confirm only
#  that a closed form is a closed form.  Every check below goes through the
#  TRUE arm's forward kinematics, which is the arm the user asked about and
#  the only one whose pose error means anything.
#
#  WHAT A PASS PROVES.  If a refined branch lands on T, then for that pose the
#  hybrid answer is EXACT, not approximate:  Phase II converged against the
#  real kinematics.  The approximation is in the SEED, not the answer.
#
#  EVERY REFINED BRANCH MUST CONVERGE, as every branch must on the other
#  paths.  A branch's posture may genuinely not exist on the true arm, and
#  damped least squares stays in the basin of its seed;  but a branch handed to
#  the caller that misses T is still a wrong answer, so it fails here and the
#  question of whether the posture exists is then asked of that robot.
#

def import_hybrid(name):
    '''Load CodeGen/Python/IK_hybrid_<name>.py and find its two entry points.

       Returns (module, phase1, phase2).
       Raises IOError if the module was never generated, ValueError if it does
       not carry the pair of entry points this method is defined by.

       The functions are found by SHAPE, not by rebuilding their names here.
       py_identifier() may rewrite a robot name that is not a valid python
       identifier, and a checker that re-derived the name would drift from the
       generator the first time that mattered.'''

    path = os.path.join(GEN_DIR, 'IK_hybrid_%s.py' % name)
    if not os.path.exists(path):
        raise IOError('no generated hybrid code at %s' % path)

    spec = importlib.util.spec_from_file_location('hybrid_' + name, path)
    mod = importlib.util.module_from_spec(spec)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        spec.loader.exec_module(mod)

    p1 = [getattr(mod, a) for a in dir(mod)
          if a.startswith('ikin_') and a.endswith('_approx')]
    #  Phase IIa is the primitive:  it takes ONE seed and returns one dict
    #  (q, fk_error, iterations, ...).  refine_all_* is the wrapper over a
    #  seed list.
    p2 = [getattr(mod, a) for a in dir(mod) if a.startswith('refine_seed_')]
    if not p1:
        raise ValueError('%s has no Phase I entry point' % path)
    if not p2:
        raise ValueError('%s has no Phase IIa entry point' % path)
    return mod, p1[0], p2[0]


def true_fk_of(mod):
    '''The TRUE arm's FK callable, out of the hybrid module's own imports.

       Taken from the module rather than rebuilt from the robot definition on
       purpose:  this check has to judge what was SHIPPED.  Rebuilding the FK
       here would let a generator that emitted the wrong arm's kinematics pass,
       because the checker would be comparing that arm against itself.'''

    tf = getattr(mod, 'true_fk', None)
    if tf is None:
        raise ValueError('hybrid module does not import a true-arm FK')
    fns = [getattr(tf, a) for a in dir(tf) if a.startswith('fk_')]
    if not fns:
        raise ValueError('true-arm FK module has no fk_* function')
    return fns[0]


def check_hybrid(name, verbose=False):
    '''Round-trip one robot through its generated HYBRID IK.

       Returns (branches that reached the pose, joint-solution-vectors Phase II
       returned, note):  a seed Phase II got lost from comes back NaN and is
       not counted, like a branch that does not exist.
       Never raises:  a robot that could not be checked comes back with 0
       branches and a note saying why.

       Solving is the dispatcher's job -- see check().'''

    try:
        mod, phase1, phase2 = import_hybrid(name)
        fk_true = true_fk_of(mod)
    except Exception as e:
        return 0, 0, '%s: %s' % (type(e).__name__, str(e)[:90]), None

    ndof = int(getattr(mod, 'NDOF', len(Q_PROBE)))
    q_true = [float(x) for x in Q_PROBE[:ndof]]

    try:
        T = np.asarray(fk_true(q_true), dtype=float)
    except Exception as e:
        return 0, 0, 'true FK failed: %s: %s' % (type(e).__name__, str(e)[:70]), None

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            seeds = phase1(T)
        except Exception as e:
            return 0, 0, ('Phase I raised %s: %s'
                          % (type(e).__name__, str(e)[:70])), None

    #  Phase I returns all B rows, NaN where a branch does not exist at T;
    #  only the finite ones are seeds, as only finite rows count on the
    #  symbolic path.
    seeds = [q for q in seeds if np.all(np.isfinite(np.asarray(q, dtype=float)))]
    if not seeds:
        return 0, 0, 'Phase I returned no finite branch for a reachable pose', None

    good = 0
    seed_err, final_err, refined = [], [], []
    for i, seed in enumerate(seeds):
        #  How wrong the RAW approximate answer is on the true arm.  This is
        #  the quantity Phase II exists to remove, so it is measured rather
        #  than assumed.
        try:
            e0 = fk_miss(fk_true, seed, T, w_rot_of(name))
        except Exception:
            e0 = float('inf')
        seed_err.append(e0)

        with contextlib.redirect_stdout(buf):
            try:
                r = phase2(T, seed)
                q_ref, error, iters = r['q'], r['fk_error'], r['iterations']
            except Exception as e:
                if verbose:
                    print('      branch %-2d Phase IIa raised %s'
                          % (i, type(e).__name__))
                continue

        if q_ref is None:
            continue
        if not np.all(np.isfinite(np.asarray(q_ref, dtype=float))):
            #  Phase II got lost from this seed and said so (NaN, warning
            #  'not_converged'):  no answer returned, like a branch that does
            #  not exist, so it is neither right nor wrong
            if verbose:
                print('      branch %-2d  seed err %.2e -> lost (NaN, fk_error %.2e)'
                      % (i, e0, error))
            continue
        try:
            e1 = fk_miss(fk_true, q_ref, T, w_rot_of(name))
        except Exception:
            continue
        final_err.append(e1)
        refined.append(q_ref)

        if e1 < HYBRID_TOL:
            good += 1
            if verbose:
                print('      branch %-2d  seed err %.2e -> %.2e   %2d iters  OK'
                      % (i, e0, e1, iters))
        elif verbose:
            print('      branch %-2d  seed err %.2e -> %.2e   %2d iters  '
                  'error %.2e' % (i, e0, e1, iters, error))

    #  The REFINED postures, not the seeds:  a seed belongs to the simplified
    #  arm, and only Phase II's answer is a joint vector of the true one.
    recovered = probe_recovered(refined, q_true, revolute_joints(name))
    note = probe_note(recovered, len(seeds))
    if seed_err and final_err:
        note = ('seed err %.1e -> %.1e;  %s'
                % (min(seed_err), min(final_err), note))
    return good, len(refined), note, recovered


###############################################################################
#
#    The ONE-VARIABLE path
#
#  The same two checks as the other paths.  Completeness matters most here:
#  a 1-D search can step over a basin narrower than its sample spacing, and
#  the only way to notice is to look for a solution you already know is there.
#

def import_onevar(name):
    """Load CodeGen/Python/IK_onevar<name>.py and find what it offers.

       -> (module, solve callable, true-arm fk callable)"""

    path = os.path.join(GEN_DIR, 'IK_onevar%s.py' % name)
    if not os.path.exists(path):
        raise IOError('no generated one-variable code at %s' % path)

    spec = importlib.util.spec_from_file_location('onevar_' + name, path)
    mod = importlib.util.module_from_spec(spec)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        spec.loader.exec_module(mod)

    solve = [getattr(mod, a) for a in dir(mod)
             if a.startswith('solve_') and not a.endswith('_labeled')]
    if not solve:
        raise ValueError('one-variable module has no solve_* entry point')

    tf = getattr(mod, 'true_fk', None)
    fks = [getattr(tf, a) for a in dir(tf or ())] if tf else []
    fks = [f for f in fks if callable(f) and getattr(f, '__name__', '').startswith('fk_')]
    if not fks:
        raise ValueError('one-variable module did not load a true-arm FK')
    return mod, solve[0], fks[0]


def check_onevar(name, verbose=False):
    """Round-trip one robot through its generated ONE-VARIABLE search.

       Returns (solutions that reached the pose, solutions returned, note).
       Never raises."""

    try:
        mod, solve, fk_true = import_onevar(name)
    except Exception as e:
        return 0, 0, '%s: %s' % (type(e).__name__, str(e)[:90]), None

    ndof = int(getattr(mod, 'NDOF', len(Q_PROBE)))
    q_true = [float(x) for x in Q_PROBE[:ndof]]

    try:
        T = np.asarray(fk_true(q_true), dtype=float)
    except Exception as e:
        return 0, 0, 'true FK failed: %s: %s' % (type(e).__name__, str(e)[:70]), None

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            #  A dict with exists False only says T is near a degenerate
            #  condition of T alone (degenerate_target):  it is no solution.
            sols = [s for s in solve(T) if s['exists']]
        except Exception as e:
            return 0, 0, 'search raised %s: %s' % (type(e).__name__, str(e)[:70]), None

    if not sols:
        return 0, 0, ('the search found nothing for a pose built from this '
                      "arm's own FK"), None

    good = 0
    for i, s in enumerate(sols):
        try:
            e = fk_miss(fk_true, s['q'], T, w_rot_of(name))
        except Exception:
            continue
        if e < TOL:
            good += 1
        if verbose:
            print('      %-6s = %9.4f  pose err %.2e  %s'
                  % (mod.KNOWN_VARIABLE, s['known_value'], e,
                     'OK' if e < TOL else 'FAILED'))

    #  COMPLETENESS.  The pose was built from q_true, so q_true is a solution;
    #  a search that returns four other solutions and not that one has stepped
    #  over its basin.
    recovered = probe_recovered([s['q'] for s in sols], q_true,
                                revolute_joints(name))
    return good, len(sols), probe_note(recovered, len(sols)), recovered


def import_redundant(name):
    """Load CodeGen/Python/IK_redundant<name>.py.  -> the module."""
    path = os.path.join(GEN_DIR, 'IK_redundant%s.py' % name)
    if not os.path.exists(path):
        raise IOError('no generated redundant code at %s' % path)
    spec = importlib.util.spec_from_file_location('redundant_' + py_ident(name), path)
    mod = importlib.util.module_from_spec(spec)
    with contextlib.redirect_stdout(io.StringIO()):
        spec.loader.exec_module(mod)
    return mod


#  REDUNDANT_RANDOM_PSI:  random free-joint values at which every existing
#  branch of the closed form must reproduce T (soundness away from the optima):
#  this many over the whole range, and half as many near each optimum.
#  REDUNDANT_STEP:  how far the free joints are moved to test that an optimum
#  is a local maximum of the merit.
REDUNDANT_RANDOM_PSI = 10
REDUNDANT_STEP = 1e-3


def check_redundant(name, verbose=False):
    """Round-trip one robot through its generated REDUNDANT entry point.

       A redundant arm has infinitely many joint-solution-vectors at T, so:

         sound      every optimum reproduces T, and so does every branch of
                    the closed form at REDUNDANT_RANDOM_PSI random values of
                    the free joints (where the branch exists)
         complete   the closed form at the PROBE's own free-joint values
                    returns the probe (the optima are other joint-poses)
         optimum    J N = 0 at each optimum (the null space keeps the hand
                    still), and moving its free joints by +-REDUNDANT_STEP on
                    its branch does not raise the merit

       An optimum counts as good only if it passes all three of its checks.
       Returns (good, n, note, recovered).  Never raises."""
    try:
        mod = import_redundant(name)
        ident = py_ident(name)
        solve = getattr(mod, 'solve_' + ident)
        given = getattr(mod, 'ikin_%s_given' % ident)
        merit = getattr(mod, 'merit_' + ident)
        fk = getattr(mod.true_fk, 'fk_' + ident)
        jac = getattr(mod.true_fk, 'jacobian_' + ident)
    except Exception as e:
        return 0, 0, '%s: %s' % (type(e).__name__, str(e)[:90]), None

    ndof, fi = mod.NDOF, list(mod.FREE_INDEX)
    q_true = np.array([float(x) for x in Q_PROBE[:ndof]])
    T = np.asarray(fk(q_true), dtype=float)
    miss = lambda q: fk_miss(fk, q, T, mod.W_ROT)   # W_ROT = L_reach;  no FK cache needed
    rev = [bool(x) for x in mod.REVOLUTE]   # not revolute_joints():  no FK cache needed

    with contextlib.redirect_stdout(io.StringIO()):
        try:
            fam = solve(T)
        except Exception as e:
            return 0, 0, 'solve raised %s: %s' % (type(e).__name__, str(e)[:70]), None
    optima = fam['optima']
    if not optima:
        return 0, 0, "no optimum found for a pose built from this arm's own FK", None

    good, n, why = 0, 0, []
    for s in optima:
        n += 1
        q = np.asarray(s['q'], dtype=float)
        ok = miss(q) < TOL
        ns = getattr(mod, 'nullspace_' + ident)(q)
        J = np.asarray(jac(q), dtype=float)
        jn = float(np.max(np.abs(J @ ns['N']))) if np.all(np.isfinite(ns['N'])) else np.inf
        if not jn < 1e-8 * max(1.0, float(np.max(np.abs(J)))):
            ok = False
            why.append(f'J N = {jn:.1e}')
        m0 = merit(q)
        for ax in range(len(fi)):
            for d in (-REDUNDANT_STEP, REDUNDANT_STEP):
                psi = np.array(s['psi'], dtype=float)
                psi[ax] += d
                with np.errstate(all='ignore'):
                    rows = given(T, *psi)
                qb = np.asarray(rows[s['branch']], dtype=float)
                if np.all(np.isfinite(qb)) and miss(qb) < TOL and merit(qb) > m0 * (1 + 1e-9):
                    ok = False
                    why.append(f'merit rises off an optimum (free joint {ax})')
        good += ok
        if verbose:
            print('      optimum psi %s  merit %.4g  pose err %.1e  J N %.1e'
                  % (np.round(s['psi'], 4), s['merit'], miss(q), jn))

    #  Random free-joint values over the whole range, and near each optimum:
    #  with two free joints most of the range leaves the others out of reach,
    #  so uniform draws alone can test nothing.
    rng = np.random.default_rng(0)
    lo, hi = np.array(mod.SEARCH_LO), np.array(mod.SEARCH_HI)
    draws = [rng.uniform(lo, hi) for _ in range(REDUNDANT_RANDOM_PSI)]
    draws += [np.asarray(o['psi']) + rng.uniform(-0.3, 0.3, len(fi))
              for o in optima for _ in range(REDUNDANT_RANDOM_PSI // 2)]
    for psi in draws:
        with np.errstate(all='ignore'):
            rows = given(T, *psi)
        for qb in rows:
            qb = np.asarray(qb, dtype=float)
            if np.all(np.isfinite(qb)):
                n += 1
                good += miss(qb) < TOL

    with np.errstate(all='ignore'):
        rows = given(T, *q_true[fi])
    recovered = probe_recovered([np.asarray(r, dtype=float) for r in rows
                                 if np.all(np.isfinite(np.asarray(r, dtype=float)))],
                                list(q_true), rev)
    note = f'{len(optima)} optima;  ' + probe_note(recovered, len(rows))
    if why:
        note += ';  ' + ', '.join(sorted(set(why)))
    return good, n, note, recovered


###############################################################################
#
#    Which path did this robot take, and therefore which check applies
#

def detect_path(name):
    """'symbolic', 'hybrid', 'onevar' or None, from the artifacts on disk.

       Returns (path, note).

       READ OFF THE ARTIFACTS, not re-derived.  The alternative -- re-solving
       and asking the blackboard -- would make the checker's answer depend on a
       second solve rather than on what was actually shipped, which is the one
       thing a checker of generated code must not do.  What makes it reliable
       is the naming:  one file per path, under the TRUE robot's name:

           IK_hybrid_<name>.py     only the hybrid path writes this
           IK_onevar<name>.py      only the one-variable path writes this
           IK_redundant<name>.py   only the redundant path writes this
           IK_equations<name>.py   only the symbolic path writes this

       The other paths write closed forms too, but never under this name:  a
       hybrid solve writes IK_equations<derived>.py, carrying the derived arm's
       name, and a one-variable solve writes IK_conditional<name>.py, whose own
       name says the equations hold only conditionally.  That separation exists
       exactly so questions like this one have an unambiguous answer."""

    candidates = [('hybrid',   os.path.join(GEN_DIR, 'IK_hybrid_%s.py' % name)),
                  ('onevar',   os.path.join(GEN_DIR, 'IK_onevar%s.py' % name)),
                  ('redundant', os.path.join(GEN_DIR, 'IK_redundant%s.py' % name)),
                  ('symbolic', os.path.join(GEN_DIR, 'IK_equations%s.py' % name))]
    present = [(p, f) for p, f in candidates if os.path.exists(f)]

    if not present:
        return None, 'nothing generated for %s' % name
    if len(present) == 1:
        return present[0][0], ''

    #  NOT legitimate:  a robot solves one way or another.  Almost always all
    #  but one is left over from an earlier run, before the robot changed
    #  character.  Go with the newest and SAY SO, rather than picking silently
    #  -- a checker that quietly tested the stale artifact would report a
    #  confident PASS about code nobody is using.
    present.sort(key=lambda pf: os.path.getmtime(pf[1]), reverse=True)
    newer = present[0][0]
    stale = ', '.join(os.path.basename(f) for _, f in present[1:])
    return newer, ('%s also exist(s) -- checking the newest (%s);  the rest '
                   'are stale, delete them' % (stale, newer))


def check(name, resolve=True, verbose=False):
    '''Closed-loop check of whatever IKBT generated for `name`.

       Determines the path from the artifacts and runs the matching check:

         symbolic  q -> T = FK(q) -> ikin_*(T) -> FK(each branch) == T
         hybrid    q -> T = FK_true(q) -> Phase I -> Phase II
                                       -> FK_true(refined) == T
         onevar    q -> T = FK(q) -> 1-D search -> FK(each found) == T

       and on every path, was q itself among the answers.

       name:    robot name
       resolve: re-run ikSolver.py first (False re-uses what is on disk)
       returns: (good, n, note, path, recovered)
                good       returned joint vectors that reproduce the target
                n          joint vectors returned
                recovered  True/False:  is the probe joint vector among them;
                           None when nothing could be checked

       Never raises:  a robot that could not be checked comes back with 0
       poses and a note saying why.

       WHY ONE ENTRY POINT.  The two paths ask the same question -- does the
       code IKBT just wrote put this arm at the pose it was asked for -- and a
       caller with a robot name in hand has no reason to know which branch of
       the tree answered it.  Keeping them apart meant every caller had to
       decide first, using the same artifact test that now lives here once.'''

    if resolve:
        ok, why = solve_robot(name)
        if not ok:
            return 0, 0, why, None, None

    path, note = detect_path(name)
    if path is None:
        return 0, 0, note, None, None

    if path == 'hybrid':
        good, n, hnote, recovered = check_hybrid(name, verbose=verbose)
    elif path == 'onevar':
        good, n, hnote, recovered = check_onevar(name, verbose=verbose)
    elif path == 'redundant':
        good, n, hnote, recovered = check_redundant(name, verbose=verbose)
    else:
        good, n, hnote, recovered = check_symbolic(name, verbose=verbose)

    #  detect_path's note is a WARNING about the artifacts;  the checker's is a
    #  measurement.  Both matter, so neither is dropped.
    both = '; '.join(x for x in (note, hnote) if x)
    return good, n, both, path, recovered


def closed_loop_failures(good, n, recovered):
    '''The two requirements every checked robot must meet, on every path.

         SOUND     every returned joint vector reproduces the target T
         COMPLETE  the joint vector T was built from is among them

       Neither needs a stored expectation:  T came from the arm's own FK, so a
       returned vector that misses it is wrong, and the probe is a solution
       that is known to exist.  Returns a list of complaints, empty = pass.'''

    bad = []
    if good < n:
        bad.append(f'{n - good} of {n} returned joint vectors miss the target')
    if recovered is False:
        bad.append('the probe joint vector is not among them')
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('robots', nargs='*', help='robots to check')
    ap.add_argument('--keep', action='store_true',
                    help='use the existing generated code, do not re-solve')
    ap.add_argument('--verbose', action='store_true',
                    help='say why each failing pose failed')
    ap.add_argument('--degenerate', action='store_true',
                    help='measure the symbolic path at degenerate targets '
                         '(tool straight down, joints at multiples of pi/2, '
                         'axis-aligned), before and after a reference repair')
    ap.add_argument('--closest', action='store_true',
                    help='check closest_<R>(T) (symbolic path) at off-subspace, '
                         'out-of-reach and reachable targets:  sound, a local '
                         'minimum, and not beaten by an independent multistart')
    ap.add_argument('--breaks', action='store_true',
                    help='check the one-variable search at targets built beside '
                         'the breaks (poles) of its conditional closed form')
    ap.add_argument('--targets', type=int, default=80,
                    help='--degenerate: pi/2 targets per robot (default 80); '
                         'tool-down targets are half that.  --closest: a '
                         'quarter of it of each kind')
    ap.add_argument('--seed', type=int, default=0,
                    help='--degenerate, --closest, --breaks: random seed (default 0)')
    a = ap.parse_args(argv)

    names = a.robots if a.robots else DEFAULT_ROBOTS
    if a.degenerate:
        return main_degenerate(names, a)
    if a.closest:
        return main_closest(names, a)
    if a.breaks:
        return main_breaks(names, a)

    print('')
    print('  Does the GENERATED code put the arm at the pose it was asked for?')
    print('  The path is detected per robot, from the artifacts on disk:')
    print('    symbolic  q -> T = FK(q) -> ikin_*(T) -> FK(each branch) == T')
    print('    hybrid    q -> T = FK_true(q) -> Phase I -> Phase II')
    print('                                  -> FK_true(refined) == T')
    print('    onevar    q -> T = FK(q) -> 1-D search -> FK(each found) == T')
    print('    redundant q -> T = FK(q) -> solve -> FK(each optimum) == T, J N = 0,')
    print('                each a local maximum of the merit')
    print('  and on every path, q itself must be among the answers (redundant:')
    print('  among the closed form\'s branches at q\'s own free-joint values).')
    print("  T comes from the robot's own FK, so it is reachable by")
    print("  construction and a failure is the solver's, never the target's.")
    print('')
    print('  %-16s %-9s %8s  %s' % ('robot', 'path', 'poses', 'note'))
    print('  ' + '-' * 70)

    failures, unsolved = [], []
    for name in names:
        good, n, note, path, recovered = check(name, resolve=not a.keep,
                                               verbose=a.verbose)
        if n == 0:
            #  NO GENERATED IK means the robot was not solved:  reported, not
            #  failed.  Generated IK that cannot be run, or returns nothing for
            #  a pose built from the arm's own FK, is a failure.
            if path is None:
                flag = ''
                unsolved.append(name)
            else:
                flag = '  <-- FAIL: generated IK could not be checked'
                failures.append(name)
            print('  %-16s %-9s %8s  %s%s'
                  % (name, path or '-', '-', note, flag))
            continue

        fail = closed_loop_failures(good, n, recovered)
        flag = ('  <-- FAIL: ' + '; '.join(fail)) if fail else ''
        if fail:
            failures.append(name)
        print('  %-16s %-9s %8s  %s%s'
              % (name, path, '%d/%d' % (good, n), note, flag))

    print('')
    if unsolved:
        print('  Not solved (no generated IK): %s' % ', '.join(unsolved))
    if failures:
        print('  FAIL: %s' % ', '.join(sorted(set(failures))))
        print('')
        return 1
    print('  PASS: every returned joint vector reproduces T, and the probe')
    print('        joint vector is among them, for every checked robot.')
    print('')
    return 0


def main_degenerate(names, a):
    '''--degenerate:  the symbolic path's generated closed form at degenerate
       targets, before and after the reference repair (stage S1a).  Exit 1
       if the repair leaves a generating joint-pose missing, or finds no valid
       joint-solution-vector at an arm-singular target.'''

    import scripts.degenerate_targets as dg

    print('')
    print('  The generated closed form at DEGENERATE targets, before -> after repair')
    print('  (definitions: scripts/degenerate_targets.py)')
    print(f'  seed {a.seed}')
    print('')
    failures, skipped = [], []
    for name in names:
        if not a.keep:
            ok, why = solve_robot(name)
            if not ok:
                skipped.append(f'{name} ({why[:60]})')
                continue
        path, _ = detect_path(name)
        if path != 'symbolic':
            skipped.append(f'{name} ({path or "not solved"})')
            continue
        try:
            arm, res = dg.measure(name, n_halfpi=a.targets,
                                  n_down=max(1, a.targets // 2), seed=a.seed)
        except Exception as e:
            print(f'  {name}  could not be measured: {type(e).__name__}: {str(e)[:70]}'
                  '  <-- FAIL')
            failures.append(name)
            continue
        for line in dg.report(name, arm, res):
            print(line)
        bad = dg.failures(res)
        if bad:
            print('    <-- FAIL: ' + '; '.join(bad))
            failures.append(name)
        print('')

    if skipped:
        print('  Not measured (symbolic path only): ' + ', '.join(skipped))
    if failures:
        print('  FAIL: ' + ', '.join(failures))
        print('')
        return 1
    print('  PASS: after repair, every generating joint-pose is recovered at every')
    print('        regular target, and every singular target has a valid vector.')
    print('')
    return 0


###############################################################################
#
#    --breaks:  the one-variable search beside the breaks of its closed form
#

#  How close to a break the targets are built, and how many per distance.
BREAK_EPS = (1e-2, 1e-3, 1e-6, 1e-9)
#  Beside a break of T alone, closer still:  where the closed form loses
#  precision (ArmRobo's d_6 = .../r_23) and repaired mode must recover.
TARGET_EPS = (1e-3, 1e-6, 1e-9, 1e-12, 0.0)
BREAK_TARGETS = 10
BREAK_SINGULAR = 1e8      # cond(J) at the generating joint-pose above this:  arm-singular


def near_break_targets(mod, n, eps, rng, tries=40, of_target=False):
    '''[(T, q)]:  up to n targets T = FK(q) whose own branch of the
       conditional closed form sits eps from a break -- a denominator watch
       value (watch_<R>_given) crossing zero.  From a random joint-pose q,
       one joint at a time is scanned over its range for a sign change of a
       denominator of q's branch that depends on the assumed variable,
       bisected to the zero, and moved eps off it.
       Generic:  on C-Arm with th_6 assumed it finds th_2 = +-pi/2.

       The search's targets near a pole are where its locate-seed-polish step
       (locate, seed, polish) is needed;  random targets land there about 6
       times in 10,000.  [] when the closed form has no denominator watch.

       of_target:  beside a denominator of T ALONE instead (TARGET_WATCHES,
       ArmRobo's d_6:  r_23 = 0), where the search cannot locate the break
       and must say so (degenerate_target).'''
    cond, ident = mod.cond_ik, py_ident(mod.ROBOT)
    watch = getattr(cond, 'watch_%s_given' % ident, None)
    table = getattr(cond, 'WATCHES', None)
    if watch is None or not table:
        return []
    fk = getattr(mod.true_fk, 'fk_' + ident)
    ikin = getattr(cond, 'ikin_%s_given' % ident)
    K, rev, ndof = mod.KNOWN_INDEX, np.asarray(mod.REVOLUTE), mod.NDOF

    def branch_of(q):
        T = np.asarray(fk(q), dtype=float)
        with np.errstate(all='ignore'):
            rows = ikin(np.matrix(T), q[K])
        for b, r in enumerate(rows):
            d = np.asarray(r, dtype=float) - q
            d = np.where(rev, (d + np.pi) % (2 * np.pi) - np.pi, d)
            if np.all(np.isfinite(d)) and np.max(np.abs(d)) < 1e-8:
                return T, b
        return T, None

    def den(q, b, j, dt=0.0):
        T = np.asarray(fk(q), dtype=float)
        with np.errstate(all='ignore'):
            w = watch(T, q[K] + dt)
        return float(w[b][j]) if w and b < len(w) else float('nan')

    #  A BREAK THAT MOVES WITH THE ASSUMED VARIABLE, or (of_target) one of T
    #  ALONE (ArmRobo's d_6:  r_23 = 0):  a degenerate condition of the
    #  target, the same at every value of the assumed variable, which no grid
    #  locates and locate-seed-polish is not for.  The classification is
    #  the generated one, TARGET_WATCHES, from the solution graph.
    of_T = set(getattr(cond, 'TARGET_WATCHES', None) or [])

    out = []
    for _ in range(n * tries):
        if len(out) >= n:
            break
        q = np.where(rev, rng.uniform(-np.pi, np.pi, ndof), rng.uniform(-1, 1, ndof))
        T, b = branch_of(q)
        if b is None:
            continue
        js = [j for j, k in enumerate(cond.SLOT_WATCHES[b]) if table[k][1] == 'denominator']
        if not js:
            continue
        js = [j for j in js if (cond.SLOT_WATCHES[b][j] in of_T) == of_target]
        if not js:
            continue
        j = int(rng.choice(js))
        i = int(rng.integers(ndof))
        #  a random phase:  a grid through x = 0 or pi lands ON the zero of a
        #  sin() denominator, and the product of neighbours is then 0, not < 0
        span = 2 * np.pi if rev[i] else 2.0
        grid = (-span / 2 + rng.uniform(0, span / 64)) + span / 64 * np.arange(64)
        vals = []
        for x in grid:
            qq = q.copy()
            qq[i] = x
            vals.append(den(qq, b, j))
        for a in range(len(grid) - 1):
            if np.isfinite(vals[a]) and np.isfinite(vals[a + 1]) and vals[a] * vals[a + 1] < 0:
                lo, hi, f_lo = grid[a], grid[a + 1], vals[a]
                for _ in range(60):
                    mid = 0.5 * (lo + hi)
                    qq = q.copy()
                    qq[i] = mid
                    f = den(qq, b, j)
                    if not np.isfinite(f):
                        break
                    if (f < 0) == (f_lo < 0):
                        lo, f_lo = mid, f
                    else:
                        hi = mid
                qq = q.copy()
                qq[i] = 0.5 * (lo + hi) + eps * rng.choice([-1.0, 1.0])
                T2, b2 = branch_of(qq)
                #  beside a break of T alone the closed form itself loses
                #  q from about 1e-9 (that is the point), so it cannot be
                #  asked to confirm the branch:  the target is FK(q)
                if b2 is not None or of_target:
                    out.append((T2, qq))
                break
    return out


def py_ident(name):
    return name.replace('-', '_')


def main_breaks(names, a):
    '''--breaks:  completeness of the one-variable search at targets built
       BESIDE a break of its conditional closed form (near_break_targets()),
       BREAK_TARGETS at each distance in BREAK_EPS.  Exit 1 if a regular
       target's generating joint-pose is missing, a singular target gets no
       valid joint-solution-vector, or a returned one does not reach T.

       A break can be an ARM singularity as well as one of the formula
       (ArmRobo's sin(th_3) = 0:  cond(J) 1e11-1e18 beside it).  There the
       generating joint-pose is one point of a near-continuum, so, as in
       --degenerate, a target with cond(J) above BREAK_SINGULAR needs a
       valid joint-solution-vector, not that one.

       Then beside a break of T ALONE (near_break_targets(of_target=True)),
       which the search cannot locate, at regular targets:  exit 1 if it
       misses the generating joint-pose without every dict carrying
       degenerate_target, or returns one that does not reach T.'''
    print('')
    print('  The one-variable search beside the breaks (poles) of its closed form')
    print(f'  seed {a.seed},  {BREAK_TARGETS} targets at each distance')
    print('')
    failures, skipped = [], []
    for name in names:
        if not a.keep:
            ok, why = solve_robot(name)
            if not ok:
                skipped.append(f'{name} ({why[:60]})')
                continue
        path, _ = detect_path(name)
        if path != 'onevar':
            skipped.append(f'{name} ({path or "not solved"})')
            continue
        mod, solve, fk_true = import_onevar(name)
        rev = revolute_joints(name)
        rng = np.random.default_rng(a.seed)
        bad = []
        for eps in BREAK_EPS:
            targets = near_break_targets(mod, BREAK_TARGETS, eps, rng)
            if not targets:
                print(f'  {name:<16} no denominator of the closed form changes sign with {mod.KNOWN_VARIABLE}:  nothing to build targets beside')
                break
            found = unsound = singular = none = 0
            cond = getattr(mod.true_fk, 'cond_' + py_ident(name))
            for T, q in targets:
                with contextlib.redirect_stdout(io.StringIO()):
                    sols = [s for s in solve(T) if s['exists']]
                ok = [s for s in sols
                      if fk_miss(fk_true, s['q'], T, w_rot_of(name)) < TOL]
                unsound += len(sols) - len(ok)
                if cond(q) > BREAK_SINGULAR:
                    singular += 1
                    none += not ok
                else:
                    found += probe_recovered([s['q'] for s in sols], list(q), rev)
            line = (f'  {name:<16} eps {eps:<6g} q found {found}/{len(targets) - singular}'
                    f' regular,  {singular} singular ({none} with no valid vector),'
                    f'  unsound {unsound}')
            if found < len(targets) - singular or unsound or none:
                line += '  <-- FAIL'
                bad.append(eps)
            print(line, flush=True)

        #  BESIDE A BREAK OF T ALONE:  the search cannot locate it, so where it
        #  misses the generating joint-pose every dict must say so
        #  (degenerate_target), an empty answer included.  Regular targets
        #  only:  where the arm is singular too (ArmRobo's r_23 also vanishes
        #  with sin(th_3), a break that moves with th_3) the rows above
        #  measure it, and the search returns points of a near-continuum.
        for eps in TARGET_EPS:
            targets = near_break_targets(mod, BREAK_TARGETS, eps, rng, of_target=True)
            if not targets:
                print(f'  {name:<16} eps {eps:<6g} T alone:  no targets built')
                continue
            found = warned = unsound = silent = singular = repaired = 0
            cond = getattr(mod.true_fk, 'cond_' + py_ident(name))
            for T, q in targets:
                if cond(q) > BREAK_SINGULAR:
                    singular += 1
                    continue
                for rep in (False, True):
                    with contextlib.redirect_stdout(io.StringIO()):
                        sols = solve(T, repair=rep)
                    live = [s for s in sols if s['exists']]
                    ok = [s for s in live
                          if fk_miss(fk_true, s['q'], T, w_rot_of(name)) < TOL]
                    unsound += len(live) - len(ok)
                    hit = probe_recovered([s['q'] for s in live], list(q), rev)
                    if rep:
                        repaired += hit
                        continue
                    w = bool(sols) and all('degenerate_target' in s['warnings'] for s in sols)
                    warned += w
                    found += hit
                    silent += not hit and not w
            regular = len(targets) - singular
            line = (f'  {name:<16} eps {eps:<6g} T alone:  q found {found}/{regular},'
                    f' repaired {repaired}/{regular} regular ({singular} singular),'
                    f'  warned {warned},  missed and not warned {silent},  unsound {unsound}')
            if silent or unsound or repaired < regular:
                line += '  <-- FAIL'
                bad.append(eps)
            print(line, flush=True)
        if bad:
            failures.append(name)

    print('')
    if skipped:
        print('  Not measured (one-variable path only): ' + ', '.join(skipped))
    if failures:
        print('  FAIL: ' + ', '.join(failures))
        print('')
        return 1
    print('  PASS: every regular target\'s generating joint-pose found beside every')
    print('        break, every singular one given a valid vector, and every')
    print('        joint-solution-vector returned reaches T;  beside a break of T')
    print('        alone, every miss carries degenerate_target and repair=True')
    print('        finds the generating joint-pose.')
    print('')
    return 0


def main_closest(names, a):
    '''--closest:  the symbolic path's closest_<R>(T), in IK_checked<R>.py,
       at targets the arm cannot reach -- off its subspace (the hand turned
       0.3 rad and moved 0.1 L_reach from a reachable end-effector-pose), and
       also out of reach (that, with the position scaled by 1.5) -- and at
       reachable ones.  Against an oracle that shares nothing with the
       generated code:  the FK from the pickle and numeric_ik's damped least
       squares.  Exit 1 if

         unsound     a returned distance is not the distance its q has
         not minimum a q with no warning is not a local minimum:  moving one
                     joint by CLOSEST_STEP either way gets nearer
         not nearest the nearest q returned is farther than the best of
                     CLOSEST_STARTS independent random starts, and does not
                     say it stopped short of a minimum (a flagged shortfall
                     is reported, not hidden:  the rule of repaired mode)
         reachable   a reachable target is not reached (distance > 1e-6 L)'''

    import ikbtbasics.numeric_ik as nik

    print('')
    print('  closest_<R>(T) at targets the arm cannot reach, and at ones it can')
    print(f'  seed {a.seed},  {a.targets // 4} targets of each kind per robot')
    print('')
    failures, skipped = [], []
    for name in names:
        if not a.keep:
            ok, why = solve_robot(name)
            if not ok:
                skipped.append(f'{name} ({why[:60]})')
                continue
        path, _ = detect_path(name)
        pyf = os.path.join(GEN_DIR, f'IK_checked{name}.py')
        if path != 'symbolic' or not os.path.exists(pyf):
            skipped.append(f'{name} ({path or "not solved"})')
            continue
        spec = importlib.util.spec_from_file_location('closest_mod', pyf)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        closest = getattr(mod, 'closest_' + name.replace('-', '_'))
        M = load_mechanism(name)
        fk, jac = nik.fk_callable(M), nik.jacobian_callable(M)
        L = nik.L_reach(M)
        rev = np.array([M.vv[r] == 1 for r in range(M.ndof)])
        rng = np.random.default_rng(a.seed)

        def rand_q():
            return np.where(rev, rng.uniform(-np.pi, np.pi, M.ndof),
                            rng.uniform(-L, L, M.ndof))

        def dist(q, T):
            return nik.pose_error(np.asarray(fk(q), dtype=float), T, L)[1]

        bad = dict.fromkeys(('unsound', 'not minimum', 'not nearest', 'reachable'), 0)
        n_t, n_q, worst_gain = 0, 0, 0.0
        for kind in ('reach', 'off', 'far'):
            for _ in range(max(1, a.targets // 4)):
                T = np.array(fk(rand_q()), dtype=float)
                if kind != 'reach':
                    ax = rng.normal(size=3)
                    ax /= np.linalg.norm(ax)
                    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                    T[:3, :3] = (np.eye(3) + np.sin(0.3) * K
                                 + (1 - np.cos(0.3)) * K @ K) @ T[:3, :3]
                    T[:3, 3] += 0.1 * L * rng.normal(size=3)
                if kind == 'far':
                    T[:3, 3] *= 1.5
                n_t += 1
                sols = [s for s in closest(T) if s['exists']]
                for s in sols:
                    n_q += 1
                    d = dist(s['q'], T)
                    if not abs(d - s['fk_error']) <= 1e-9 * L:
                        bad['unsound'] += 1
                    if 'dls_stopped_short' in s['warnings']:
                        continue
                    for i in range(M.ndof):
                        for h in (CLOSEST_STEP, -CLOSEST_STEP):
                            q = np.array(s['q'], dtype=float)
                            q[i] += h if rev[i] else h * L
                            gain = d - dist(q, T)
                            worst_gain = max(worst_gain, gain / L)
                            if gain > 1e-10 * L:
                                bad['not minimum'] += 1
                nearest = min(sols, key=lambda s: s['fk_error'], default=None)
                best = nearest['fk_error'] if nearest else np.inf
                ref = min(nik.solve_numeric(fk, jac, rand_q(), T, L, max_iter=1000)['metric']
                          for _ in range(CLOSEST_STARTS))
                short = nearest is not None and ('dls_stopped_short'
                                                    in nearest['warnings'])
                if best > ref + 1e-6 * L and not short:
                    bad['not nearest'] += 1
                if kind == 'reach' and not best <= 1e-6 * L:
                    bad['reachable'] += 1
        fails = [f'{v} {k}' for k, v in bad.items() if v]
        print(f'  {name:<16} {n_t:3d} targets, {n_q:4d} joint-solution-vectors,'
              f'  largest gain from a joint step {worst_gain:.1e} L'
              + ('  <-- FAIL: ' + '; '.join(fails) if fails else ''))
        if fails:
            failures.append(name)

    print('')
    if skipped:
        print('  Not measured (symbolic path only): ' + ', '.join(skipped))
    if failures:
        print('  FAIL: ' + ', '.join(failures))
        print('')
        return 1
    print('  PASS: every distance returned is the distance its q has, every q')
    print('        is a local minimum, and none is beaten by the multistart.')
    print('')
    return 0


if __name__ == '__main__':
    sys.exit(main())
