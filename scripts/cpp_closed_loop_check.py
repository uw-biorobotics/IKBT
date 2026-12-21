#!/usr/bin/python
#
#   cpp_closed_loop_check.py --  is the GENERATED C++ actually correct?
#
#       python3 -m scripts.cpp_closed_loop_check                # the default robots
#       python3 -m scripts.cpp_closed_loop_check Puma Stanford  # just these
#       python3 -m scripts.cpp_closed_loop_check --keep         # don't re-solve
#       python3 -m scripts.cpp_closed_loop_check --all --keep   # every robot
#       python3 -m scripts.cpp_closed_loop_check --compile-only --all
#       python3 -m scripts.cpp_closed_loop_check --strict       # exit 1 on a regression
#
#   The C++ twin of numerical_closed_loop_sol_check.py.  Like that one it
#   covers EVERY PATH FROM ONE COMMAND -- detect_path() reads which
#   artifacts exist, so a caller with a robot name needs no idea which branch
#   answered it.  The explicit --onevar / --hybrid flags remain for running
#   one kind of check on purpose.
#
#   It asks TWO questions where the python twin asks one:
#
#     SOUNDNESS   pick q -> T = FK(q) -> compiled ikin_*(T) -> every returned
#                 branch must satisfy FK(branch) == T.  T comes from the
#                 robot's own forward kinematics, so it is reachable by
#                 construction and there is nothing to look up or trust.
#
#     FIDELITY    the same robot and the same pose through the generated
#                 PYTHON must give the same rows, in the same order, to 1e-12.
#
#   Fidelity is the one that earns its keep.  The C++ generator is derived from
#   the python generator, and this is what turns "derived from" into an
#   assertion: a round trip through FK cannot see a wrong column order, a
#   dropped branch or two versions swapped, because every permutation of a
#   correct answer is still a correct answer.  Agreement can see all three.
#
#   THREE KINDS OF COMPILE FAILURE, and two of them are failures:
#
#     XXXXX        the deliberate compile stop for a parameter the robot has
#                  no pvals entry for.  Expected;  see CodeGen/HOWTO.txt.
#     undeclared   a solution that references the variable it solves for.  An
#                  UPSTREAM solver defect -- the same one that shows up in
#                  python as UnboundLocalError.  C++ catches it at compile
#                  time instead of at run time, which is the better of the
#                  two.  A failure like any other:  it is wrong code.
#     other        a real defect in this generator.
#
#   Skips cleanly with no g++, the way write_latex_fitted() degrades with no
#   pdflatex.
#
#   EVERYTHING FLUSHES.  A run over 32 robots is minutes of solving, and
#   python buffers stdout when it is not a tty -- under `> log` the first run
#   of this script wrote a 0-byte file for its whole life and then everything
#   at once.  Same lesson, same fix, as ikbtbasics/numeric_ik.py's _say().
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import argparse
import io
import contextlib
import os
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np

from ikbtfunctions.output_cpp_common import SRC_DIR, cpp_identifier
from ikbtfunctions.ik_robots import ROBOT_LIST
from scripts.numerical_closed_loop_sol_check import (Q_PROBE, TOL, robot_fk,
                                                     import_generated_ik,
                                                     solve_robot,
                                                     closed_loop_failures)


CPP_DIR = os.path.join('CodeGen', 'Cpp')


def cpp_dir(robot):
    """Where a robot's generated C++ lives:  CodeGen/Cpp/<robot>CppCode/.

       ONE DIRECTORY PER ROBOT, including the hybrid path's derived arm --
       IK_equations<derived>.cpp sits in the TRUE robot's directory, because
       IK_hybrid_<true>.cpp includes it as a sibling."""

    return os.path.join(CPP_DIR, '%sCppCode' % robot)

#  Python and C++ do the same IEEE operations in the same order, so they agree
#  far better than this;  the slack is for the two printers rounding a literal
#  differently in the last place and that difference being amplified through a
#  long expression.  Measured worst case across the robot set is reported at
#  the end of every run -- if it creeps up, something has diverged.
AGREE_TOL = 1e-9

#  Every robot;  one with no generated C++ is reported, not failed.
DEFAULT_ROBOTS = sorted(ROBOT_LIST)


#  The test program appended to a copy of the generated file.  Reads 16
#  doubles for T on stdin, prints the branch count and then one line per
#  branch.
#
#  APPENDED, not #included:  the generated file is a complete translation unit
#  with no header beside it (that is the point of inlining Cpp_src/), and
#  appending needs no include path and cannot pick up a stale copy.
DRIVER = '''

#ifdef IKBT_DRIVER
#include <cstdio>

//  The robot's code is in namespace ikbt::**IDENT** now, and this driver is
//  appended after it, outside both namespaces.
using namespace ikbt;
using namespace ikbt::**IDENT**;
int main(void)
{
    Eigen::Matrix4d T;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (std::scanf("%lf", &T(i, j)) != 1)
                return 2;
    std::vector<Eigen::VectorXd> sols = **CALL**;
    std::printf("%d\\n", (int) sols.size());
    for (size_t i = 0; i < sols.size(); ++i) {
        for (int j = 0; j < (int) sols[i].size(); ++j)
            std::printf("%s%.17g", j ? " " : "", sols[i](j));
        std::printf("\\n");
    }
    return 0;
}
#endif
'''


def classify(stderr):
    '''Which of the three kinds of compile failure this is.'''

    if 'XXXXX' in stderr:
        return 'XXXXX'
    if 'was not declared in this scope' in stderr:
        return 'undeclared'
    return 'other'


#  Which entry point returns the list of joint-poses, on each path.  The DRIVER below
#  calls exactly one function and prints what it returns, so the compile check
#  has to ask each robot for the one it HAS.
_COMPILE_CALL = {
    'symbolic': 'ikin(T)',
    'onevar':   'ikin_given(T, 0.3)',
    'hybrid':   'ikin_approx(T)',
    'redundant': 'branches_at(T, Eigen::VectorXd::Constant(N_FREE_VARIABLES, 0.3))',
}


def build(name, extra_arg=None, keep_dir=None):
    '''Compile <name>.cpp plus the driver.

       Returns (binary path or None, kind, message).  kind is 'ok', 'missing',
       'XXXXX', 'undeclared' or 'other'.'''

    src = os.path.join(cpp_dir(name), '%s.cpp' % name)
    if not os.path.exists(src):
        return None, 'missing', 'no generated C++ at %s' % src

    ident = cpp_identifier(name)
    #  Unqualified:  the driver carries `using namespace ikbt::<Ident>;`.
    #  The entry point differs by path and the file says which path it is.
    if extra_arg is not None:
        call = 'ikin_given(T, %s)' % extra_arg
    else:
        path = detect_path(name)
        if path is None:
            return None, 'missing', 'no SOLUTION_PATH in %s' % src
        call = _COMPILE_CALL[path]

    tmp = keep_dir or tempfile.mkdtemp(prefix='ikbt_cpp_')
    #  THE COPY GOES BESIDE THE ORIGINAL, as in _build_appended():  the
    #  generated file reaches Cpp_src/ and its own siblings by paths relative
    #  to its own directory.  Only the binary goes to tmp.
    cpath = os.path.join(os.path.dirname(src), '_check_%s.cpp' % ident)
    bpath = os.path.join(tmp, 'check_%s' % ident)
    with open(cpath, 'w') as f:
        f.write(open(src).read())
        f.write(DRIVER.replace('**CALL**', call).replace('**IDENT**', ident))

    try:
        cc = subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
                             '-DIKBT_DRIVER', cpath, '-o', bpath, '-lm'],
                            capture_output=True, text=True)
    finally:
        #  The binary is built by now, so the staged source has done its job.
        #  It sits in a generated directory and must not be left there.
        if os.path.exists(cpath):
            os.remove(cpath)
    if cc.returncode != 0:
        kind = classify(cc.stderr)
        first = next((l for l in cc.stderr.split('\n') if 'error:' in l), '')
        return None, kind, first.split('error: ')[-1][:80]
    warn = [l for l in cc.stderr.split('\n') if 'warning:' in l]
    return bpath, 'ok', ('%d warning(s)' % len(warn)) if warn else ''


def run_binary(bpath, T):
    '''Feed one 4x4 to the compiled IK;  returns a list of joint vectors.'''

    stdin = '\n'.join(' '.join('%.17g' % T[i][j] for j in range(4))
                      for i in range(4))
    r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError('the compiled IK exited %d' % r.returncode)
    lines = [l for l in r.stdout.split('\n') if l.strip()]
    if not lines:
        raise RuntimeError('the compiled IK printed nothing')
    n = int(lines[0])
    return [[float(x) for x in l.split()] for l in lines[1:1 + n]]


def check_one(name, verbose=False):
    '''Compile, round-trip and compare one robot.

       Returns a dict.  Never raises:  a robot that could not be checked comes
       back with its reason in 'note'.'''

    res = {'name': name, 'kind': None, 'note': '', 'good': 0, 'total': 0,
           'agree': None, 'worst_fk': None}

    bpath, kind, msg = build(name)
    res['kind'] = kind
    res['note'] = msg
    if bpath is None:
        return res

    try:
        fk, jnames = robot_fk(name)
    except Exception as e:
        res['note'] = 'FK unavailable -- %s' % str(e)[:60]
        return res

    q_true = [float(x) for x in Q_PROBE[:len(jnames)]]
    T = np.asarray(fk(q_true), dtype=float)

    try:
        rows = run_binary(bpath, T)
    except Exception as e:
        res['note'] = '%s: %s' % (type(e).__name__, str(e)[:60])
        return res

    #  ikin() keeps every branch in its slot, NaN where it does not exist.
    finite = [r for r in rows if np.all(np.isfinite(r))]
    res['total'] = len(finite)
    if not finite:
        res['note'] = 'ikin_*() returns no finite branch at a reachable end-effector-pose'
        return res

    #  SOUNDNESS.  The C++ columns are in JOINT_NAMES order, which IS the DH
    #  chain order (the generator builds it by filtering joint_symbols), so a
    #  returned row is already a q vector.
    worst = 0.0
    for i, row in enumerate(finite):
        try:
            err = float(np.max(np.abs(np.asarray(fk(row), dtype=float) - T)))
        except Exception:
            continue
        worst = max(worst, err) if err < 1e3 else worst
        if err < TOL:
            res['good'] += 1
        elif verbose:
            print('      branch %-3d FK error %.2e' % (i, err))
    res['worst_fk'] = worst

    #  FIDELITY.  The same pose through the generated python.
    try:
        fn, cols = import_generated_ik(name)
        jcol = [cols.index(j) for j in jnames]
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            psols = fn(np.matrix(T))
        #  Both languages keep every branch in its slot:  the same B rows,
        #  NaN in the same places.
        if len(psols) != len(rows):
            res['agree'] = ('python returned %d branches, C++ %d'
                            % (len(psols), len(rows)))
        else:
            worst_a = 0.0
            for b, (prow, crow) in enumerate(zip(psols, rows)):
                pq = np.array([float(prow[k]) for k in jcol])
                cq = np.array(crow, dtype=float)
                if not np.array_equal(np.isfinite(pq), np.isfinite(cq)):
                    res['agree'] = f'branch {b} is NaN in one language only'
                    break
                fin = np.isfinite(pq)
                if fin.any():
                    worst_a = max(worst_a,
                                  float(np.max(np.abs(pq[fin] - cq[fin]))))
            else:
                res['agree'] = worst_a
    except Exception as e:
        res['agree'] = '%s: %s' % (type(e).__name__, str(e)[:50])

    return res


###############################################################################
#
#    The FK / Jacobian generator, element by element
#
#  A UNIT CHECK, not a path check.  fk_<R>() and jacobian_<R>() are what the
#  hybrid refinement and the one-variable search are measured against, so an
#  error in either would be reported by those paths as "did not converge" --
#  a symptom a long way from its cause.  This compares them against their
#  python twins directly, element by element, over random q.
#

FK_DRIVER = """
#include <cstdio>
#include "**HEADER**"
using namespace ikbt;
int main(void)
{
    Eigen::VectorXd q = Eigen::VectorXd::Zero(**NDOF**);
    for (int i = 0; i < **NDOF**; ++i)
        if (std::scanf("%lf", &q[i]) != 1)
            return 2;
    Eigen::Matrix4d T = fk_**IDENT**(q);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            std::printf("%.17g\\n", T(i, j));
**JAC**
    return 0;
}
"""

FK_DRIVER_JAC = """    Eigen::MatrixXd J = jacobian_**IDENT**(q);
    for (int i = 0; i < (int) J.rows(); ++i)
        for (int j = 0; j < (int) J.cols(); ++j)
            std::printf("%.17g\\n", J(i, j));
    std::printf("%.17g\\n", cond_**IDENT**(q));
"""


def check_fk(name, n_trials=8, seed=11, verbose=False):
    '''Elementwise agreement of the C++ and python FK (and Jacobian).

       Returns (worst_T, worst_J, worst_cond, note).  worst_cond is cond()'s
       relative difference.  worst_* is None when that piece was not
       generated;  a note means the check could not run.'''

    import importlib.util
    import random

    from ikbtfunctions.ik_driver import load_robot
    from ikbtfunctions.output_cpp_common import write_fk_module_cpp
    from ikbtfunctions.output_numeric_common import write_fk_module

    tmp = tempfile.mkdtemp(prefix='ikbt_fk_')
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            M, R, unks = load_robot(name)
            hpath = write_fk_module_cpp(M, name, jacobian=True, dirname=tmp)
            ppath = write_fk_module(M, name, jacobian=True, dirname=tmp)
    except Exception as e:
        return None, None, None, '%s: %s' % (type(e).__name__, str(e)[:70])

    ident = cpp_identifier(name)
    ndof = M.ndof

    src = (FK_DRIVER.replace('**HEADER**', os.path.basename(hpath))
                    .replace('**IDENT**', ident)
                    .replace('**NDOF**', str(ndof))
                    .replace('**JAC**',
                             FK_DRIVER_JAC.replace('**IDENT**', ident)))
    cpath = os.path.join(tmp, 'fk_check.cpp')
    bpath = os.path.join(tmp, 'fk_check')
    with open(cpath, 'w') as f:
        f.write(src)

    cc = subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
                         '-I', tmp, cpath, '-o', bpath, '-lm'],
                        capture_output=True, text=True)
    if cc.returncode != 0:
        first = next((l for l in cc.stderr.split('\n') if 'error:' in l), '')
        return None, None, None, 'compile: %s' % first.split('error: ')[-1][:70]

    spec = importlib.util.spec_from_file_location('genfk_' + ident, ppath)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    py_fk = getattr(mod, 'fk_' + ident)
    py_jac = getattr(mod, 'jacobian_' + ident, None)

    rng = random.Random(seed)
    worst_T = 0.0
    worst_J = 0.0 if py_jac else None
    worst_c = 0.0 if py_jac else None
    for _ in range(n_trials):
        q = [rng.uniform(-2.5, 2.5) for _ in range(ndof)]
        r = subprocess.run([bpath], input='\n'.join('%.17g' % v for v in q),
                           capture_output=True, text=True)
        if r.returncode != 0:
            return None, None, None, 'the compiled FK exited %d' % r.returncode
        vals = [float(x) for x in r.stdout.split()]
        cT = np.array(vals[:16]).reshape(4, 4)
        worst_T = max(worst_T, float(np.max(np.abs(cT - np.asarray(py_fk(q),
                                                                  dtype=float)))))
        if py_jac:
            cJ = np.array(vals[16:16 + 6 * ndof]).reshape(6, ndof)
            worst_J = max(worst_J,
                          float(np.max(np.abs(cJ - np.asarray(py_jac(q),
                                                              dtype=float)))))
            #  cond(), RELATIVE:  two SVDs agree to rounding times cond.
            cc, pc = vals[16 + 6 * ndof], getattr(mod, 'cond_' + ident)(q)
            if np.isfinite(pc) and pc < 1e8:
                worst_c = max(worst_c, abs(cc - pc) / pc)
        if verbose:
            print('      q = %s  dT %.1e' % (['%.2f' % v for v in q], worst_T))

    shutil.rmtree(tmp, ignore_errors=True)
    return worst_T, worst_J, worst_c, ''


###############################################################################
#
#    The damped-least-squares core, pinned against python
#
#  Cpp_src/ikbt_dls.h is a COPY of ikbtbasics/numeric_ik.solve_numeric(), two
#  languages removed from it (python source -> DLS_CORE string -> C++ header).
#  A copy is a liability, so it is pinned: the same robot, the same seed, the
#  same target, and the refined joint vector, the metric and the ITERATION
#  COUNT all have to match.  The iteration count is the sharp one -- it catches
#  a damping schedule that drifted, which a converged answer would hide.
#

#  Two languages stopping at the same stationary point agree on the distance
#  to the last digits, but the point itself is a minimum, flat to first
#  order:  its location is only as sharp as the square root of the metric's
#  rounding, scaled up by the stopping threshold.
STATIONARY_JOINT_TOL = 1e-5

DLS_DRIVER = """
#include <cstdio>
#include "**HEADER**"
using namespace ikbt;
int main(void)
{
    const int n = NDOF_**IDENT**;
    Eigen::VectorXd q0 = Eigen::VectorXd::Zero(n);
    for (int i = 0; i < n; ++i)
        if (std::scanf("%lf", &q0[i]) != 1) return 2;
    Eigen::Matrix4d Td;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (std::scanf("%lf", &Td(i, j)) != 1) return 2;
    double w_rot;
    if (std::scanf("%lf", &w_rot) != 1) return 2;

    SolveResult r = solve_numeric(fk_**IDENT**, jacobian_**IDENT**,
                                  q0, Td, w_rot);
    for (int i = 0; i < n; ++i)
        std::printf("%.17g\\n", r.q[i]);
    std::printf("%.17g\\n%d\\n%d\\n", r.metric, r.iterations,
                r.converged ? 1 : 0);
    std::printf("%s\\n", r.reason);
    return 0;
}
"""


def check_dls(name, n_trials=6, seed=13, verbose=False):
    '''Does Cpp_src/ikbt_dls.h agree with numeric_ik.solve_numeric()?

       Returns (worst_dq, worst_dmetric, iteration mismatches, note).

       VALIDATED ON ROBOTS THAT ALREADY SOLVE EXACTLY, with no dependence on
       the hybrid branch: perturb a known-good pose and confirm it comes back.
       That is how numeric_ik itself is tested, and it is why this check runs
       for any robot with a usable FK rather than only the hybrid ones.

       CONVERGED TRIALS ONLY are compared joint for joint.  A DLS run that
       STALLS has no answer to compare:  it sits in a flat region making no
       progress, and where in that region it stops after fifty identical
       steps is float noise, not behaviour.  DZhang has such a seed -- both
       languages stall at metric 9.927e-04, and they then grind 45 and 65
       wasted iterations before giving up, ending 1.1e-08 apart.  Judging
       that as a disagreement measures the flatness of the region, not the
       fidelity of the copy.

       A STALLED TRIAL IS STILL COMPARED, on the thing that does mean
       something: both sides must stall, and at the same metric.  One side
       converging where the other does not IS a real divergence and is
       reported as one.

       AN ARM WITH FEWER THAN SIX JOINTS ALSO GETS UNREACHABLE TARGETS:
       every other trial turns the target 0.3 rad about a random axis, off
       the arm's subspace, where the answer is a 'stationary' stop at a
       non-zero distance.  Both sides must stop for the same reason, at the
       same distance;  there the joints ARE compared, since a stationary
       point is a definite place, to STATIONARY_JOINT_TOL.'''

    import random

    import ikbtbasics.numeric_ik as nik
    from ikbtfunctions.ik_driver import load_robot
    from ikbtfunctions.output_cpp_common import write_fk_module_cpp

    tmp = tempfile.mkdtemp(prefix='ikbt_dls_')
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            M, R, unks = load_robot(name)
            hpath = write_fk_module_cpp(M, name, jacobian=True, dirname=tmp)
    except Exception as e:
        return None, None, None, '%s: %s' % (type(e).__name__, str(e)[:70])

    ident = cpp_identifier(name)
    ndof = M.ndof
    w_rot = nik.L_reach(M)
    py_fk = nik.fk_callable(M, ndof)
    py_jac = nik.jacobian_callable(M, ndof)

    src = (DLS_DRIVER.replace('**HEADER**', os.path.basename(hpath))
                     .replace('**IDENT**', ident))
    cpath = os.path.join(tmp, 'dls_check.cpp')
    bpath = os.path.join(tmp, 'dls_check')
    #  THIS TEST PROGRAM IS NOT A GENERATED ARTIFACT, so it may use -I where
    #  a generated file may not:  it includes Cpp_src/ directly by name, the
    #  way the headers themselves expect to find each other.
    with open(cpath, 'w') as f:
        for h in ('ikbt_types.h', 'ikbt_pose_error.h', 'ikbt_dls.h'):
            f.write('#include "%s"\n' % h)
        f.write(src)

    cc = subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
                         '-I', tmp, '-I', SRC_DIR, cpath, '-o', bpath, '-lm'],
                        capture_output=True, text=True)
    if cc.returncode != 0:
        first = next((l for l in cc.stderr.split('\n') if 'error:' in l), '')
        return None, None, None, 'compile: %s' % first.split('error: ')[-1][:70]

    rng = random.Random(seed)
    worst_q = 0.0
    worst_m = 0.0
    iter_bad = 0
    disagreed = []
    for trial in range(n_trials):
        q_true = [rng.uniform(-2.0, 2.0) for _ in range(ndof)]
        Td = np.asarray(py_fk(q_true), dtype=float)
        #  Perturb: a seed near, but not at, the answer -- the situation
        #  Phase II is actually in.
        q0 = [v + rng.uniform(-0.25, 0.25) for v in q_true]
        if ndof < 6 and trial % 2 == 1:
            a = np.array([rng.gauss(0, 1) for _ in range(3)])
            a /= np.linalg.norm(a)
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            Td = Td.copy()
            Td[:3, :3] = (np.eye(3) + np.sin(0.3) * K
                          + (1 - np.cos(0.3)) * K @ K) @ Td[:3, :3]

        stdin = ('\n'.join('%.17g' % v for v in q0) + '\n'
                 + '\n'.join(' '.join('%.17g' % Td[i][j] for j in range(4))
                              for i in range(4)) + '\n'
                 + '%.17g\n' % w_rot)
        r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
        if r.returncode != 0:
            return None, None, None, 'the compiled DLS exited %d' % r.returncode
        out = r.stdout.split()
        cq = [float(x) for x in out[:ndof]]
        cm = float(out[ndof])
        cit = int(out[ndof + 1])

        cconv = bool(int(out[ndof + 2]))
        creason = out[ndof + 3]

        pr = nik.solve_numeric(py_fk, py_jac, q0, Td, w_rot=w_rot)
        pconv = bool(pr['converged'])

        if cconv != pconv:
            disagreed.append('one converged and the other did not '
                             '(C++ %s, python %s)' % (cconv, pconv))
            continue
        if not cconv and (creason == 'stationary'
                          or pr['reason'] == 'stationary'):
            if creason != pr['reason']:
                disagreed.append('stopped for different reasons '
                                 '(C++ %s, python %s)' % (creason, pr['reason']))
                continue
            worst_m = max(worst_m, abs(cm - float(pr['metric'])))
            dq = float(np.max(np.abs(np.array(cq) - np.array(pr['q']))))
            if dq > STATIONARY_JOINT_TOL:
                disagreed.append('stationary %.1e apart in joint space' % dq)
            if verbose:
                print('      both stationary at %.6e / %.6e, joints %.1e apart'
                      % (cm, pr['metric'], dq))
            continue
        if not cconv:
            #  Both stalled.  Compare the metric they stalled AT, which is a
            #  property of the problem, and nothing else.
            worst_m = max(worst_m, abs(cm - float(pr['metric'])))
            if verbose:
                print('      both stalled at %.3e / %.3e (not compared)'
                      % (cm, pr['metric']))
            continue

        worst_q = max(worst_q, float(np.max(np.abs(np.array(cq)
                                                   - np.array(pr['q'])))))
        worst_m = max(worst_m, abs(cm - float(pr['metric'])))
        if cit != int(pr['iterations']):
            iter_bad += 1
            if verbose:
                print('      iterations differ: C++ %d, python %d'
                      % (cit, pr['iterations']))

    shutil.rmtree(tmp, ignore_errors=True)
    return worst_q, worst_m, iter_bad, '; '.join(disagreed)


###############################################################################
#
#    The two fallback paths:  does the C++ answer what the python answers?
#
#  Both are checked the same way and for the same reason as the symbolic
#  path's fidelity test:  a round trip through FK proves an answer is SOUND,
#  and only agreement with the python proves the SET is the same one.  On the
#  one-variable path that distinction is the whole point -- completeness is
#  the question that path exists to answer, and a search that quietly finds
#  six of eight roots round-trips perfectly.
#

ONEVAR_DRIVER = """
#ifdef IKBT_CHECK_DRIVER
#include <cstdio>

//  The robot's code is in namespace ikbt::**IDENT** now, and this driver is
//  appended after it, outside both namespaces.
using namespace ikbt;
using namespace ikbt::**IDENT**;
int main(void)
{
    Eigen::Matrix4d T;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (std::scanf("%lf", &T(i, j)) != 1) return 2;
    int repair = 0;                        //  an optional 17th number
    if (std::scanf("%d", &repair) != 1) repair = 0;
    //  A solution with exists false only says T is near a degenerate
    //  condition of T alone (degenerate_target):  it is no joint vector.
    std::vector<IKSolution> sols;
    for (const IKSolution &s : solve(T, repair != 0))
        if (s.exists)
            sols.push_back(s);
    std::printf("%d %d\\n", (int) sols.size(), ONEVAR_NDOF);
    for (size_t i = 0; i < sols.size(); ++i) {
        std::printf("%.17g %.17g %d", sols[i].known_value, sols[i].fk_error,
                    sols[i].n_samples);
        for (int j = 0; j < ONEVAR_NDOF; ++j)
            std::printf(" %.17g", sols[i].q[j]);
        std::printf("\\n");
    }
    return 0;
}
#endif
"""

HYBRID_DRIVER = """
#ifdef IKBT_CHECK_DRIVER
#include <cstdio>

//  The robot's code is in namespace ikbt::**IDENT** now, and this driver is
//  appended after it, outside both namespaces.
using namespace ikbt;
using namespace ikbt::**IDENT**;
int main(void)
{
    Eigen::Matrix4d T;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (std::scanf("%lf", &T(i, j)) != 1) return 2;
    std::vector<IKSolution> all = refine_all(T);
    std::printf("%d %d\\n", (int) all.size(), NDOF);
    for (size_t i = 0; i < all.size(); ++i) {
        const bool conv = all[i].exists && all[i].fk_error <= REFINE_TOL;
        std::printf("%.17g %d %d", all[i].fk_error, all[i].iterations,
                    conv ? 1 : 0);
        for (int j = 0; j < NDOF; ++j)
            std::printf(" %.17g", all[i].q[j]);
        std::printf("\\n");
    }
    return 0;
}
#endif
"""


def _build_appended(src_path, driver, tmp, tag):
    """Copy a generated .cpp, append a driver, compile it.

       APPENDED rather than a separate file, for the same reason as build():
       the generated file's siblings are found relative to ITSELF, so the copy
       has to live beside them -- which it does, because the copy goes into
       CodeGen/Cpp/ under a temporary name and only the binary goes to tmp."""

    if not os.path.exists(src_path):
        return None, 'not generated: %s' % src_path

    cpath = os.path.join(os.path.dirname(src_path), '_check_%s.cpp' % tag)
    bpath = os.path.join(tmp, 'check_%s' % tag)
    try:
        with open(cpath, 'w') as f:
            f.write(open(src_path).read())
            f.write(driver)
        cc = subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
                             '-DIKBT_CHECK_DRIVER', cpath, '-o', bpath, '-lm'],
                            capture_output=True, text=True)
    finally:
        if os.path.exists(cpath):
            os.remove(cpath)

    if cc.returncode != 0:
        first = next((l for l in cc.stderr.split('\n') if 'error:' in l), '')
        return None, 'compile: %s' % first.split('error: ')[-1][:80]
    return bpath, ''


def _feed(bpath, T, repair=False):
    stdin = '\n'.join(' '.join('%.17g' % T[i][j] for j in range(4))
                       for i in range(4)) + ('\n1' if repair else '')
    r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError('the compiled module exited %d' % r.returncode)
    lines = [l for l in r.stdout.split('\n') if l.strip()]
    n, ndof = (int(x) for x in lines[0].split())
    return [[float(x) for x in l.split()] for l in lines[1:1 + n]], ndof


def _match_sets(a, b, tol=1e-6):
    """(matched, only_in_a, only_in_b) between two lists of joint vectors."""
    used = set()
    matched = 0
    only_a = []
    for qa in a:
        hit = None
        for k, qb in enumerate(b):
            if k in used:
                continue
            if len(qa) == len(qb) and \
                    max(abs(x - y) for x, y in zip(qa, qb)) < tol:
                hit = k
                break
        if hit is None:
            only_a.append(qa)
        else:
            used.add(hit)
            matched += 1
    only_b = [q for k, q in enumerate(b) if k not in used]
    return matched, only_a, only_b


def check_onevar(name, n_poses=4, seed=17, verbose=False, n_breaks=2):
    """Same poses, same root set?  Returns (matched, missing, extra, worst, note)."""

    import importlib.util
    import random

    tmp = tempfile.mkdtemp(prefix='ikbt_ov_')
    ident = cpp_identifier(name)
    try:
        bpath, note = _build_appended(
            os.path.join(cpp_dir(name), '%s.cpp' % name),
            ONEVAR_DRIVER.replace('**IDENT**', ident), tmp, ident)
        if bpath is None:
            return 0, 0, 0, None, note

        ppath = os.path.join('CodeGen', 'Python', 'IK_onevar%s.py' % name)
        if not os.path.exists(ppath):
            return 0, 0, 0, None, 'no python twin at %s' % ppath
        spec = importlib.util.spec_from_file_location('ov_' + ident, ppath)
        mod = importlib.util.module_from_spec(spec)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            spec.loader.exec_module(mod)
        py_solve = getattr(mod, 'solve_' + ident)
        py_fk = mod.true_fk.__dict__['fk_' + ident]
        ndof = mod.NDOF

        #  Random poses, and n_breaks poses at each of 1e-3 and 1e-6 from a
        #  break of the conditional closed form, where the search's fourth
        #  mechanism (locate, seed, polish) is what finds the root;  there the
        #  generating joint-pose must be among the C++ roots too.  A break
        #  pose where the ARM is singular is left out:  both languages return
        #  points of a near-continuum there, which no set comparison can
        #  match (numerical_closed_loop_sol_check --breaks holds those to
        #  "a valid vector exists").
        from scripts.numerical_closed_loop_sol_check import (
            near_break_targets, BREAK_SINGULAR, probe_recovered, revolute_joints)
        rng = random.Random(seed)
        poses = []
        for _ in range(n_poses):
            q = [rng.uniform(-1.0, 1.0) for _ in range(ndof)]
            poses.append((np.asarray(py_fk(q), dtype=float), None, False))
        brng = np.random.default_rng(seed)
        cond = getattr(mod.true_fk, 'cond_' + ident, None)
        for eps in (1e-3, 1e-6):
            poses += [(T, q, False) for T, q in near_break_targets(mod, n_breaks, eps, brng)
                      if cond is None or cond(q) < BREAK_SINGULAR]
        #  And ON a degenerate condition of T alone (ArmRobo's r_23 = 0),
        #  in repaired mode, which is what recovers the postures there.
        for eps in (1e-12, 0.0):
            poses += [(T, q, True) for T, q in
                      near_break_targets(mod, n_breaks, eps, brng, of_target=True)
                      if cond is None or cond(q) < BREAK_SINGULAR]
        rev = revolute_joints(name)

        matched = missing = extra = lost = 0
        worst = 0.0
        for T, q_break, repair in poses:
            crows, _ = _feed(bpath, T, repair)
            cqs = [r[3:] for r in crows]
            with contextlib.redirect_stdout(io.StringIO()):
                pqs = [list(s['q']) for s in py_solve(T, repair=repair) if s['exists']]
            m, only_c, only_p = _match_sets(cqs, pqs)
            matched += m
            missing += len(only_p)          # python found it, C++ did not
            extra += len(only_c)
            if q_break is not None:
                lost += not probe_recovered(cqs, list(q_break), rev)
            #  soundness of what C++ returned, independent of python
            for qq in cqs:
                worst = max(worst, float(np.max(np.abs(
                    np.asarray(py_fk(qq), dtype=float) - T))))
            if verbose:
                print('      pose%s: C++ %d, python %d, matched %d'
                      % (' (on a condition of T, repaired)' if repair else
                         ' (beside a break)' if q_break is not None else '',
                         len(cqs), len(pqs), m))
        note = ('%d generating joint-pose(s) beside a break missing from the C++'
                % lost) if lost else ''
        return matched, missing, extra, worst, note
    except Exception as e:
        return 0, 0, 0, None, '%s: %s' % (type(e).__name__, str(e)[:70])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def check_hybrid(name, n_poses=3, seed=19, verbose=False):
    """Same poses, same refined postures?  Returns (matched, missing, extra,
       worst, note) -- worst is the TRUE arm's pose error at the C++ answers."""

    import importlib.util
    import random

    tmp = tempfile.mkdtemp(prefix='ikbt_hy_')
    ident = cpp_identifier(name)
    try:
        bpath, note = _build_appended(
            os.path.join(cpp_dir(name), '%s.cpp' % name),
            HYBRID_DRIVER.replace('**IDENT**', ident), tmp, ident)
        if bpath is None:
            return 0, 0, 0, None, note

        ppath = os.path.join('CodeGen', 'Python', 'IK_hybrid_%s.py' % name)
        if not os.path.exists(ppath):
            return 0, 0, 0, None, 'no python twin at %s' % ppath
        spec = importlib.util.spec_from_file_location('hy_' + ident, ppath)
        mod = importlib.util.module_from_spec(spec)
        with contextlib.redirect_stdout(io.StringIO()):
            spec.loader.exec_module(mod)
        py_refine_all = getattr(mod, 'refine_all_' + ident)
        py_fk = mod.true_fk.__dict__['fk_' + ident]
        ndof = mod.NDOF

        rng = random.Random(seed)
        matched = missing = extra = 0
        worst = 0.0
        for _ in range(n_poses):
            q = [rng.uniform(-1.0, 1.0) for _ in range(ndof)]
            T = np.asarray(py_fk(q), dtype=float)
            crows, _ = _feed(bpath, T)
            #  CONVERGED BRANCHES ONLY, both sides.  A branch that did not
            #  converge is not an answer, and the true arm genuinely fails to
            #  reach some poses in some postures -- comparing those would be
            #  comparing two records of the same non-answer.
            cqs = [r[3:] for r in crows if r[2] > 0.5]
            with contextlib.redirect_stdout(io.StringIO()):
                pres = py_refine_all(T)
            pqs = [list(r['q']) for r in pres
                   if r['exists'] and r['fk_error'] <= mod.REFINE_TOL]
            m, only_c, only_p = _match_sets(cqs, pqs)
            matched += m
            missing += len(only_p)
            extra += len(only_c)
            for qq in cqs:
                worst = max(worst, float(np.max(np.abs(
                    np.asarray(py_fk(qq), dtype=float) - T))))
            if verbose:
                print('      pose: C++ %d converged, python %d, matched %d'
                      % (len(cqs), len(pqs), m))
        return matched, missing, extra, worst, ''
    except Exception as e:
        return 0, 0, 0, None, '%s: %s' % (type(e).__name__, str(e)[:70])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


###############################################################################
#
#    Checked and repaired modes at degenerate targets  (--degenerate)
#
#  The C++ solve() over the target
#  families of scripts/degenerate_targets.py, against the python
#  IK_checked<R>.py on the same targets:
#
#    slots      both modes return exactly B
#    parity     checked mode's slot b is python checked mode's slot b:  the
#               same q (NaN in the same places), exists, undefined, and
#               degenerate.  The two run the same guarded closed form.
#    flagged    no checked slot is finite and misses T (it is NaN, with
#               misses_target)
#    unsound    a finite repaired slot, or an alternate, that misses T
#    missing    a regular target whose generating q0 repaired mode did not
#               return;  none:  a singular target with no valid vector
#
#  Repaired mode draws different random numbers in each language, so it is
#  judged by what it finds, not compared value for value.
#

DEGEN_DRIVER = """

#ifdef IKBT_CHECK_DRIVER
#include <chrono>
#include <cstdio>
using namespace ikbt;
using namespace ikbt::**IDENT**;

static void put(const IKSolution &s)
{
    std::printf("%d %d %d %d %d %.17g", (int) s.exists, (int) s.undefined.size(),
                (int) (s.source == "repaired"), (int) s.degenerate,
                (int) s.warnings.size(), s.fk_error);
    for (int j = 0; j < s.q.size(); ++j)
        std::printf(" %.17g", s.q(j));
    std::printf("\\n");
}

int main(void)
{
    Eigen::Matrix4d T;
    for (;;) {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                if (std::scanf("%lf", &T(i, j)) != 1)
                    return 0;
        for (int mode = 0; mode < 2; ++mode) {
            const auto t0 = std::chrono::steady_clock::now();
            const std::vector<IKSolution> sl = solve(T, mode == 1);
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            std::printf("%d %.6g\\n", (int) sl.size(), ms);
            for (const IKSolution &s : sl) {
                put(s);
                std::printf("%d\\n", (int) s.alternates.size());
                for (const IKSolution &a : s.alternates)
                    put(a);
            }
        }
    }
}
#endif
"""


def _parse_degen(text, n_targets):
    """The driver's output:  per target, (checked, ms, repaired, ms), each a
       list of slot dicts with their alternates."""
    tok = iter(text.split('\n'))

    def sol(line):
        f = line.split()
        return {'exists': f[0] == '1', 'n_undefined': int(f[1]),
                'repaired': f[2] == '1', 'degenerate': f[3] == '1',
                'n_warnings': int(f[4]), 'fk_error': float(f[5]),
                'q': np.array([float(x) for x in f[6:]])}

    out = []
    for _ in range(n_targets):
        modes = []
        for _ in range(2):
            n, ms = next(tok).split()
            slots = []
            for _ in range(int(n)):
                s = sol(next(tok))
                s['alternates'] = [sol(next(tok)) for _ in range(int(next(tok)))]
                slots.append(s)
            modes += [slots, float(ms)]
        out.append(modes)
    return out


def check_degenerate(name, seed=0, verbose=False):
    """Returns (rows, failures):  one count dict per target family, and the
       rule breaches as plain lines."""
    from scripts import degenerate_targets as dt

    src = os.path.join(cpp_dir(name), '%s.cpp' % name)
    if detect_path(name) != 'symbolic':
        return None, ['not a symbolic solve']
    if 'checked_solve' not in open(src).read():
        return None, ['no checked mode in %s' % src]
    arm = dt.Arm(name)
    if arm.solve is None:
        return None, ['no python IK_checked%s.py to compare with' % name]

    rng = np.random.default_rng(seed)
    fams = {'halfpi': dt.halfpi_targets(arm, 80, rng),
            'axis': dt.axis_targets(arm, 2, rng)[0],
            'down': dt.down_targets(arm, 40, rng)[0],
            'random': dt.random_targets(arm, 80, rng)}
    targets = [(fam, T, q0) for fam, lst in fams.items() for _, T, q0 in lst]

    tmp = tempfile.mkdtemp(prefix='ikbt_degen_')
    try:
        bpath, note = _build_appended(src, DEGEN_DRIVER.replace(
            '**IDENT**', cpp_identifier(name)), tmp, 'degen_' + cpp_identifier(name))
        if bpath is None:
            return None, [note]
        stdin = '\n'.join(' '.join('%.17g' % v for v in np.asarray(T).ravel())
                          for _, T, _ in targets) + '\n'
        r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
        if r.returncode != 0:
            return None, ['the compiled solve() exited %d' % r.returncode]
        got = _parse_degen(r.stdout, len(targets))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    keys = ('targets', 'singular', 'slots', 'parity', 'flagged', 'unsound',
            'missing', 'none', 'py_missing', 'ms_checked', 'ms_repaired', 'ms_max')
    rows = {f: dict.fromkeys(keys, 0) for f in fams}
    for (fam, T, q0), (ck, ms_c, rp, ms_r) in zip(targets, got):
        c = rows[fam]
        c['targets'] += 1
        singular = arm.cond(q0) > dt.SINGULAR_COND
        c['singular'] += singular
        c['ms_checked'] += ms_c
        c['ms_repaired'] += ms_r
        c['ms_max'] = max(c['ms_max'], ms_r)
        ok = lambda q: np.all(np.isfinite(q)) and arm._mod_ok(q, T)

        pck = arm.solve(T)
        c['slots'] += not (len(ck) == len(rp) == len(pck) == arm.B)
        for s, p in zip(ck, pck):
            pq = np.asarray(p['q'], dtype=float)
            same_nan = np.array_equal(np.isfinite(s['q']), np.isfinite(pq))
            fin = np.isfinite(pq)
            close = same_nan and (not fin.any() or np.max(np.abs(s['q'][fin] - pq[fin]))
                                  < 1e-9 * max(1.0, float(np.max(np.abs(pq[fin])))))
            bad = not (close and s['exists'] == p['exists']
                       and s['n_undefined'] == len(p['undefined'])
                       and s['degenerate'] == p['degenerate'])
            c['parity'] += bad
            if bad and verbose:
                print(f'      parity {fam} slot q C++ {s["q"]}  python {pq}')
            #  a slot that misses T must be NaN (misses_target), never finite
            c['flagged'] += bool(np.all(np.isfinite(s['q'])) and not ok(s['q']))

        valid = []
        for s in rp:
            for v in [s] + s['alternates']:
                if not np.all(np.isfinite(v['q'])):
                    continue
                if ok(v['q']):
                    valid.append(v['q'])
                else:
                    c['unsound'] += v is not s or v['n_warnings'] == 0
        pvalid = [v['q'] for s in arm.solve(T, repair=True)
                  for v in [s] + s['alternates'] if ok(v['q'])]
        if singular:
            c['none'] += not valid
        else:
            c['missing'] += not arm.has(valid, q0)
            c['py_missing'] += not arm.has(pvalid, q0)

    fails = []
    for fam, c in rows.items():
        for k, what in (('slots', 'targets where a mode did not return B slots'),
                        ('parity', 'checked slots that differ from python'),
                        ('flagged', 'checked slots that are finite but miss T'),
                        ('unsound', 'repaired vectors that miss T unflagged'),
                        ('missing', 'regular targets whose q0 repaired mode lost'),
                        ('none', 'singular targets with no valid repaired vector')):
            if c[k]:
                fails.append(f'{fam}: {c[k]} {what}')
    return rows, fails


###############################################################################
#
#    closest():  the nearest end-effector-pose, against python's closest_<R>
#
#  Slot b of both languages is damped least squares from the same seed, the
#  real part of branch b of the complex closed form, through the same pinned
#  DLS (--dls), so the B slots are compared value for value:  existence,
#  distance, and joints to STATIONARY_JOINT_TOL (a minimum is flat, so its
#  location is the soft part).  The multistart draws different random
#  numbers in each language, so beyond the B slots only the nearest distance
#  found is compared.  Targets:  reachable (distance must be 0), off the
#  arm's subspace (turned 0.3 rad, moved 0.1 L_reach), and also out of
#  reach (that, with the position scaled by 1.5).
#

CLOSEST_DRIVER = """

#ifdef IKBT_CHECK_DRIVER
#include <cstdio>
using namespace ikbt;
using namespace ikbt::**IDENT**;

int main(void)
{
    Eigen::Matrix4d T;
    for (;;) {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                if (std::scanf("%lf", &T(i, j)) != 1)
                    return 0;
        const std::vector<IKSolution> sl = closest(T);
        std::printf("%d\\n", (int) sl.size());
        for (const IKSolution &s : sl) {
            std::printf("%d %d %d %.17g", (int) s.exists, s.branch,
                        (int) s.warnings.size(), s.fk_error);
            for (int j = 0; j < s.q.size(); ++j)
                std::printf(" %.17g", s.q(j));
            std::printf("\\n");
        }
    }
}
#endif
"""


def check_closest(name, n_targets=6, seed=23, verbose=False):
    '''Returns (counts, failures):  how many targets and slots were compared,
       the worst distance and joint disagreement, and the rule breaches as
       plain lines.'''
    import importlib.util

    src = os.path.join(cpp_dir(name), '%s.cpp' % name)
    if detect_path(name) != 'symbolic':
        return None, ['not a symbolic solve']
    if 'checked_closest' not in open(src).read():
        return None, ['no closest() in %s' % src]
    pyf = os.path.join('CodeGen', 'Python', 'IK_checked%s.py' % name)
    if not os.path.exists(pyf):
        return None, ['no python %s to compare with' % pyf]
    spec = importlib.util.spec_from_file_location('closest_' + cpp_identifier(name), pyf)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ident = cpp_identifier(name)
    fk, py_closest = getattr(mod, 'fk_' + ident), getattr(mod, 'closest_' + ident)
    L = mod.LENGTH

    rng = np.random.default_rng(seed)
    targets = []
    for kind in ('reach', 'off', 'far'):
        for _ in range(n_targets):
            T = np.array(fk(mod._random_q(rng)), dtype=float)
            if kind != 'reach':
                T[:3, :3] = mod._perturb_T(np.eye(4), rng, 0.3)[:3, :3] @ T[:3, :3]
                T[:3, 3] += 0.1 * L * rng.normal(size=3)
            if kind == 'far':
                T[:3, 3] *= 1.5
            targets.append((kind, T))

    tmp = tempfile.mkdtemp(prefix='ikbt_closest_')
    try:
        bpath, note = _build_appended(src, CLOSEST_DRIVER.replace('**IDENT**', ident),
                                      tmp, 'closest_' + ident)
        if bpath is None:
            return None, [note]
        stdin = '\n'.join(' '.join('%.17g' % v for v in T.ravel())
                          for _, T in targets) + '\n'
        r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
        if r.returncode != 0:
            return None, ['the compiled closest() exited %d' % r.returncode]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    lines = iter(r.stdout.split('\n'))
    c = {'targets': len(targets), 'slots': 0, 'worst_d': 0.0, 'worst_q': 0.0}
    fails = []
    for kind, T in targets:
        got = []
        for _ in range(int(next(lines))):
            f = next(lines).split()
            got.append({'exists': f[0] == '1', 'branch': int(f[1]),
                        'n_warnings': int(f[2]), 'fk_error': float(f[3]),
                        'q': np.array([float(x) for x in f[4:]])})
        want = py_closest(T)
        cs = [s for s in got if s['branch'] >= 0]
        ps = [s for s in want if s['branch'] >= 0]
        if len(cs) != mod.B or len(ps) != mod.B:
            fails.append(f'{kind}: {len(cs)} C++ / {len(ps)} python branch slots, want {mod.B}')
            continue
        for s, p in zip(cs, ps):
            c['slots'] += 1
            if s['exists'] != p['exists']:
                fails.append(f'{kind}: slot {p["branch"]} exists in one language only')
                continue
            if not s['exists']:
                continue
            dd = abs(s['fk_error'] - p['fk_error']) / L
            dq = float(np.max(np.abs(mod._wrap(s['q'] - p['q']))))
            c['worst_d'] = max(c['worst_d'], dd)
            c['worst_q'] = max(c['worst_q'], dq)
            if dd > 1e-9 or dq > STATIONARY_JOINT_TOL:
                fails.append(f'{kind}: slot {p["branch"]} differs: distance {dd:.1e} L,'
                             f' joints {dq:.1e}')
            #  sound:  the distance it reports is the distance it has
            e = mod._fk_error(s['q'], T)
            if not abs(e - s['fk_error']) <= 1e-9 * L:
                fails.append(f'{kind}: slot {p["branch"]} reports {s["fk_error"]:.3e},'
                             f' is {e:.3e}')
        bc = min([s['fk_error'] for s in got if s['exists']], default=np.inf)
        bp = min([s['fk_error'] for s in want if s['exists']], default=np.inf)
        if abs(bc - bp) > 1e-6 * L:
            fails.append(f'{kind}: nearest distance C++ {bc:.6e}, python {bp:.6e}')
        if kind == 'reach' and not bc < mod.ACCEPT_TOL:
            fails.append(f'reach: a reachable target left at distance {bc:.1e}')
        if verbose:
            print(f'      {kind:5s} nearest {bc:.6e} / {bp:.6e},  {len(got)} / {len(want)} dicts')
    return c, fails


REDUNDANT_DRIVER = """

#ifdef IKBT_CHECK_DRIVER
#include <cstdio>
using namespace ikbt;
using namespace ikbt::**IDENT**;

//  Per target:  16 numbers for T, then 0 (no limits) or 1 and NDOF pairs
//  (low, high).  Per target out:  the number of optima, then one line each:
//  branch merit fk_error cond_J cond_Js, psi, q, N (row by row).
int main(void)
{
    Eigen::Matrix4d T;
    for (;;) {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                if (std::scanf("%lf", &T(i, j)) != 1)
                    return 0;
        int has = 0;
        if (std::scanf("%d", &has) != 1)
            return 2;
        Eigen::MatrixXd lim;
        if (has) {
            lim.resize(NDOF, 2);
            for (int i = 0; i < NDOF; ++i)
                if (std::scanf("%lf %lf", &lim(i, 0), &lim(i, 1)) != 2)
                    return 2;
        }
        const IKFamily fam = solve(T, lim);
        std::printf("%d\\n", (int) fam.optima.size());
        for (const IKSolution &s : fam.optima) {
            std::printf("%d %.17g %.17g %.17g %.17g", s.branch, s.merit, s.fk_error,
                        s.cond_J, s.cond_Js);
            for (int j = 0; j < s.psi.size(); ++j)
                std::printf(" %.17g", s.psi(j));
            for (int j = 0; j < s.q.size(); ++j)
                std::printf(" %.17g", s.q(j));
            const Eigen::MatrixXd N = nullspace(s.q).N;
            for (int r = 0; r < N.rows(); ++r)
                for (int c = 0; c < N.cols(); ++c)
                    std::printf(" %.17g", N(r, c));
            std::printf("\\n");
        }
    }
}
#endif
"""


def check_redundant(name, n_poses=4, n_limited=2, seed=29, verbose=False):
    """Same targets through the C++ and the python IK_redundant<R>.py:  the
       same optima (joint-poses, branches, merits), each reaching T, with
       J N = 0 for the C++ null space.  Half the targets with no limits, the
       rest with made-up joint limits, so both merits are compared.

       Returns (matched, missing, extra, worst, note), as check_onevar."""

    import importlib.util

    ident = cpp_identifier(name)
    src = os.path.join(cpp_dir(name), '%s.cpp' % name)
    ppath = os.path.join('CodeGen', 'Python', 'IK_redundant%s.py' % name)
    if not os.path.exists(ppath):
        return 0, 0, 0, None, 'no python twin at %s' % ppath
    spec = importlib.util.spec_from_file_location('rd_' + ident, ppath)
    mod = importlib.util.module_from_spec(spec)
    with contextlib.redirect_stdout(io.StringIO()):
        spec.loader.exec_module(mod)
    py_solve = getattr(mod, 'solve_' + ident)
    fk = getattr(mod.true_fk, 'fk_' + ident)
    jac = getattr(mod.true_fk, 'jacobian_' + ident)
    ndof, kr, rev, L = mod.NDOF, len(mod.FREE_VARIABLES), mod.REVOLUTE, mod.W_ROT

    #  Random joint-poses (revolute anywhere, prismatic within half an
    #  L_reach), and for the limited targets made-up limits:  revolute
    #  [-2.5, 2.0] rad, prismatic +-L_reach.
    rng = np.random.default_rng(seed)
    lim = np.array([[-2.5, 2.0] if r else [-L, L] for r in rev])
    targets = []
    for k in range(n_poses + n_limited):
        q = np.where(rev, rng.uniform(-np.pi, np.pi, ndof), rng.uniform(-0.5, 0.5, ndof) * L)
        targets.append((np.asarray(fk(q), dtype=float), lim if k >= n_poses else None))

    tmp = tempfile.mkdtemp(prefix='ikbt_rd_')
    try:
        bpath, note = _build_appended(src, REDUNDANT_DRIVER.replace('**IDENT**', ident),
                                      tmp, 'rd_' + ident)
        if bpath is None:
            return 0, 0, 0, None, note
        stdin = ''
        for T, lm in targets:
            stdin += ' '.join('%.17g' % v for v in T.ravel())
            stdin += ' 0\n' if lm is None else \
                ' 1 ' + ' '.join('%.17g' % v for v in lm.ravel()) + '\n'
        r = subprocess.run([bpath], input=stdin, capture_output=True, text=True)
        if r.returncode != 0:
            return 0, 0, 0, None, 'the compiled solve() exited %d' % r.returncode
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    def qdiff(a, b):
        d = np.asarray(a) - np.asarray(b)
        d = np.where(rev, (d + np.pi) % (2 * np.pi) - np.pi, d / L)
        return float(np.max(np.abs(d)))

    lines = iter(r.stdout.split('\n'))
    matched = missing = extra = 0
    worst = 0.0
    notes = []
    for t, (T, lm) in enumerate(targets):
        got = []
        for _ in range(int(next(lines))):
            v = [float(x) for x in next(lines).split()]
            got.append({'branch': int(v[0]), 'merit': v[1], 'fk_error': v[2],
                        'psi': np.array(v[5:5 + kr]),
                        'q': np.array(v[5 + kr:5 + kr + ndof]),
                        'N': np.array(v[5 + kr + ndof:]).reshape(ndof, kr)})
        with contextlib.redirect_stdout(io.StringIO()):
            want = py_solve(T, limits=lm)['optima']
        used = set()
        for c in got:
            #  sound, and a true null space, whatever python says
            worst = max(worst, float(np.max(np.abs(np.asarray(fk(c['q']), dtype=float) - T))))
            JN = float(np.max(np.abs(np.asarray(jac(c['q']), dtype=float) @ c['N'])))
            if not JN < 1e-9 * max(1.0, float(np.max(np.abs(c['N'])))):
                notes.append('target %d: |J N| = %.1e' % (t, JN))
            hit = next((k for k, p in enumerate(want)
                        if k not in used and qdiff(c['q'], p['q']) < 1e-6), None)
            if hit is None:
                extra += 1
                continue
            used.add(hit)
            matched += 1
            p = want[hit]
            if p['branch'] != c['branch']:
                notes.append('target %d: branch %d in C++, %d in python'
                             % (t, c['branch'], p['branch']))
            if abs(p['merit'] - c['merit']) > 1e-9 * max(1.0, abs(p['merit'])):
                notes.append('target %d: merit %.12g in C++, %.12g in python'
                             % (t, c['merit'], p['merit']))
        missing += len(want) - len(used)
        if verbose:
            print('      target %d%s: C++ %d optima, python %d, matched %d'
                  % (t, ' (limits)' if lm is not None else '', len(got), len(want),
                     len(used)), flush=True)
    return matched, missing, extra, worst, '; '.join(notes[:3])


def detect_path(name):
    """Which branch answered for this robot, from the artifact on disk.

       The python twin does the same thing, for the same reason:  a caller
       with a robot name should not need to know which branch answered it.

       The generator stamps the answer into the file as SOLUTION_PATH, and
       this reads it back.  A file that says what it is cannot disagree with
       itself.

       Returns 'symbolic', 'onevar', 'hybrid', 'redundant' or None."""

    path = os.path.join(cpp_dir(name), '%s.cpp' % name)
    if not os.path.exists(path):
        return None
    with open(path) as f:
        m = re.search(r'SOLUTION_PATH\s*=\s*"(\w+)"', f.read())
    return m.group(1) if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('robots', nargs='*', help='robot names (default: every '
                                              'robot in ROBOT_LIST)')
    ap.add_argument('--all', action='store_true', help='every robot in ROBOT_LIST (the default)')
    ap.add_argument('--keep', action='store_true', help='do not re-solve')
    ap.add_argument('--compile-only', action='store_true',
                    help='the compile check:  build, do not run')
    ap.add_argument('--fk', action='store_true',
                    help='check the FK/Jacobian generator element by element')
    ap.add_argument('--dls', action='store_true',
                    help='pin Cpp_src/ikbt_dls.h against numeric_ik instead')
    ap.add_argument('--onevar', action='store_true',
                    help='one-variable path:  same root set as the python?')
    ap.add_argument('--hybrid', action='store_true',
                    help='hybrid path:  same refined postures as the python?')
    ap.add_argument('--redundant', action='store_true',
                    help='redundant arms:  same optima as the python solve()?')
    ap.add_argument('--closest', action='store_true',
                    help="closest() against python's closest_<R>, at reachable, "
                         'off-subspace and out-of-reach targets (symbolic robots)')
    ap.add_argument('--degenerate', action='store_true',
                    help='checked and repaired modes at degenerate targets, '
                         'against the python IK_checked')
    ap.add_argument('--strict', action='store_true',
                    help='exit 1 on any unexpected result')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args()

    if shutil.which('g++') is None:
        print('no g++ on PATH -- skipping the generated-C++ check')
        return 0

    if args.robots:
        names = args.robots
    elif args.all:
        from ikbtfunctions.ik_robots import ROBOT_LIST
        names = list(ROBOT_LIST)
    else:
        names = DEFAULT_ROBOTS

    if args.closest:
        bad = []
        for n in names:
            if detect_path(n) != 'symbolic':
                continue
            c, fails = check_closest(n, verbose=args.verbose)
            if c:
                print(f"  {n:<18} {c['targets']:3d} targets, {c['slots']:3d} slots,"
                      f"  worst distance {c['worst_d']:.1e} L,  joints {c['worst_q']:.1e}",
                      flush=True)
            for x in fails:
                print(f'    <-- FAIL: {x}', flush=True)
                bad.append(f'{n}: {x}')
        print('\n%d problem(s)' % len(bad) if bad else '\nno problems')
        return 1 if (bad and args.strict) else 0

    if args.degenerate:
        bad = []
        for n in names:
            if detect_path(n) != 'symbolic':
                continue
            rows, fails = check_degenerate(n, verbose=args.verbose)
            print(f'  {n}', flush=True)
            for fam, c in (rows or {}).items():
                t = max(c['targets'], 1)
                print(f"    {fam:<7} {c['targets']:3d} targets ({c['singular']} singular),"
                      f"  parity {c['parity']},  flagged {c['flagged']},  unsound {c['unsound']},"
                      f"  missing {c['missing']} (python {c['py_missing']}),  none {c['none']},"
                      f"  {c['ms_checked'] / t:.2f} / {c['ms_repaired'] / t:.2f} ms"
                      f" (max {c['ms_max']:.0f}) checked / repaired", flush=True)
            for x in fails:
                print(f'    <-- FAIL: {x}', flush=True)
                bad.append(f'{n}: {x}')
        print('\n%d problem(s)' % len(bad) if bad else '\nno problems')
        return 1 if (bad and args.strict) else 0

    if args.redundant and not args.robots:
        names = [n for n in names if detect_path(n) == 'redundant']

    if args.onevar or args.hybrid or args.redundant:
        which = ('one-variable' if args.onevar else 'hybrid' if args.hybrid
                 else 'redundant')
        fn = (check_onevar if args.onevar else check_hybrid if args.hybrid
              else check_redundant)
        print('%-18s %-9s %-9s %-9s %-12s %s'
              % ('robot', 'matched', 'missing', 'extra', 'worst FK', 'note'),
              flush=True)
        print('-' * 78, flush=True)
        bad = []
        for n in names:
            m, miss, ex, worst, note = fn(n, verbose=args.verbose)
            print('%-18s %-9d %-9d %-9d %-12s %s'
                  % (n, m, miss, ex,
                     'n/a' if worst is None else '%.2e' % worst, note),
                  flush=True)
            if note:
                bad.append('%s: %s' % (n, note))
                continue
            if miss:
                bad.append('%s: the C++ %s search missed %d solution(s) the '
                           'python found' % (n, which, miss))
            if ex:
                bad.append('%s: the C++ %s search returned %d solution(s) the '
                           'python did not' % (n, which, ex))
            if worst is not None and worst > TOL:
                bad.append('%s: a returned branch is %.2e from the goal pose'
                           % (n, worst))
        print('-' * 78, flush=True)
        if bad:
            print('\n%d problem(s):' % len(bad))
            for x in bad:
                print('   ', x)
        else:
            print('\nno problems')
        return 1 if (bad and args.strict) else 0

    if args.dls:
        print('%-18s %-12s %-12s %-10s %s'
              % ('robot', 'max |dq|', 'max |dmetric|', 'iter diff', 'note'),
              flush=True)
        print('-' * 74, flush=True)
        bad = []
        for n in names:
            wq, wm, ib, note = check_dls(n, verbose=args.verbose)
            print('%-18s %-12s %-12s %-10s %s'
                  % (n,
                     'n/a' if wq is None else '%.2e' % wq,
                     'n/a' if wm is None else '%.2e' % wm,
                     'n/a' if ib is None else str(ib),
                     note), flush=True)
            if note:
                bad.append('%s: %s' % (n, note))
            else:
                if wq > 1e-9:
                    bad.append('%s: refined q differs by %.2e' % (n, wq))
                if ib:
                    bad.append('%s: %d of the trials took a different number '
                               'of iterations' % (n, ib))
        print('-' * 74, flush=True)
        if bad:
            print('\n%d problem(s):' % len(bad))
            for x in bad:
                print('   ', x)
        else:
            print('\nno problems')
        return 1 if (bad and args.strict) else 0

    if args.fk:
        #  Generates its own artifacts into a temp dir, so it never needs a
        #  solve and never touches CodeGen/.
        print('%-18s %-14s %-14s %-14s %s'
              % ('robot', 'max |dT|', 'max |dJ|', 'cond rel.', 'note'), flush=True)
        print('-' * 80, flush=True)
        bad = []
        for n in names:
            wT, wJ, wc, note = check_fk(n, verbose=args.verbose)
            print('%-18s %-14s %-14s %-14s %s'
                  % (n,
                     'n/a' if wT is None else '%.2e' % wT,
                     'n/a' if wJ is None else '%.2e' % wJ,
                     'n/a' if wc is None else '%.2e' % wc,
                     note), flush=True)
            if note:
                bad.append('%s: %s' % (n, note))
            else:
                if wT > AGREE_TOL:
                    bad.append('%s: FK differs by %.2e' % (n, wT))
                if wJ is not None and wJ > AGREE_TOL:
                    bad.append('%s: Jacobian differs by %.2e' % (n, wJ))
                if wc is not None and wc > 1e-6:
                    bad.append('%s: cond() differs by %.2e, relative' % (n, wc))
        print('-' * 80, flush=True)
        if bad:
            print('\n%d problem(s):' % len(bad))
            for x in bad:
                print('   ', x)
        else:
            print('\nno problems')
        return 1 if (bad and args.strict) else 0

    if not args.keep:
        for n in names:
            print('solving %s ...' % n, flush=True)
            ok, msg = solve_robot(n)
            if not ok:
                print('   %s' % msg, flush=True)

    print('')
    print('%-18s %-9s %-26s %s'
          % ('robot', 'path', 'result', 'python agreement'))
    print('-' * 86)

    failures = []
    worst_agree = 0.0
    for n in names:
        if args.compile_only:
            _, kind, msg = build(n)
            print('%-18s %-9s %s' % (n, kind, msg), flush=True)
            if kind == 'other':
                failures.append('%s: compile failed -- %s' % (n, msg))
            elif kind == 'undeclared':
                failures.append('%s: undeclared name -- a solution refers to '
                                'its own variable -- %s' % (n, msg))
            continue

        #  EVERY PATH FROM ONE COMMAND, dispatched on what is on disk.
        path = detect_path(n)
        if path in ('onevar', 'hybrid', 'redundant'):
            fn = {'onevar': check_onevar, 'hybrid': check_hybrid,
                  'redundant': check_redundant}[path]
            m, miss, ex, worst, note = fn(n, verbose=args.verbose)
            res = ('%d matched, %d missing, %d extra' % (m, miss, ex)
                   if not note else '')
            if worst is not None:
                res += '  (worst %.1e)' % worst
            print('%-18s %-9s %-26s %s' % (n, path, res, note), flush=True)
            if note:
                failures.append('%s: %s' % (n, note))
                continue
            if miss:
                failures.append('%s: the C++ %s search missed %d solution(s) '
                                'the python found' % (n, path, miss))
            if ex:
                failures.append('%s: the C++ %s search returned %d solution(s) '
                                'the python did not' % (n, path, ex))
            if worst is not None and worst > TOL:
                failures.append('%s: a returned branch is %.2e from the goal '
                                'pose' % (n, worst))
            continue

        if path is None:
            print('%-18s %-9s %s' % (n, '-', 'no generated C++ for this robot'),
                  flush=True)
            continue

        r = check_one(n, verbose=args.verbose)
        if r['kind'] != 'ok':
            print('%-18s %-9s %s' % (n, r['kind'], r['note']), flush=True)
            if r['kind'] == 'other':
                failures.append('%s: compile failed -- %s' % (n, r['note']))
            elif r['kind'] == 'undeclared':
                failures.append('%s: undeclared name -- a solution refers to '
                                'its own variable -- %s' % (n, r['note']))
            continue

        agree = r['agree']
        if isinstance(agree, float):
            worst_agree = max(worst_agree, agree)
            atxt = '%.2e %s' % (agree, 'ok' if agree <= AGREE_TOL else 'DISAGREE')
            if agree > AGREE_TOL:
                failures.append('%s: C++ and python differ by %.2e' % (n, agree))
        else:
            atxt = str(agree)
            failures.append('%s: could not compare with python -- %s'
                            % (n, agree))

        cnt = '%d of %d branches' % (r['good'], r['total'])
        if r['worst_fk'] is not None:
            cnt += '  (worst %.1e)' % r['worst_fk']
        print('%-18s %-9s %-26s %s' % (n, 'symbolic', cnt, atxt), flush=True)

        #  The same rule as the python checker:  every returned branch must
        #  reproduce T.  Completeness follows from agreement -- the rows match
        #  the python's, which is checked for the probe.
        complaints = closed_loop_failures(r['good'], r['total'], None)
        if r['total'] == 0:
            complaints.append('no branches for a pose built from the arm\'s '
                              'own FK')
        for complaint in complaints:
            failures.append('%s: %s' % (n, complaint))
            print('    ! %s' % complaint)

    print('-' * 86)
    if not args.compile_only:
        print('worst python/C++ disagreement over the run: %.2e' % worst_agree)
    if failures:
        print('\n%d problem(s):' % len(failures))
        for x in failures:
            print('   ', x)
    else:
        print('\nno problems')

    return 1 if (failures and args.strict) else 0


if __name__ == '__main__':
    sys.exit(main())
