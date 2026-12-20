#!/usr/bin/python
#
#   robot_tests.py --  ONE test run that answers all three questions we ask of
#                      a change:  what solves, what crashed, and is the
#                      generated code correct.  It runs a TEST-ROBOT-SET:
#                      --quick (QUICK_ROBOTS, below), --full (ROBOT_LIST)
#                      or --long (LONG_ROBOTS, the arms with more than 6
#                      joints, 15 min or more each, with their own record).
#
#       python3 -m scripts.robot_tests --quick      # fast: 7 robots, a few min
#       python3 -m scripts.robot_tests --full       # all of ROBOT_LIST, codegen + IK
#       python3 -m scripts.robot_tests --full --diff
#       python3 -m scripts.robot_tests --long --diff  # n > 6 arms, own record
#       python3 -m scripts.robot_tests --robots Puma Wrist --codegen --closed-loop
#
#   Exit status is 1 when a robot broke a rule (artifacts owed, self edge, closed loop)
#   or (with --diff) when something moved, so it works as a pass/fail check in a shell
#   script.
#
#   WHAT A TEST RUN RECORDS, per robot:  status, how many unknowns were solved,
#   by which method, how many solution versions, and whether the hybrid branch
#   took over.  This is a RECORD, not a set of assertions -- "does not solve"
#   is a legitimate entry.  A child that dies, calls quit(), or hangs comes
#   back as a 'crash' or 'timeout' row with its traceback, and the test
#   run carries on.
#
#   With --closed-loop, every robot that produced artifacts is round-tripped
#   through the code IKBT just wrote:  q -> T = FK(q) -> generated IK -> FK of
#   each answer must reproduce T.  Both the symbolic and the hybrid path,
#   detected per robot.
#
#   Two things about IKBT shape this design:
#
#   ONE SUBPROCESS PER ROBOT.  Several functions end the *process* rather
#   than returning an error when something goes wrong --
#   get_variable_index() (ik_classes.py), robot_params() on an unknown name
#   (ik_robots.py) -- so in-process iteration would stop at the first robot
#   that trips one.  A solve also leaves a great deal behind (sympy caches, the
#   b3 blackboard) that the next robot would inherit.
#
#   PYTHONHASHSEED=0 IN THE CHILD.  Parts of the solver iterate over sets, so
#   the choice between equally-good solutions -- and hence unknown.solvemethod
#   -- can vary run to run under hash randomization.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import argparse
import json
import os
import subprocess
import tempfile
import sys
import time
import traceback

from ikbtfunctions.ik_robots import ROBOT_LIST, LONG_ROBOTS


#  Where the checked-in record lives.  It is fixturing, so it sits with the
#  tests rather than in the repo root.
DEFAULT_RECORD = os.path.join('tests', 'records', 'full_run.json')
DEFAULT_SUMMARY = os.path.join('tests', 'records', 'full_run.txt')
#  The long test run's record (--long):  its own, so the full test run's
#  record and its diff stay the same whether or not the slow arms were run.
LONG_RECORD = os.path.join('tests', 'records', 'long_run.json')
#  Per-robot limit for --long:  one solve of an arm with more than 6 joints
#  takes 15 min or more (Panda7:  16 min), past DEFAULT_TIMEOUT.
LONG_TIMEOUT = 4 * 3600
DEFAULT_LOGDIR = os.path.join('logs', 'robot_tests')

#  Bump when a field that diff_records() compares changes meaning, so an old
#  record is rejected loudly instead of producing a nonsense diff.
RECORD_VERSION = 2

#  A backstop against a HANG, not a performance target.  Generous, because run
#  time on the slow robots varies enough that a tight ceiling made the recorded
#  STATUS flip run to run
#  (at 900 s, Issue4 went between `partial (hybrid)` and `timeout`).
DEFAULT_TIMEOUT = 1800

#  The child hands its result back on stdout, fenced, because everything else
#  in IKBT prints freely and the solver output is thousands of lines.
FENCE_OPEN = '#### ROBOT-TESTS-JSON-BEGIN ####'
FENCE_CLOSE = '#### ROBOT-TESTS-JSON-END ####'


###############################################################################
#
#    What a finished solve owes the user, and where it lands
#

#  Eight kinds.  The three paths write different sets, and WHICH set appeared
#  is the thing worth asserting:  a path that emits some of what it owes and
#  not the rest is a half-finished path.
#
#      tex          the report                    every path
#      py           closed-form IK                symbolic path, and the
#                                                 DERIVED arm on the hybrid one
#      hybrid       the two-phase top level       hybrid path, TRUE name only
#      onevar       the 1-D search                one-variable path
#      cond         closed form given one value   one-variable path
#      checked      checked and repaired IK       symbolic path
#      fk           FK (+ Jacobian) callables     every path
#      cpp_robot    ALL of the above, in C++      every path, TRUE name only
#
#  ONE C++ KEY, WHERE PYTHON HAS SIX.  The C++ is one translation unit per
#  robot -- <Robot>.cpp, holding FK, Jacobian and whichever IK was found -- so
#  there is one artifact to owe however the robot was solved.  The python side
#  keeps a module per artifact because a python module is the unit of import.
#  A DERIVED arm owes no C++ of its own:  its sections live inside the true
#  robot's file.
#
#  A name here is an ARM, not a robot:  on the hybrid path the true robot and
#  the derived arm each own some of these, and both are checked.
def artifact_paths(name, robot=None):
    #  robot is the ROBOT THE USER ASKED ABOUT;  name is the arm the file
    #  describes.  They differ only on the hybrid path, and only the C++
    #  cares:  python files are flat in CodeGen/Python/, but the C++ is one
    #  directory per robot, and the derived arm has no C++ file of its own.
    robot = robot or name
    cppdir = os.path.join('CodeGen', 'Cpp', '%sCppCode' % robot)
    paths = {
        'tex':    os.path.join('LaTex', 'ik_solution_%s.tex' % name),
        'py':     os.path.join('CodeGen', 'Python', 'IK_equations%s.py' % name),
        'hybrid': os.path.join('CodeGen', 'Python', 'IK_hybrid_%s.py' % name),
        'onevar': os.path.join('CodeGen', 'Python', 'IK_onevar%s.py' % name),
        'redundant': os.path.join('CodeGen', 'Python', 'IK_redundant%s.py' % name),
        'cond':   os.path.join('CodeGen', 'Python', 'IK_conditional%s.py' % name),
        'fk':     os.path.join('CodeGen', 'Python', 'FK_numeric%s.py' % name),
        'checked': os.path.join('CodeGen', 'Python', 'IK_checked%s.py' % name),

        #  The C++, all of it.  Named for the ROBOT, not for this arm:  on the
        #  hybrid path the derived arm has no file of its own, it is sections
        #  inside the true robot's.  See ikbtfunctions/output_cpp_robot.py.
        'cpp_robot': os.path.join(cppdir, '%s.cpp' % robot),
    }
    #  ... and so a DERIVED arm has no cpp_robot key at all.  Left in, it
    #  would point at the true robot's file, which this same run just wrote,
    #  and the derived arm would be charged with an "unexpected" artifact.
    if name != robot:
        del paths['cpp_robot']
    return paths


NOTHING = frozenset()


def self_edges(name, graphdir='graphs'):
    '''Variables whose solution depends on THEMSELVES, from the
       `edge X X` lines of graphs/<name>_graph.txt.  A solution containing its
       own unknown is not a solution (UR5's th_2, JennyGuoSp24's th_3 until
       2026-10-15), and the report's TikZ figure leaves such an edge out, so
       nothing else would show it.  [] when there is no graph file.'''
    try:
        with open(os.path.join(graphdir, f'{name}_graph.txt')) as f:
            return [w[1] for w in (line.split() for line in f)
                    if len(w) == 3 and w[0] == 'edge' and w[1] == w[2]]
    except OSError:
        return []


def artifacts_owed(branch, complete):
    """Which artifacts a run owes, as (under the TRUE name, under the DERIVED name).

       branch    'symbolic', 'onevar', 'hybrid' or 'redundant', read from the
                 blackboard's onevar_source / hybrid_source / redundant_source
                 -- NOT inferred from what is on
                 disk, which would make this check compare the files against
                 themselves.
       complete  did the arm that was actually solved solve every unknown?

       A RULE, NOT A PER-ROBOT TABLE.  What to expect is not per-robot -- it
       follows from the path and from whether the solve finished -- so
       writing it once applies it to every robot in the test run.

       NOTHING when the solve did not complete.  symbolic_loop carries
       require_complete = True on both instances:  a closed form for SOME of the
       joints is not inverse kinematics, so the branch FAILs, the outer Sequence
       aborts, and report_gen never ticks.

       NO 'py' UNDER THE TRUE NAME ON THE HYBRID PATH.  There is no closed form
       for that robot -- that is why the path was taken -- so a file claiming to
       be one would be a simplified arm's equations shipped under the real
       robot's name.  C++ says the same thing with a FUNCTION name: inside
       <True>.cpp the derived arm's closed form is ikin_<Derived>(), and there
       is no plain ikin().  That is the one thing this method must never do,
       and it is why the sets are compared EXACTLY: an unexpected artifact is a
       failure, not just a missing one.

       THE SAME ON THE ONE-VARIABLE PATH, for a different reason.  There the
       equations ARE this robot's -- nothing was approximated -- but they hold
       only where the assumed value is right, so they ship as 'cond'
       (IK_conditional<name>), never as 'py'.  'onevar' is the search that
       makes them usable and is the entry point;  'fk' is what the search
       measures against.

       A REDUNDANT ARM likewise ships its closed form as 'cond' (it holds
       for every value of the free joints), with 'redundant', the entry point
       that chooses them.

       'fk' AND 'cpp_robot' ARE OWED ON EVERY OTHER PATH.  The report has a Forward
       Kinematics section and a Jacobian section whichever path wrote it, so
       the generated code has them on every path too.

       'cpp_robot' IS THE WHOLE C++ DELIVERABLE:  one file per robot, holding
       FK, Jacobian and whichever IK was found.  Which path produced it is in
       the file's own SOLUTION_PATH constant, which detect_path() reads."""

    if not complete:
        return NOTHING, NOTHING
    if branch == 'hybrid':
        #  The derived arm owes python only:  its C++ is inside cpp_robot.
        return (frozenset({'tex', 'hybrid', 'fk', 'cpp_robot'}),
                frozenset({'py', 'fk'}))
    if branch == 'onevar':
        return (frozenset({'tex', 'onevar', 'cond', 'fk', 'cpp_robot'}),
                NOTHING)
    if branch == 'redundant':
        return frozenset({'tex', 'redundant', 'cond', 'fk', 'cpp_robot'}), NOTHING
    return frozenset({'tex', 'py', 'checked', 'fk', 'cpp_robot'}), NOTHING


def fresh_since(paths, t0):
    """Which of `paths` this run actually wrote, as a sorted list of keys.

       FRESHNESS, not existence.  CodeGen/ and LaTex/ carry artifacts from
       earlier sessions for most of these robots, so "the file is there" proves
       nothing.

       Timed against the solve's own start rather than a before/after snapshot,
       because the DERIVED arm's name is not known until install_simplified has
       run and its files therefore cannot be snapshotted in advance.  One rule
       for both names beats two rules that could disagree."""

    got = []
    for k in sorted(paths):
        try:
            if os.path.getmtime(paths[k]) >= t0:
                got.append(k)
        except OSError:
            pass                     # not there at all: not written
    return got


def artifact_complaints(got, want, where):
    '''What is wrong with one name-space's artifact set.'''

    out = []
    missing = sorted(set(want) - set(got))
    extra = sorted(set(got) - set(want))
    if missing:
        out.append('did not write %s %s' % (', '.join(missing), where))
    if extra:
        #  The loud one.  Named separately from "missing" because an unexpected
        #  artifact is not an omission, it is a claim:  a file that says it is
        #  the IK of a robot IKBT could not solve.
        out.append('WROTE UNEXPECTED %s %s' % (', '.join(extra), where))
    return out


###############################################################################
#
#    The QUICK test-robot-set (--quick):  one per distinct PATH through the tree
#
#  Not an assertion table:  what each robot must deliver is worked out from the
#  path it took (artifacts_owed() above).  This documents WHY these
#  robots, for --list.
#
#  Three hybrid paths are not reachable by any robot in ROBOT_LIST since the
#  one-variable branch took over the arms that used to reach them:  the derived
#  arm solving partly (require_complete withholds the report), the derived arm
#  solving nothing, and simplified_arm finding no usable candidate.  Unit tests
#  cover two of them (symbolic_loop test_loopE: require_complete;  hybrid_ik
#  test_hybI/test_hybJ: no candidate);  "derived arm solves nothing" has no
#  test of its own.
QUICK_PATHS = [
    ('Puma',          'symbolic branch wins, 6 DOF, sum-of-angles, ranking'),
    ('Chair_Helper',  'symbolic branch wins, 5 DOF, prismatic joint'),
    ('KinovaLite',    'one-variable branch, th_1 assumed known, 1-D search'),
    ('ArmRobo',       'one-variable branch, prismatic joint and a '
                      'sum-of-angles variable among the rest'),
    ('KawasakiRS05L', 'one-variable branch, few postures (2 at the probe)'),
    ('Raven-II',      'hybrid branch, derived arm (a_5 -> 0) solves completely '
                      '-- the only robot that reports a hybrid answer'),
    ('Planar4R',      'redundant branch, n = 4, rank 3:  one free joint, the '
                      'rest in closed form, solve() picks the best'),
]
QUICK_ROBOTS = [n for n, _ in QUICK_PATHS]


def robot_names(subset=None):
    '''The robots to run, de-duplicated, in ROBOT_LIST order.

       ROBOT_LIST has been de-duplicated at the source, but this stays
       defensive:  a duplicate costs a whole extra solve and makes the record
       ambiguous (two rows, one key).'''

    wanted = list(subset) if subset else list(ROBOT_LIST)
    seen, out = set(), []
    for n in wanted:
        if n not in seen:
            seen.add(n)
            out.append(n)
    return out


###############################################################################
#
#    The child:  solve ONE robot and describe what happened
#

def solve_one(name, codegen=False):
    '''Solve one robot and return a plain-data record of the outcome.

       Runs in the child process.  Raises nothing: every failure mode becomes a
       field in the returned dict.

       codegen=True puts output generation inside the tree, so report_gen runs
       and the artifacts land on disk.  Nothing else in the test suite
       exercises report_gen end to end.'''

    from ikbtfunctions.ik_driver import run_solver
    from ikbtfunctions.bt_assembly import build_default_bt

    rec = {'name': name,
           'status': 'crash',
           'error': None,
           'n_unknowns': 0,
           'n_solved': 0,
           'no_progress': False,
           'methods': {},
           'n_solutions': None,
           'solution_set_error': None,
           'branch': None,
           'hybrid': None,
           'onevar': None,
           'redundant': None,
           'written': [],
           'written_derived': [],
           'wall_s': 0.0}

    t0 = time.time()
    try:
        #  quiet=True: no read_pause and no per-pass progress lines.  Those
        #  exist so a human can follow a solve;  no human is reading a test run.
        bt = build_default_bt(codegen=codegen, quiet=True)

        #  create_solutions=False on purpose:  the solve and the solution-set
        #  construction are recorded SEPARATELY.  create_solution_set() (and
        #  make_LHS_versions() under it) can throw on a partial solve, and if
        #  that took down the whole row we would lose the solve result -- which
        #  is the thing being measured.
        #
        #  By NAME:  the tree's own subspace_rank and load_kinematics leaves
        #  load the robot, so the full test run goes through the rank gate.
        R, unks, bb = run_solver(name, None, bt, create_solutions=False)
        unks = unks or []

        rec['no_progress'] = bool(bb.get('no_progress'))

        #  The unknown list is in chain order, and kinematics_pickle() may
        #  have EXTENDED it with sum-of-angles variables (th_23 and friends),
        #  which count as unknowns like any other.
        methods = {}
        nsolved = 0
        for u in unks:
            methods[str(u.symbol)] = str(u.solvemethod) if u.solved else ''
            if u.solved:
                nsolved += 1

        rec['methods'] = methods
        rec['n_unknowns'] = len(unks)
        rec['n_solved'] = nsolved

        if not rec['no_progress']:
            try:
                if codegen:
                    #  output_gen_full already called create_solution_set(),
                    #  which APPENDS to LHSversionNames, so it must not be
                    #  called again.  Read what it built.
                    ss = getattr(R, 'solutionSet', None)
                    rec['n_solutions'] = len(ss) if ss else None
                else:
                    R.create_solution_set()
                    rec['n_solutions'] = len(R.solutionSet)
            except Exception as e:
                #  Recorded, not raised.  A robot whose solution set cannot be
                #  built is a real and interesting outcome, distinct from a
                #  robot that solved nothing.
                rec['solution_set_error'] = '%s: %s' % (type(e).__name__, e)

        #  Did the hybrid branch take over?  If so the equations describe a
        #  DERIVED arm, and recording that as plain 'solved' would misreport
        #  what IKBT can deliver for the named robot.
        #
        #  Read from the blackboard, NOT inferred from the status:
        #  KawasakiRS05L ends 'unsolved' having gone all the way through
        #  install_simplified, so solved-count and branch are independent.
        #  Same for the one-variable branch:  its equations describe the TRUE
        #  arm, but only where the assumed value of one variable is right, and
        #  `n_solved` counts the REDUCED unknown list -- C-Arm's 6 of 6 is 6 of
        #  7 real unknowns, with th_6 assumed.  Recording that as plain 'solved'
        #  would claim an unconditional closed form.
        os_ = bb.get('onevar_source')
        hs = bb.get('hybrid_source')
        rs = bb.get('redundant_source')
        rec['branch'] = ('onevar' if os_ else 'hybrid' if hs else
                         'redundant' if rs else 'symbolic')
        if rs:
            rec['redundant'] = {'free': list(rs.get('free') or []),
                                'attempt': rs.get('attempt'), 'of': rs.get('of')}
        if os_:
            rec['onevar'] = {
                'known': os_.get('known'),
                'attempt': os_.get('attempt'),
                'of': os_.get('of'),
            }
        if hs:
            rec['hybrid'] = {
                'derived_robot': hs.get('derived_robot'),
                'axes': list(hs.get('axes') or []),
                'kind': hs.get('kind'),
                'route': hs.get('route'),
                'edits': ['%s: %s -> %s' % (e['symbol'], e['from'], e['to'])
                          for e in hs.get('edits') or []],
            }

        if codegen:
            rec['written'] = fresh_since(artifact_paths(name), t0)
            #  The DERIVED arm's files are recorded SEPARATELY rather than
            #  merged into one list.  Which name an artifact carries is the
            #  whole correctness question on the hybrid path, so the two
            #  name-spaces are never allowed to blur together.
            derived = (rec['hybrid'] or {}).get('derived_robot')
            if derived:
                rec['written_derived'] = fresh_since(
                    artifact_paths(derived, robot=name), t0)

        suffix = (' (onevar)' if os_ else ' (hybrid)' if hs else
                  ' (redundant)' if rs else '')
        if rec['n_unknowns'] and nsolved == rec['n_unknowns']:
            rec['status'] = 'solved' + suffix
        elif nsolved:
            rec['status'] = 'partial' + suffix
        else:
            rec['status'] = 'unsolved'

    except SystemExit as e:
        #  A quit() somewhere in the error handling.  This is exactly why a
        #  test run forks per robot;  in one process it would end the whole run.
        rec['status'] = 'crash'
        rec['error'] = 'SystemExit(%s) -- a quit() while handling an error' % (e.code,)
        rec['traceback'] = traceback.format_exc()
    except BaseException as e:
        rec['status'] = 'crash'
        rec['error'] = '%s: %s' % (type(e).__name__, e)
        #  Diagnostic only -- 'traceback' is deliberately absent from COMPARED,
        #  so it never registers as a change.  'MiniDD crashes' is the useful
        #  recorded fact;  WHERE it crashes is what you need to go fix it.
        rec['traceback'] = traceback.format_exc()

    rec['wall_s'] = round(time.time() - t0, 2)
    return rec


def run_child(name, codegen=False):
    '''Child entry point:  solve `name`, print the fenced record.'''

    rec = solve_one(name, codegen=codegen)
    sys.stdout.flush()
    print(FENCE_OPEN)
    print(json.dumps(rec, sort_keys=True))
    print(FENCE_CLOSE)
    sys.stdout.flush()
    return 0


def parse_child_output(text):
    '''Pull the fenced record out of a child's stdout, or None if absent.'''

    if FENCE_OPEN not in text:
        return None
    body = text.split(FENCE_OPEN, 1)[1]
    if FENCE_CLOSE not in body:
        return None
    try:
        return json.loads(body.split(FENCE_CLOSE, 1)[0].strip())
    except ValueError:
        return None


###############################################################################
#
#    The parent:  run the robots, then judge
#

def run_one(name, timeout=DEFAULT_TIMEOUT, logdir=DEFAULT_LOGDIR,
            codegen=False):
    '''Solve one robot in a child process and return its record.

       A crash or a timeout comes back as a record, never as an exception.'''

    env = dict(os.environ)
    env['PYTHONHASHSEED'] = '0'          # see the header

    cmd = [sys.executable, '-m', 'scripts.robot_tests', '--child', name]
    if codegen:
        cmd.append('--codegen')

    #  The child writes, unbuffered, straight to a file, not to a pipe.  On a
    #  timeout subprocess.run() kills the child and throws away what was in
    #  its pipe, so a hung robot left an empty log and no clue where it hung.
    env['PYTHONUNBUFFERED'] = '1'
    if logdir and not os.path.isdir(logdir):
        os.makedirs(logdir)
    logpath = (os.path.join(logdir, name + '.log') if logdir
               else tempfile.mkstemp(suffix='.log')[1])

    t0 = time.time()
    timed_out = False
    with open(logpath, 'wb') as f:
        try:
            p = subprocess.run(cmd, cwd=os.getcwd(), env=env, stdout=f,
                               stderr=subprocess.STDOUT, timeout=timeout)
            code = p.returncode
        except subprocess.TimeoutExpired:
            code = None
            timed_out = True
    wall = round(time.time() - t0, 2)
    with open(logpath, 'rb') as f:
        out = f.read().decode('utf-8', errors='replace')
    if not logdir:
        os.remove(logpath)

    rec = parse_child_output(out)

    if rec is None:
        #  No fenced record: the child died before it could report, or was
        #  killed by the timeout.  Keep the tail of its output -- that is the
        #  only diagnosis available.
        tail = '\n'.join(out.strip().splitlines()[-15:])
        rec = {'name': name,
               'status': 'timeout' if timed_out else 'crash',
               'error': ('no result after %s s' % timeout) if timed_out
                        else ('child exited %s with no result' % code),
               'n_unknowns': 0, 'n_solved': 0, 'no_progress': False,
               'methods': {}, 'n_solutions': None, 'solution_set_error': None,
               'branch': None, 'hybrid': None,
               'written': [], 'written_derived': [],
               'child_tail': tail}

    rec['wall_s'] = wall                 # parent's clock includes interpreter start
    return rec


def closed_loop_one(rec, verbose=False):
    '''Round-trip one robot through the code the child just generated.

       Fills rec['closed_loop'] with {'good', 'total', 'note', 'path',
       'recovered'} and
       returns it, or None when there was nothing to check.

       resolve=False:  the child has just solved this robot with codegen on,
       so the modules on disk are the ones we mean.  Re-solving would double
       the test run's cost for nothing, and it is the whole reason the solve and
       the closed-loop check run together rather than as two passes.'''

    if not rec.get('written'):
        return None                      # nothing was generated: nothing to check

    from scripts.numerical_closed_loop_sol_check import check

    #  ONE entry point for both paths.  It detects symbolic vs hybrid from the
    #  artifacts, so a caller with a robot name needs no idea which branch of
    #  the tree answered it.
    try:
        good, total, note, path, recovered = check(rec['name'], resolve=False,
                                                   verbose=verbose)
    except Exception as e:
        good, total, note, path, recovered = (
            0, 0, '%s: %s' % (type(e).__name__, e), None, None)

    rec['closed_loop'] = {'good': good, 'total': total,
                          'note': note, 'path': path, 'recovered': recovered}
    return rec['closed_loop']


def judge(rec):
    '''What is wrong with one robot's run.  Empty list = nothing to report.

       Judges only what can be judged from the run itself, by three RULES that
       apply to every robot alike -- there is no per-robot expectation table:
       the files a finished solve owes, no variable depending on itself in the
       solution graph, and the closed-loop requirements (every returned joint
       vector reproduces T, and the probe is among them).
       Everything else -- which method solved
       which variable, how many unknowns a robot gets through -- is RECORDED
       and diffed, never asserted, because "does not solve" is a legitimate
       outcome for most of ROBOT_LIST.'''

    bad = []

    if rec['status'] in ('crash', 'timeout'):
        return ['%s -- %s' % (rec['status'], rec.get('error'))]

    #  Artifacts, but only for a run that was asked to generate them.
    if rec.get('written') or rec.get('written_derived') or rec.get('codegen_run'):
        complete = bool(rec['n_unknowns']) and rec['n_solved'] == rec['n_unknowns']
        owed, owed_derived = artifacts_owed(rec['branch'], complete)
        bad += artifact_complaints(rec.get('written') or [], owed,
                                   'under %s' % rec['name'])
        derived = (rec.get('hybrid') or {}).get('derived_robot')
        bad += artifact_complaints(rec.get('written_derived') or [],
                                   owed_derived,
                                   'under the derived name %s' % (derived or '?'))

    #  The graph file is written with the report, so only a fresh report
    #  vouches for it.  On the hybrid path it is named for the DERIVED arm,
    #  the one actually solved.
    if 'tex' in (rec.get('written') or []):
        arm = (rec.get('hybrid') or {}).get('derived_robot') or rec['name']
        for v in self_edges(arm):
            bad.append(f'{v} depends on itself in the solution graph of {arm}')

    cl = rec.get('closed_loop')
    if cl and cl['total']:
        from scripts.numerical_closed_loop_sol_check import closed_loop_failures
        bad += closed_loop_failures(cl['good'], cl['total'], cl.get('recovered'))
    elif cl and cl.get('path'):
        #  IK WAS GENERATED AND COULD NOT BE CHECKED:  a failure, whichever
        #  robot it is.  Generated code that raises is wrong code.
        bad.append('could not check the generated code -- %s' % cl['note'])

    return bad


def run_robots(names, timeout=DEFAULT_TIMEOUT, logdir=DEFAULT_LOGDIR,
               codegen=False, closed_loop=False, verbose=False, progress=True):
    '''Solve every robot in `names`, one child each, and judge each one.

       Returns a record dict.  Judging happens here rather than in a second
       pass so that the closed-loop check runs while the artifacts on disk are
       still the ones that robot just wrote.'''

    robots = {}
    complaints = {}
    for i, name in enumerate(names, start=1):
        if progress:
            print('[%2d/%2d] %-18s ' % (i, len(names), name), end='', flush=True)

        rec = run_one(name, timeout=timeout, logdir=logdir, codegen=codegen)
        rec['codegen_run'] = bool(codegen)

        cl = closed_loop_one(rec, verbose=verbose) if closed_loop else None
        bad = judge(rec)
        robots[name] = rec
        if bad:
            complaints[name] = bad

        if progress:
            note = ''
            if rec['status'] in ('crash', 'timeout'):
                note = '   <- ' + str(rec.get('error'))
            elif cl and cl['total']:
                note = '   IK %d/%d' % (cl['good'], cl['total'])
            elif cl:
                note = '   IK -'
            print('%-16s %2d/%-2d vars  %7.1fs%s'
                  % (rec['status'], rec['n_solved'], rec['n_unknowns'],
                     rec['wall_s'], note), flush=True)
            for b in bad:
                print('%s   <-- %s' % (' ' * 8, b), flush=True)

    return {'record_version': RECORD_VERSION,
            'codegen': bool(codegen),
            'closed_loop': bool(closed_loop),
            'n_robots': len(robots),
            'robots': robots,
            'complaints': complaints}


###############################################################################
#
#    Diff
#

#  Fields compared.  'methods' is recorded and shown in the summary but NOT
#  compared:  the choice between two equally-good solvers moves with any change
#  to the tree and has repeatedly moved without breaking anything.  What a leaf
#  change must not alter is the ANSWER -- n_solutions, written, and the
#  closed-loop counts.  'wall_s' is not compared because run time is noise.
COMPARED = ['status', 'n_solved', 'n_unknowns', 'n_solutions',
            'solution_set_error', 'branch', 'hybrid', 'onevar',
            'written', 'written_derived']

#  For deciding whether a status change is an improvement or a regression.
#  'solved (hybrid)' ranks BELOW 'solved':  it is a real improvement over
#  unsolved, so unsolved -> solved (hybrid) classifies as newly-solved, but a
#  robot that moves from an exact closed form to a simplified one has REGRESSED
#  and must not be reported as an improvement.
#
#  '(onevar)' sits BETWEEN them, matching the order the tree tries the branches:
#  above hybrid because the arm is not modified -- the equations describe the
#  real robot -- and below a plain solve because the answer is conditional on
#  one variable and needs a 1-D search to pin it.
RANK = {'crash': 0, 'timeout': 0, 'unsolved': 1,
        'partial (hybrid)': 2, 'partial (onevar)': 3, 'partial': 4,
        'solved (hybrid)': 5, 'solved (onevar)': 6, 'solved': 7,
        'partial (redundant)': 4, 'solved (redundant)': 7}


def _hybrid_str(rec):
    """'no' or 'KinovaLite_d_5_0 (d_5: 57 -> 0)' for a record's hybrid field."""
    h = rec.get('hybrid')
    if not h:
        return 'no simplification'
    return '%s (%s)' % (h.get('derived_robot'), '; '.join(h.get('edits') or []))


def classify(old, new):
    '''How one robot moved between two records.  Returns (verdict, detail).'''

    if old['status'] != new['status']:
        ro, rn = RANK.get(old['status'], 0), RANK.get(new['status'], 0)
        detail = '%s -> %s' % (old['status'], new['status'])
        if rn > ro:
            return 'newly-solved', detail
        if rn < ro:
            return 'newly-unsolved', detail
        return 'changed-status', detail

    if old['n_solved'] != new['n_solved']:
        return ('changed-count',
                'solved %d/%d -> %d/%d' % (old['n_solved'], old['n_unknowns'],
                                           new['n_solved'], new['n_unknowns']))

    if old.get('n_solutions') != new.get('n_solutions'):
        return ('changed-solutions',
                '%s -> %s solutions' % (old.get('n_solutions'),
                                        new.get('n_solutions')))

    if old.get('solution_set_error') != new.get('solution_set_error'):
        return ('changed-solutions',
                'solution set error: %r -> %r' % (old.get('solution_set_error'),
                                                  new.get('solution_set_error')))

    if sorted(old.get('written') or []) != sorted(new.get('written') or []):
        return ('changed-artifacts',
                'wrote %s -> %s' % (sorted(old.get('written') or []),
                                    sorted(new.get('written') or [])))

    if (sorted(old.get('written_derived') or [])
            != sorted(new.get('written_derived') or [])):
        return ('changed-artifacts',
                'derived arm wrote %s -> %s'
                % (sorted(old.get('written_derived') or []),
                   sorted(new.get('written_derived') or [])))

    #  The closed loop:  how many returned joint-solution-vectors reach T, out
    #  of how many, and whether the test joint-pose was among them.  Compared
    #  only when both records ran it (a run without --closed-loop has none).
    #  The note is free text and is not compared.  Parkman13 went 1/2 -> 1/1
    #  under an "unchanged" verdict before this check existed.
    clo, cln = old.get('closed_loop'), new.get('closed_loop')
    if clo and cln:
        key = lambda c: (c.get('good'), c.get('total'), c.get('recovered'))
        if key(clo) != key(cln):
            show = lambda c: '%s/%s%s' % (c.get('good'), c.get('total'),
                                         '' if c.get('recovered') else ', probe lost')
            return 'changed-closed-loop', '%s -> %s' % (show(clo), show(cln))

    #  A change in WHICH arm the equations describe, at an unchanged status --
    #  e.g. the same robot simplified a different way.  .get() throughout:  a
    #  record captured before this field existed simply has no key, and an old
    #  record must stay diffable rather than raising KeyError.
    if old.get('hybrid') != new.get('hybrid'):
        return ('changed-simplification',
                '%s -> %s' % (_hybrid_str(old), _hybrid_str(new)))

    #  Catch-all:  anything in COMPARED that is not checked by name above.
    #  This is what makes COMPARED authoritative rather than a list that only
    #  looks like one -- a field added to it is compared from then on, with no
    #  further code to write.
    for f in COMPARED:
        if old.get(f) != new.get(f):
            return 'changed-other', '%s: %r -> %r' % (f, old.get(f), new.get(f))

    return 'unchanged', ''


def diff_records(old, new):
    '''Classify every robot in two records.  Returns a list of
       (verdict, name, detail), interesting verdicts first.'''

    o, n = old['robots'], new['robots']
    rows = []

    for name in sorted(set(o) | set(n)):
        if name not in o:
            rows.append(('added', name, n[name]['status']))
        elif name not in n:
            rows.append(('removed', name, o[name]['status']))
        else:
            verdict, detail = classify(o[name], n[name])
            rows.append((verdict, name, detail))

    order = ['newly-unsolved', 'newly-solved', 'changed-status',
             'changed-count', 'changed-closed-loop', 'changed-artifacts',
             'changed-simplification',
             'changed-solutions', 'changed-other',
             'added', 'removed', 'unchanged']

    def verdict_then_name(row):
        '''Most alarming verdict first, robots alphabetical within a verdict.

           An unrecognised verdict sorts to the end rather than raising:  a new
           classification added to classify() and forgotten here should show up
           at the bottom of the report, not crash the diff that would have told
           you about it.'''
        verdict, name = row[0], row[1]
        rank = order.index(verdict) if verdict in order else 99
        return (rank, name)

    rows.sort(key=verdict_then_name)
    return rows


def print_diff(rows):
    '''Print the diff.  Returns the number of robots that moved.'''

    moved = [r for r in rows if r[0] != 'unchanged']

    print('')
    print('=' * 74)
    print('  Record diff')
    print('=' * 74)

    if not moved:
        print('  %d robots, all unchanged.' % len(rows))
        print('=' * 74)
        return 0

    for verdict, name, detail in moved:
        print('  %-22s %-18s %s' % (verdict, name, detail))

    print('-' * 74)
    print('  %d moved, %d unchanged, %d total'
          % (len(moved), len(rows) - len(moved), len(rows)))
    print('=' * 74)
    return len(moved)


###############################################################################
#
#    Human-readable summary
#

def format_summary(record, title='IKBT test run record'):
    '''The same data as the JSON, laid out for a person.

       NO TIMING COLUMNS.  Wall time is not compared and is not a property of
       the solver worth recording per run;  it is printed live while the test run
       runs, where it tells the user how things are going rather than
       standing as something to check against.'''

    lines = []
    robots = record['robots']

    lines.append(title)
    lines.append('%d robots, codegen %s, closed loop %s'
                 % (record['n_robots'],
                    'on' if record.get('codegen') else 'off',
                    'on' if record.get('closed_loop') else 'off'))
    lines.append('')
    lines.append('%-18s %-16s %7s %7s %-14s %s'
                 % ('robot', 'status', 'solved', 'solns', 'closed loop',
                    'artifacts'))
    lines.append('-' * 78)

    counts = {}
    for name in sorted(robots):
        r = robots[name]
        counts[r['status']] = counts.get(r['status'], 0) + 1
        cl = r.get('closed_loop')
        if cl and cl['total']:
            cls = '%d/%d %s' % (cl['good'], cl['total'], cl['path'] or '')
        elif cl:
            cls = '-'
        else:
            cls = ''
        arts = ', '.join(r.get('written') or []) or '-'
        if r.get('written_derived'):
            arts += '  [%s: %s]' % ((r.get('hybrid') or {}).get('derived_robot'),
                                    ', '.join(r['written_derived']))
        lines.append('%-18s %-16s %3d/%-3d %7s %-14s %s'
                     % (name, r['status'], r['n_solved'], r['n_unknowns'],
                        '-' if r.get('n_solutions') is None else r['n_solutions'],
                        cls, arts))

    lines.append('-' * 78)
    lines.append('  ' + ',  '.join('%s: %d' % (k, counts[k])
                                   for k in sorted(counts)))

    #  Anything that did not simply solve gets spelled out.  This is the part
    #  a person actually reads.
    lines.append('')
    lines.append('Notes')
    lines.append('-' * 62)
    quiet = True
    for name in sorted(robots):
        r = robots[name]
        if r.get('error'):
            lines.append('%-18s %s' % (name, r['error']))
            quiet = False
        if r.get('solution_set_error'):
            lines.append('%-18s solution set: %s' % (name, r['solution_set_error']))
            quiet = False
        if r.get('onevar'):
            lines.append('%-18s %s ASSUMED KNOWN (candidate %s of %s) -- solved'
                         ' counts exclude it'
                         % (name, r['onevar']['known'], r['onevar']['attempt'],
                            r['onevar']['of']))
            quiet = False
        if r.get('redundant'):
            lines.append('%-18s REDUNDANT, free joint(s) %s (candidate %s of %s)'
                         ' -- solved counts exclude them'
                         % (name, ', '.join(r['redundant']['free']),
                            r['redundant']['attempt'], r['redundant']['of']))
            quiet = False
        if r.get('hybrid'):
            lines.append('%-18s SIMPLIFIED to %s -- %s (axes %s, %s)'
                         % (name, r['hybrid']['derived_robot'],
                            '; '.join(r['hybrid']['edits']),
                            r['hybrid']['axes'], r['hybrid']['kind']))
            quiet = False
        if r['status'].startswith('partial'):
            unsolved = [k for k, v in sorted(r['methods'].items()) if not v]
            lines.append('%-18s unsolved: %s' % (name, ', '.join(unsolved)))
            quiet = False
    if quiet:
        lines.append('(none)')

    #  Failures.  Separate from Notes: a note is an observation, this
    #  is a failure.
    comp = record.get('complaints') or {}
    if comp:
        lines.append('')
        lines.append('FAILURES')
        lines.append('-' * 62)
        for name in sorted(comp):
            for b in comp[name]:
                lines.append('%-18s %s' % (name, b))

    #  Per-variable methods:  recorded and readable, never compared.  See the
    #  note on COMPARED.
    lines.append('')
    lines.append('Solution methods  (recorded, not compared)')
    lines.append('-' * 62)
    for name in sorted(robots):
        r = robots[name]
        if not r.get('methods'):
            continue
        lines.append(name)
        for k in sorted(r['methods']):
            lines.append('    %-8s %s' % (k, r['methods'][k] or '(unsolved)'))

    return '\n'.join(lines) + '\n'


###############################################################################
#
#    Record I/O
#

def load_record(path):
    with open(path) as f:
        rec = json.load(f)
    got = rec.get('record_version')
    if got != RECORD_VERSION:
        raise ValueError('%s is record_version %r, this script writes %r -- '
                         'recapture it rather than diffing across versions'
                         % (path, got, RECORD_VERSION))
    return rec


def save_record(record, path, summary_path=None, title='IKBT test run record'):
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    with open(path, 'w') as f:
        json.dump(record, f, indent=1, sort_keys=True)
        f.write('\n')
    print('  wrote ' + path)

    if summary_path:
        with open(summary_path, 'w') as f:
            f.write(format_summary(record, title))
        print('  wrote ' + summary_path)


###############################################################################
#
#    CLI
#

def main(argv=None):
    ap = argparse.ArgumentParser(
        description='One test run: what solves, what crashed, and is the '
                    'generated code correct.  Most of it asserts nothing -- '
                    '"does not solve" is a legitimate entry.')

    ap.add_argument('--child', metavar='ROBOT',
                    help='internal: solve one robot and print its record')
    ap.add_argument('--robots', nargs='+', metavar='NAME',
                    help='run only these robots (default: all of ROBOT_LIST)')
    ap.add_argument('--quick', action='store_true',
                    help='quick test run: the %d path robots, codegen and closed '
                         'loop on, nothing saved' % len(QUICK_ROBOTS))
    ap.add_argument('--full', action='store_true',
                    help='all of ROBOT_LIST with codegen and closed loop on')
    ap.add_argument('--long', action='store_true',
                    help='the long test run: LONG_ROBOTS (more than 6 joints, '
                         '15 min or more each), codegen and closed loop on, '
                         'record in %s' % LONG_RECORD)
    ap.add_argument('--codegen', action='store_true',
                    help='generate the report and code (needed for --closed-loop)')
    ap.add_argument('--closed-loop', action='store_true', dest='closed_loop',
                    help='round-trip each generated IK through FK')
    ap.add_argument('--list', action='store_true',
                    help='print the robots that would be run, and stop')
    ap.add_argument('-o', '--out', default=DEFAULT_RECORD,
                    help='where to write the record (default: %s)' % DEFAULT_RECORD)
    ap.add_argument('--summary', default=None,
                    help='where to write the readable summary '
                         '(default: alongside --out, .txt)')
    ap.add_argument('--no-save', action='store_true',
                    help='do not write anything (use with --diff)')
    ap.add_argument('--diff', nargs='?', const=DEFAULT_RECORD, metavar='OLD',
                    help='compare against OLD (default: %s).  Exit 1 if '
                         'anything moved.' % DEFAULT_RECORD)
    ap.add_argument('--new', metavar='NEW',
                    help='with --diff: compare OLD against this existing '
                         'record instead of running a fresh test run')
    ap.add_argument('--timeout', type=float, default=None,
                    help='per-robot wall-clock limit, seconds (default: %d).  '
                         'A hang backstop, not a performance target.'
                         % DEFAULT_TIMEOUT)
    ap.add_argument('--no-logs', action='store_true',
                    help='do not keep per-robot child output under %s'
                         % DEFAULT_LOGDIR)
    ap.add_argument('--verbose', action='store_true',
                    help='say why each failing IK branch failed')

    a = ap.parse_args(argv)
    #  a --diff on fewer robots than the record holds compares only those
    subset = bool(a.robots) or a.quick

    if a.child:
        return run_child(a.child, codegen=a.codegen)

    #  --quick and --full are presets, not modes:  everything they set can also
    #  be set by hand, which is what makes them safe to read.
    if a.quick:
        a.robots = a.robots or QUICK_ROBOTS
        a.codegen = a.closed_loop = True
        a.no_save = True
    if a.full:
        a.codegen = a.closed_loop = True
    if a.long:
        if a.quick or a.full:
            ap.error('--long is its own test run:  not with --quick or --full')
        a.robots = a.robots or LONG_ROBOTS
        a.codegen = a.closed_loop = True
        if a.out == DEFAULT_RECORD:
            a.out = LONG_RECORD
        if a.diff == DEFAULT_RECORD:
            a.diff = LONG_RECORD
    if a.timeout is None:
        a.timeout = LONG_TIMEOUT if a.long else DEFAULT_TIMEOUT

    if a.closed_loop and not a.codegen:
        ap.error('--closed-loop needs --codegen: there is nothing to check '
                 'unless the tree was asked to generate it')

    names = robot_names(a.robots)

    if a.list:
        if a.quick or (a.robots and set(a.robots) == set(QUICK_ROBOTS)):
            for n, why in QUICK_PATHS:
                print('  %-16s %s' % (n, why))
        else:
            for n in names:
                print(n)
        print('(%d robots)' % len(names))
        return 0

    #  --diff --new: pure offline comparison, no solving at all.
    if a.new:
        if not a.diff:
            ap.error('--new only makes sense with --diff')
        return 1 if print_diff(diff_records(load_record(a.diff),
                                            load_record(a.new))) else 0

    #  A --diff run loads the earlier record BEFORE the test run, so a bad path
    #  or a stale record_version fails in a second rather than after an
    #  hour.
    old = load_record(a.diff) if a.diff else None
    if old is not None and bool(old.get('codegen')) != bool(a.codegen):
        print('  refusing to diff: that record was captured with codegen '
              '%s and this run has it %s.  n_solutions and the artifact lists '
              'do not mean the same thing across that boundary.'
              % ('on' if old.get('codegen') else 'off',
                 'on' if a.codegen else 'off'))
        return 2

    print('')
    print('Running %d robots, %s s each at most, PYTHONHASHSEED=0, '
          'codegen %s, closed loop %s'
          % (len(names), a.timeout, 'on' if a.codegen else 'off',
             'on' if a.closed_loop else 'off'))
    print('')

    t0 = time.time()
    record = run_robots(names, timeout=a.timeout,
                        logdir=None if a.no_logs else DEFAULT_LOGDIR,
                        codegen=a.codegen, closed_loop=a.closed_loop,
                        verbose=a.verbose)

    print('')
    title = ('IKBT test run record' if subset else
             'IKBT long test run record' if a.long else 'IKBT full test run record')
    print(format_summary(record, title))
    print('  %d robots in %.0f s' % (len(names), time.time() - t0))

    #  A subset run would replace a checked-in record with a few of its robots.
    #  It may write elsewhere (-o), never there.
    if (not a.no_save and subset
            and os.path.abspath(a.out) in (os.path.abspath(DEFAULT_RECORD),
                                           os.path.abspath(LONG_RECORD))):
        print(f'  not saved: a run of {len(names)} robots does not replace the '
              f'checked-in record {a.out}.  Use -o to save it elsewhere.')
        a.no_save = True

    if not a.no_save:
        summary = a.summary
        if summary is None:
            summary = (os.path.splitext(a.out)[0] + '.txt'
                       if a.out != DEFAULT_RECORD else DEFAULT_SUMMARY)
        save_record(record, a.out, summary, title)

    rc = 0

    comp = record.get('complaints') or {}
    if comp:
        print('')
        print('  FAILED -- %d of %d robots broke a rule:'
              % (len(comp), len(names)))
        for name in sorted(comp):
            for b in comp[name]:
                print('    %-16s %s' % (name, b))
        print('')
        rc = 1
    elif a.closed_loop:
        print('')
        print('  OK -- every robot met the artifact, solution-graph and closed-loop rules.')
        print('')

    if old is not None:
        rows = diff_records(old, record)
        #  A subset run cannot speak for the robots it did not run.
        if subset:
            keep = set(names)
            rows = [r for r in rows if r[1] in keep]
            print('  (subset run: only %d robots compared)' % len(keep))
        if print_diff(rows):
            rc = 1

    return rc


if __name__ == '__main__':
    sys.exit(main())
