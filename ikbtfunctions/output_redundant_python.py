#!/usr/bin/python
#
#   output_redundant_python.py --  IK_redundant<Robot>.py, the entry point for
#                                  a REDUNDANT arm (n joints, Jacobian rank
#                                  m < n, kr = n - m free joints)
#
#   The tree has solved every other joint in closed form in terms of the kr
#   free joints ψ:  IK_conditional<Robot>.py, ikin_<R>_given(T, *ψ).  Every
#   value of ψ where a branch exists is an exact joint-solution-vector, so
#   there are infinitely many, and the generated solve_<R>(T) picks the BEST
#   ones by a merit:  the arm's manipulability, times a joint-limit merit when
#   limits are given (IKdocs/redundancy_design.md §4.3, §4.4).
#
#   The search (REDUNDANT_CORE, emitted verbatim, so the module needs numpy
#   only):
#
#     1. sample ψ on a grid (one free joint:  256 values;  two:  64 x 64),
#        evaluating every branch of the closed form at each sample;
#     2. keep the samples where a branch exists and reproduces T, and split
#        them into connected PIECES per branch (a revolute free joint wraps
#        around at ±π);
#     3. from the best sample of each piece, climb the merit by compass
#        search in ψ -- every point visited is still an exact solution;
#     4. remove duplicates:  two pieces that reach the same joint-pose are
#        one optimum.
#
#   SIMPLER THAN THE DESIGN (S5, 2026-12-07).  redundancy_design.md §4.3 polishes
#   chart-free (a projected-gradient step in all n joints).  Here the climb
#   stays in ψ, through the closed form.  What that gives up:  an optimum
#   lying exactly where ψ stops being a good coordinate (det J_s = 0) is
#   approached only as closely as its piece reaches.  The chart-free polish
#   can be added later without changing what solve_<R> returns.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os

import numpy as np

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_python import py_identifier
from ikbtfunctions.solution_keys import docstring_lines, warning_block_py
from ikbtfunctions.output_onevar_python import search_domain
from ikbtfunctions.output_numeric_common import (DIR_NAME, MODULE_HEADER,
                                                 POSE_ERROR_CORE)


#  Samples per free joint:  enough that a piece narrower than a few degrees
#  is still seen.  One free joint costs N_GRID_1 closed-form evaluations,
#  two cost N_GRID_2 squared.
N_GRID_1 = 256
N_GRID_2 = 64


#  THE SEARCH, as text:  emitted verbatim into every IK_redundant<R>.py, and
#  exec'd directly by the unit tests below.  It knows nothing about any robot:
#  the closed form, the FK and the merit come in as functions.
REDUNDANT_CORE = '''

#############################################################
#
#   The search over the free joints (generic;  the robot-specific
#   pieces are passed in as functions).
#
#############################################################

def _grid_values(lo, hi, periodic, n):
    """n sample values of one free joint.  A periodic joint gets n values
       spaced around the whole circle;  a bounded one, n values from lo to hi
       inclusive."""
    if periodic:
        return lo + (hi - lo) * np.arange(n) / n
    return np.linspace(lo, hi, n)


def _pieces(ok, periodic):
    """The connected groups of True cells of the boolean array ok (one axis
       per free joint), neighbours along each axis, wrapping around on a
       periodic axis.  -> list of lists of index tuples."""
    seen = np.zeros(ok.shape, dtype=bool)
    out = []
    for start in zip(*np.nonzero(ok)):
        if seen[start]:
            continue
        seen[start] = True
        stack, piece = [start], []
        while stack:
            c = stack.pop()
            piece.append(c)
            for ax in range(ok.ndim):
                for d in (-1, 1):
                    k = list(c)
                    k[ax] += d
                    if periodic[ax]:
                        k[ax] %= ok.shape[ax]
                    elif not 0 <= k[ax] < ok.shape[ax]:
                        continue
                    k = tuple(k)
                    if ok[k] and not seen[k]:
                        seen[k] = True
                        stack.append(k)
        out.append(piece)
    return out


def _climb(f, psi, step, lo, hi, periodic, xtol, max_iter=400):
    """Maximize f over psi by compass search:  try +-step along each free
       joint, move to any improvement, halve the step when none, stop below
       xtol.  f returns -inf where the branch does not exist or misses T, so
       the climb never leaves the set of exact solutions.  -> (psi, f(psi))."""
    psi = np.array(psi, dtype=float)
    best = f(psi)
    step = np.array(step, dtype=float)
    for _ in range(max_iter):
        if np.all(step < xtol):
            break
        moved = False
        for ax in range(len(psi)):
            for d in (1.0, -1.0):
                p = psi.copy()
                p[ax] += d * step[ax]
                if periodic[ax]:
                    p[ax] = lo[ax] + (p[ax] - lo[ax]) % (hi[ax] - lo[ax])
                elif not lo[ax] <= p[ax] <= hi[ax]:
                    continue
                v = f(p)
                if v > best:
                    psi, best, moved = p, v, True
        if not moved:
            step = step / 2.0
    return psi, best


def wrap_from(q, low, revolute):
    """Each revolute joint moved by a whole number of turns into
       [low, low + 2 pi);  prismatic joints unchanged.  The closed form builds
       joints from sums (th_1 = th_123 - th_2 - th_3), so its raw angles can be
       several radians outside any limit while the arm is well inside it."""
    q = np.asarray(q, dtype=float)
    return np.where(revolute, low + (q - low) % (2 * np.pi), q)


def _same_q(a, b, revolute, tol, w_rot):
    """True when a and b differ by less than tol in every joint:  radians for
       a revolute joint (modulo 2 pi), units of w_rot (L_reach) for a
       prismatic one."""
    d = np.asarray(a, dtype=float) - np.asarray(b, dtype=float)
    d = np.where(revolute, (d + np.pi) % (2 * np.pi) - np.pi, d / w_rot)
    return bool(np.max(np.abs(d)) < tol)


def search_family(T, branches, fk, merit, lo, hi, periodic, n_grid,
                  accept_tol, w_rot, revolute, dedup_tol=1e-6):
    """The optima of merit over the joint-solution-vectors that reach T.

         branches(T, psi)  every branch of the closed form at free-joint
                           values psi:  a list of joint vectors, NaN where a
                           branch does not exist
         fk(q)             the true arm's 4x4 FK
         merit(q)          the number to maximize

       -> (optima, n_feasible):  optima a list of dicts {'q', 'branch',
       'psi', 'merit', 'fk_error'}, best merit first;  n_feasible the number
       of grid samples (all branches) that reached T."""
    T = np.asarray(T, dtype=float)
    kr = len(lo)
    axes = [_grid_values(lo[i], hi[i], periodic[i], n_grid) for i in range(kr)]
    shape = tuple(len(a) for a in axes)

    def evaluate(psi):
        out = []
        with np.errstate(all='ignore'):
            rows = branches(T, *psi)
        for q in rows:
            q = np.asarray(q, dtype=float)
            if not np.all(np.isfinite(q)):
                out.append(None)
                continue
            e = pose_error(np.asarray(fk(q), dtype=float), T, w_rot)[1]
            out.append((q, e) if e < accept_tol else None)
        return out

    #  1-2.  The grid, and which samples are exact solutions, per branch.
    samples = {}
    for idx in np.ndindex(*shape):
        psi = np.array([axes[i][idx[i]] for i in range(kr)])
        samples[idx] = (psi, evaluate(psi))
    B = max((len(r) for _, r in samples.values()), default=0)
    found, n_feasible = [], 0
    for b in range(B):
        ok = np.zeros(shape, dtype=bool)
        for idx, (psi, rows) in samples.items():
            ok[idx] = b < len(rows) and rows[b] is not None
        n_feasible += int(ok.sum())

        def f(psi, b=b):
            r = evaluate(psi)
            if b >= len(r) or r[b] is None:
                return -np.inf
            return float(merit(r[b][0]))

        #  3.  Climb from the best sample of each piece.
        for piece in _pieces(ok, periodic):
            start = max(piece, key=lambda idx: merit(samples[idx][1][b][0]))
            step = [(hi[i] - lo[i]) / shape[i] for i in range(kr)]
            psi, m = _climb(f, samples[start][0], step, lo, hi, periodic,
                            xtol=1e-9 * max(hi[i] - lo[i] for i in range(kr)))
            r = evaluate(psi)
            if b < len(r) and r[b] is not None:
                found.append({'q': r[b][0], 'branch': b, 'psi': psi,
                              'merit': m, 'fk_error': float(r[b][1])})

    #  4.  One entry per distinct joint-pose, best merit first.
    found.sort(key=lambda s: -s['merit'])
    optima = []
    for s in found:
        if not any(_same_q(s['q'], o['q'], revolute, dedup_tol, w_rot) for o in optima):
            optima.append(s)
    return optima, n_feasible
'''


def write_redundant_top(M, name, free, m_rank, dirname=DIR_NAME):
    '''Write IK_redundant<name>.py.

       M        the arm's mechanism
       name     the robot's name
       free     the free joints, e.g. ['th_4'] or ['th_4', 'th_5']
       m_rank   the Jacobian's generic rank m (the rank gate's)

       Its siblings IK_conditional<name>.py and FK_numeric<name>.py must be
       written too (ik_driver.emit_redundant_outputs).  Returns the path.'''
    ident = py_identifier(name)
    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    free = list(free)
    free_index = [jnames.index(j) for j in free]
    kr = len(free)
    w_rot = float(nik.L_reach(M))
    lo, hi, periodic = zip(*[search_domain(M, j, ndof) for j in free])
    n_grid = N_GRID_1 if kr == 1 else N_GRID_2

    if not os.path.isdir(dirname):
        os.makedirs(dirname)
    path = os.path.join(dirname, f'IK_redundant{name}.py')
    keys = '\n'.join(docstring_lines(path='redundant'))
    with open(path, 'w') as f:
        p = lambda s='': print(s, file=f)
        p(MODULE_HEADER.replace('**WHAT**', f'REDUNDANT-arm inverse kinematics for {name}'))
        p('import os')
        p('import importlib.util')
        p()
        p('_HERE = os.path.dirname(os.path.abspath(__file__))')
        p('''

def _sibling(filename, modname):
    """Load a generated module sitting next to this one, by PATH.

       Robot names are not always python identifiers ('C-Arm'), so the file
       name cannot be an import statement."""
    spec = importlib.util.spec_from_file_location(
        modname, os.path.join(_HERE, filename))
    if spec is None:
        raise ImportError('cannot find %s next to %s' % (filename, __file__))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod
''')
        p(f"cond_ik = _sibling('IK_conditional{name}.py', 'redundant_cond_{ident}')")
        p(f"true_fk = _sibling('FK_numeric{name}.py', 'redundant_fk_{ident}')")
        p(f'''

#############################################################
#
#   READ THIS FIRST.
#
#   {name} is REDUNDANT:  {ndof} joints, but its hand can move in only
#   {m_rank} independent directions, so every end-effector-pose it can
#   reach is reached by infinitely many joint-poses.  IK_conditional{name}.py
#   gives every other joint in closed form in terms of the free joint(s)
#   {', '.join(free)};  any value of them gives an exact answer where a branch
#   exists.
#
#   solve_{ident}(T) chooses the values:  it returns the joint-poses that
#   reach T with the best manipulability (times a joint-limit merit if you
#   pass limits), one per distinct optimum.  ikin_{ident}_given(T, ...) is
#   the closed form itself, for a caller with its own way to choose.
#
#############################################################
''')
        p(f'ROBOT          = {name!r}')
        p('#  Chain order -- what a q vector is, and what comes back.')
        p(f'JOINT_NAMES    = {jnames!r}')
        p(f'NDOF           = {ndof}')
        p('#  The free joints, and their positions in JOINT_NAMES.')
        p(f'FREE_VARIABLES = {free!r}')
        p(f'FREE_INDEX     = {free_index!r}')
        p('#  The rank of the Jacobian:  how many directions the hand can move in.')
        p(f'M_RANK         = {m_rank}')
        p(f'REVOLUTE       = np.array({[bool(M.vv[i] == 1) for i in range(ndof)]!r})')
        p()
        p('#  One L_reach (half the arm stretched out) per radian:  the weight')
        p('#  that puts position and orientation error in comparable units.')
        p(f'W_ROT          = {w_rot!r}')
        p()
        p('#  The range searched for each free joint.  A revolute joint is')
        p('#  periodic:  its whole circle.  A prismatic one has no travel in the')
        p("#  DH table, so its range is a guess (the arm's own lengths);  narrow it")
        p('#  to the real travel if you know it.')
        p(f'SEARCH_LO      = {[float(x) for x in lo]!r}')
        p(f'SEARCH_HI      = {[float(x) for x in hi]!r}')
        p(f'PERIODIC       = {[bool(x) for x in periodic]!r}')
        p('#  Samples per free joint (the grid is N_GRID ** len(FREE_VARIABLES)).')
        p(f'N_GRID         = {n_grid}')
        p('#  A sample is a solution only if FK reproduces T this closely:')
        p('#  a millionth of L_reach.')
        p(f'ACCEPT_TOL     = {1e-6 * w_rot!r}')
        p('#  Two joint-poses closer than this in every joint are one optimum')
        p('#  (radians;  a prismatic joint in units of L_reach).')
        p('DEDUP_TOL      = 1e-5')
        p('SINGULAR_COND  = 1e8')
        p('#  The joint-limit merit is flat over the middle (1 - 2 BETA) of each range.')
        p('BETA           = 0.1')
        p()
        p(POSE_ERROR_CORE)
        p(warning_block_py(('redundant',)))
        p(REDUNDANT_CORE)
        p(f'''

#############################################################
#
#   The robot-specific part.
#
#############################################################

#  The closed form itself:  every branch at the given free-joint values.
ikin_{ident}_given = cond_ik.ikin_{ident}_given


def _scaled_jacobian(q):
    J = np.array(true_fk.jacobian_{ident}(q), dtype=float)
    J[3:] *= W_ROT
    return J


def nullspace_{ident}(q):
    """The analysis of one joint-pose q:

         N               dq/dpsi, NDOF x len(FREE_VARIABLES):  moving the free
                         joints by dpsi and every other joint by N dpsi keeps
                         the hand where it is (J N = 0).  NaN where the free
                         joints are not a usable coordinate (cond_Js infinite).
         cond_J          is the ARM near a singularity:  condition number of
                         its M_RANK independent directions
         cond_Js         are the free joints a good COORDINATE here:
                         condition number of the solved joints' block
         manipulability  Yoshikawa's w, the product of the M_RANK singular
                         values (rotation rows scaled by W_ROT)"""
    J = _scaled_jacobian(q)
    U, S, _ = np.linalg.svd(J)
    Jm = U[:, :M_RANK].T @ J
    solved = [i for i in range(NDOF) if i not in FREE_INDEX]
    N = np.zeros((NDOF, len(FREE_INDEX)))
    N[FREE_INDEX, :] = np.eye(len(FREE_INDEX))
    try:
        N[solved, :] = -np.linalg.solve(Jm[:, solved], Jm[:, FREE_INDEX])
    except np.linalg.LinAlgError:
        N[:] = np.nan
    s_s = np.linalg.svd(Jm[:, solved], compute_uv=False)
    return {{'N': N,
            'cond_J': float(S[0] / S[M_RANK - 1]) if S[M_RANK - 1] > 0 else float('inf'),
            'cond_Js': float(s_s[0] / s_s[-1]) if s_s[-1] > 0 else float('inf'),
            'manipulability': float(np.prod(S[:M_RANK]))}}


def _smootherstep(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (t * (6 * t - 15) + 10)


def merit_{ident}(q, limits=None):
    """What solve_{ident} maximizes:  the manipulability at q, times, when
       limits is given (a list of (low, high) per joint, JOINT_NAMES order),
       a merit that is 1 while every joint is in the middle of its range and
       falls smoothly to 0 at a limit.  A revolute joint is scored at the
       turn of its angle that starts at its low limit."""
    S = np.linalg.svd(_scaled_jacobian(q), compute_uv=False)
    w = float(np.prod(S[:M_RANK]))
    if limits is None:
        return w
    lim = np.asarray(limits, dtype=float)
    u = (wrap_from(q, lim[:, 0], REVOLUTE) - lim[:, 0]) / (lim[:, 1] - lim[:, 0])
    mu = np.minimum(_smootherstep(u / BETA), _smootherstep((1 - u) / BETA))
    return w * float(np.prod(mu))


def solve_{ident}(T, limits=None, n_grid=N_GRID):
    """Goal end-effector-pose T (4x4) -> ONE dict describing every
       joint-pose that reaches it, and the best ones:

         source      'redundant'
         m, kr       the Jacobian's rank, and the number of free joints
         free        FREE_VARIABLES
         ikin_given  ikin_{ident}_given:  the closed form, for your own choice
         nullspace   nullspace_{ident}:  how to move without moving the hand
         merit       what was maximized:  'manipulability', or
                     'manipulability x joint limits'
         optima      one dict per distinct optimum, best first, each with:

{keys}

         warnings    [] (codes for the family as a whole;  each optimum has
                     its own)

       optima is [] when no sample of any branch reached T:  T is out of
       reach, or off the {m_rank}-dimensional set of poses the arm reaches."""
    T = np.asarray(T, dtype=float)
    mfun = (lambda q: merit_{ident}(q, limits))
    found, _ = search_family(T, cond_ik.ikin_{ident}_given, true_fk.fk_{ident},
                             mfun, SEARCH_LO, SEARCH_HI, PERIODIC, n_grid,
                             ACCEPT_TOL, W_ROT, REVOLUTE, DEDUP_TOL)
    #  Revolute joints come back in [-pi, pi), or, when limits is given,
    #  at the turn merit_{ident} scored:  inside the limits when it can be.
    low = -np.pi if limits is None else np.asarray(limits, dtype=float)[:, 0]
    optima = []
    for s in found:
        ns = nullspace_{ident}(s['q'])
        d = {{'q': wrap_from(s['q'], low, REVOLUTE),
             'branch': s['branch'], 'exists': True, 'undefined': [],
             'source': 'redundant', 'alternates': [],
             'fk_error': s['fk_error'], 'cond_J': ns['cond_J'],
             'degenerate': False, 'watch': [], 'warnings': [],
             'psi': np.array(s['psi']), 'merit': s['merit'],
             'cond_Js': ns['cond_Js']}}
        if d['cond_J'] > SINGULAR_COND:
            _warn(d, 'arm_singular')
        optima.append(d)
    return {{'source': 'redundant', 'm': M_RANK, 'kr': len(FREE_VARIABLES),
            'free': list(FREE_VARIABLES), 'ikin_given': cond_ik.ikin_{ident}_given,
            'nullspace': nullspace_{ident},
            'merit': 'manipulability' if limits is None else 'manipulability x joint limits',
            'optima': optima, 'warnings': []}}


#
#    TEST CODE:  a random joint-pose, its T, and what solve() makes of it.
#    The seed is printed;  pass it back to get the same pose again:
#        python3 IK_redundant{name}.py <seed>
#
if __name__ == "__main__":
    import sys
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else int(np.random.SeedSequence().entropy % 100000)
    rng = np.random.default_rng(seed)
    print('seed', seed)
    q0 = np.where(REVOLUTE, rng.uniform(-np.pi, np.pi, NDOF), rng.uniform(-0.5, 0.5, NDOF))
    T = np.asarray(true_fk.fk_{ident}(q0), dtype=float)
    fam = solve_{ident}(T)
    print('joint-pose that made T:', np.round(q0, 4))
    print(len(fam['optima']), 'optima, by', fam['merit'])
    for s in fam['optima']:
        e = pose_error(np.asarray(true_fk.fk_{ident}(s['q']), dtype=float), T, W_ROT)[1]
        print('  q', np.round(s['q'], 4), ' psi', np.round(s['psi'], 4),
              ' merit %.4g  fk_error %.1e  cond_Js %.3g' % (s['merit'], e, s['cond_Js']))
''')
    return path


#####################################################################
#
#   Test code:  the search core on toy arms whose answers are known.
#

import unittest


class TestSolver042(unittest.TestCase):
    '''REDUNDANT_CORE:  grid, pieces, climb, de-duplication.

       The toy arms have every joint rotating about one z axis through the
       origin, so FK(q) is a rotation by the sum of the joints:  m = 1, and
       with n joints there are n - 1 free ones.  The closed form given the
       free joints is q_1 = phi - (the rest), phi = atan2(r_21, r_11).  The
       merits are made up, so the optimum is known exactly.  Milliseconds.'''

    def setUp(self):
        print('\n\n=======  Test the redundant search  =========')
        ns = {'np': np, 'W_ROT': 1.0}
        exec(POSE_ERROR_CORE.replace('from math import', '#'), ns)
        exec(REDUNDANT_CORE, ns)
        self.ns = ns

    def runTest(self):
        self.test_rdA_one_piece_around_the_circle()
        self.test_rdB_optimum_at_the_edge_of_a_piece()
        self.test_rdC_two_pieces_two_optima()
        self.test_rdD_duplicates_merged()
        self.test_rdE_two_free_joints()
        self.test_rdF_pieces_wrap_only_when_periodic()
        self.test_rdG_unreachable_target()
        self.test_rdH_wrap_from()

    @staticmethod
    def rotz(a):
        T = np.eye(4)
        T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
        return T

    def fk(self, q):
        return self.rotz(float(np.sum(q)))

    def run_search(self, branches, merit, kr=1, T=None, n_grid=64):
        T = self.rotz(0.7) if T is None else T
        lo, hi, per = [-np.pi] * kr, [np.pi] * kr, [True] * kr
        return self.ns['search_family'](T, branches, self.fk, merit, lo, hi, per,
                                        n_grid, 1e-9, 1.0,
                                        np.array([True] * (kr + 1)), 1e-6)

    @staticmethod
    def phi(T):
        return np.arctan2(T[1, 0], T[0, 0])

    def test_rdA_one_piece_around_the_circle(self):
        '''Every value of the free joint is a solution:  one piece, wrapping
           around, and the climb lands on the merit's maximum.'''
        br = lambda T, a: [[self.phi(T) - a, a]]
        opt, nf = self.run_search(br, lambda q: np.cos(q[1] - 1.0))
        self.assertEqual(nf, 64)
        self.assertEqual(len(opt), 1)
        self.assertAlmostEqual(opt[0]['psi'][0], 1.0, places=7)
        self.assertAlmostEqual(opt[0]['q'][0], 0.7 - 1.0, places=7)
        self.assertLess(opt[0]['fk_error'], 1e-12)

    def test_rdB_optimum_at_the_edge_of_a_piece(self):
        '''The branch exists only for |psi| < 2, and the merit grows toward
           the edge:  the climb stops at the edge, never outside it.'''
        br = lambda T, a: [[self.phi(T) - a, a] if abs(a) < 2 else [np.nan, np.nan]]
        opt, _ = self.run_search(br, lambda q: q[1])
        self.assertEqual(len(opt), 1)
        self.assertLess(opt[0]['psi'][0], 2.0)
        self.assertGreater(opt[0]['psi'][0], 2.0 - 1e-6)

    def test_rdC_two_pieces_two_optima(self):
        '''The branch exists where sin(2 psi) > 0.3:  two separate intervals,
           each with its own best point (its end nearest psi = 0).'''
        br = lambda T, a: [[self.phi(T) - a, a] if np.sin(2 * a) > 0.3 else [np.nan, np.nan]]
        opt, _ = self.run_search(br, lambda q: np.cos(q[1]))
        self.assertEqual(len(opt), 2)
        #  each optimum is at an end of its interval, where sin(2 psi) = 0.3
        for o in opt:
            self.assertAlmostEqual(np.sin(2 * o['psi'][0]), 0.3, places=5)
        self.assertGreater(opt[0]['merit'], opt[1]['merit'])     # best first

    def test_rdD_duplicates_merged(self):
        '''Two branches that give the same joint-pose are one optimum.'''
        br = lambda T, a: [[self.phi(T) - a, a], [self.phi(T) - a, a]]
        opt, _ = self.run_search(br, lambda q: np.cos(q[1]))
        self.assertEqual(len(opt), 1)

    def test_rdE_two_free_joints(self):
        '''Three joints, two free:  a 2-D grid and climb, to the known
           maximum (0.5, -1).'''
        br = lambda T, a, b: [[self.phi(T) - a - b, a, b]]
        merit = lambda q: np.cos(q[1] - 0.5) + np.cos(q[2] + 1.0)
        opt, nf = self.run_search(br, merit, kr=2, n_grid=32)
        self.assertEqual(nf, 32 * 32)
        self.assertEqual(len(opt), 1)
        self.assertAlmostEqual(opt[0]['psi'][0], 0.5, places=6)
        self.assertAlmostEqual(opt[0]['psi'][1], -1.0, places=6)

    def test_rdF_pieces_wrap_only_when_periodic(self):
        '''True cells at both ends of an axis are one piece on a periodic
           axis and two on a bounded one;  in 2-D, a diagonal is not a
           neighbour.'''
        P = self.ns['_pieces']
        ok = np.array([True, True, False, False, True])
        self.assertEqual(len(P(ok, [True])), 1)
        self.assertEqual(len(P(ok, [False])), 2)
        ok2 = np.array([[True, False], [False, True]])
        self.assertEqual(len(P(ok2, [False, False])), 2)

    def test_rdG_unreachable_target(self):
        '''No sample reproduces T (the toy hand never leaves the origin):
           no optima, and none counted feasible.'''
        T = self.rotz(0.7)
        T[0, 3] = 0.5
        br = lambda T, a: [[self.phi(T) - a, a]]
        opt, nf = self.run_search(br, lambda q: 1.0, T=T)
        self.assertEqual((opt, nf), ([], 0))

    def test_rdH_wrap_from(self):
        '''A revolute joint 2 pi (or 4 pi) off lands at the same angle at or
           above its low end;  a prismatic one is untouched.'''
        W = self.ns['wrap_from']
        rev = np.array([True, True, False])
        q = np.array([0.3 + 2 * np.pi, -0.4 - 4 * np.pi, 5.0])
        w = W(q, np.array([-np.pi, 0.0, -1.0]), rev)
        self.assertTrue(np.allclose(w, [0.3, 2 * np.pi - 0.4, 5.0]))


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver042)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
