#!/usr/bin/python
#
#   degenerate_targets.py --  the generated closed form at DEGENERATE targets
#
#   Random targets never put an exact
#   zero into a closed form, so every other check passes on a formula that is
#   wrong wherever a denominator or both atan2 arguments vanish.  Targets that
#   people actually command hit those zeros:  a tool pointed straight down,
#   joints at round values.  This measures the GENERATED IK_equations<R>.py
#   there, and a reference repair, under the definitions of the plan's §2.1.
#
#       python3 -m scripts.numerical_closed_loop_sol_check Puma --degenerate --keep
#
#   THE GENERATED CODE, NOT THE SYMBOLIC SET.  check_solution_sets evaluates
#   the sympy expressions, and sympy gives atan2(0, 0) = nan and 1/0 = zoo,
#   where the generated python gives atan2(0, 0) = 0 (a wrong, finite angle)
#   and raises ZeroDivisionError.  What a user gets is the latter, so that is
#   what is measured.
#
#   THREE TARGET FAMILIES (§2.1), each built from a GENERATING joint-pose q0,
#   so every target is reachable by construction and q0 is one
#   joint-solution-vector known to exist:
#
#     halfpi  every revolute joint at a multiple of pi/2, prismatic joints at
#             random values;  T = FK(q0) with entries within 1e-12 of 0, +-1
#             snapped to them.
#     axis    the 24 rotations that map base axes onto base axes, at a
#             position the arm reaches:  q0 found by DLS from a random start,
#             T = that exact rotation and position.
#     down    tool z-axis exactly along -z of the base, random yaw, built the
#             same way as axis.
#
#   Axis and down targets are found by DLS on the arm's own FK, so an arm with
#   fewer than 6 joints mostly cannot reach them, and gets few or none.
#
#     random  the CONTROL:  q0 uniform, as every other check uses.  Nothing
#             should be wrong or missing, and the multistart fallback should
#             fire only where a branch genuinely does not exist at T.
#
#   THE COUNTS (§2.1), each "before -> after" the reference repair:
#
#     wrong    returned joint-solution-vectors whose FK misses T by more than
#              TOL, out of those returned
#     missing  REGULAR targets (cond(J) at q0 below SINGULAR_COND) at which q0
#              is not among the returned joint-solution-vectors, mod 2*pi
#     none     ARM-SINGULAR targets with no valid joint-solution-vector at all.
#              q0 is one point of a continuum there, so only "some valid
#              vector" is asked for.
#     raised   targets at which ikin_<R> raised (ZeroDivisionError loses the
#              whole call)
#     postures distinct valid joint-solution-vectors, summed over targets
#
#   AFTER is the generated REPAIRED mode, solve_<R>(T, repair=True) in
#   IK_checked<R>.py:  its slots and their alternates.  Where a robot has no
#   IK_checked module, the REFERENCE REPAIR below stands in:  the same
#   perturb-and-polish of §2.2, written on ikbtbasics.numeric_ik.  Seeds:
#   every finite vector of ikin(T);  ikin at three targets T' moved 1e-7 off
#   T;  ikin at T' = FK(q + 1e-7 r) around every vector found so far.  Each
#   seed is polished by DLS on the true arm, and kept if it reproduces T.
#
#   THE GENERATED MODES ARE ALSO CHECKED (§4 of the plan), and any breach is
#   a failure:
#
#     slots     every mode returns exactly B dicts
#     parity    checked mode's slot b is symbolic mode's row b, NaN only
#               where a guard fired (exists False, or a joint undefined)
#               or the row misses T (misses_target)
#     flagged   every symbolic row that misses T carries a warning, and its
#               checked slot is NaN (a finite checked q always reaches T)
#     unsound   a repaired-mode slot that misses T with no warning, or an
#               alternate that misses T
#     trigger   targets at which repaired mode ran its repair:  on random
#               targets this is the cost, and should be about zero
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import contextlib
import io
import itertools
import os
import time

import numpy as np

import ikbtbasics.numeric_ik as nik

FAMILIES = ('halfpi', 'axis', 'down', 'random')

#  The acceptance tolerance:  max-abs difference between FK(q) and T, the
#  same test numerical_closed_loop_sol_check applies to an evaluated closed
#  form.  Each family's line also reports, in arm units (pose_error with
#  w_rot = L_reach), the largest error accepted and the smallest rejected:  the gap
#  between them is what the tolerance has to fall in.
TOL = 1e-7

#  "Is q0 among the returned vectors", in joint space (mod 2*pi on revolute
#  joints).  The checker's PROBE_TOL.
PROBE_TOL = 1e-5

#  Two valid vectors closer than this are one posture.
DUP_TOL = 1e-6

#  cond(J), rotation rows scaled by L_reach, above which q0 is arm-singular.
#  Measured at the pi/2 targets:  regular ones sit at 2..1e3, singular ones at
#  1e15 and up, with nothing between.
SINGULAR_COND = 1e8

#  How far the repair moves a target or a joint-pose.  1e-7 is far enough
#  that no exact zero survives, near enough that a well-conditioned arm's
#  joint-solution-vectors move by about as much.
PERTURB = 1e-7

#  DLS iterations per seed.  A seed 1e-7 away converges in 2-4.
POLISH_ITER = 30

#  The fallback (§6 of the plan):  random starts, every distinct vector kept.
#  32:  Wachtveitl has up to 4 regular postures at a degenerate target, and
#  16 starts missed one at 2 of 103 targets (seed 0).
MULTISTART = 32
MULTISTART_ITER = 100

SNAP = 1e-12


###############################################################################
#
#    The arm, and its generated closed form in chain order
#

class Arm:
    '''Everything the measurement needs about one robot, built once.

       ikin(T) -> (list of chain-order q arrays, error string or None).  The
       list is the finite vectors the generated ikin_<R> returned;  a NaN
       slot is a branch with no value at T, so it is not a returned vector.
       A raised exception is the error string and an empty list, because the
       call returned nothing.'''

    def __init__(self, name):
        from scripts.numerical_closed_loop_sol_check import (
            load_mechanism, import_generated_ik, GEN_DIR)

        self.name = name
        M = load_mechanism(name)
        self.ndof = M.ndof
        self.fk = nik.fk_callable(M)
        self.jac = nik.jacobian_callable(M)
        self.revolute = np.array([M.vv[r] == 1 for r in range(M.ndof)])
        self.length = nik.L_reach(M)
        self.w_rot = self.length
        jnames = [str(s) for s in nik.joint_symbols(M)]
        fn, cols = import_generated_ik(name)
        self._fn = fn
        self._jcol = [cols.index(j) for j in jnames]
        #  B, the closed form's branch count:  one row appended per branch.
        src = open(os.path.join(GEN_DIR, f'IK_equations{name}.py')).read()
        self.B = src.count('solution_list.append(')
        self.solve = self.accept = None
        path = os.path.join(GEN_DIR, f'IK_checked{name}.py')
        if os.path.exists(path):
            import importlib.util
            from ikbtfunctions.output_python import py_identifier
            spec = importlib.util.spec_from_file_location(f'dg_checked_{py_identifier(name)}', path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            self.solve = getattr(mod, f'solve_{py_identifier(name)}')
            self.accept = mod.ACCEPT_TOL
            self.watch_tol = mod.WATCH_TOL
            self._mod_ok = mod._ok

    def rows(self, T):
        '''All B rows of the generated ikin_<R>, chain order, NaN kept.'''
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf), np.errstate(all='ignore'):
            sols = self._fn(np.matrix(T))
        return [np.array([float(row[k]) for k in self._jcol]) for row in sols]

    def ikin(self, T):
        buf = io.StringIO()
        #  The r_ij of np.matrix(T) are numpy floats, so a division by an
        #  exact zero gives inf or nan with a RuntimeWarning, not a raise.
        #  That IS the behaviour being measured;  the warnings are noise.
        with contextlib.redirect_stdout(buf), np.errstate(all='ignore'):
            try:
                sols = self._fn(np.matrix(T))
            except Exception as e:
                return [], type(e).__name__
        if sols is False:            # a module generated before v3.0.1
            return [], None
        out = []
        for row in sols:
            q = np.array([float(row[k]) for k in self._jcol])
            if np.all(np.isfinite(q)):   # a NaN slot is not a returned vector
                out.append(q)
        return out, None

    def T(self, q):
        return np.asarray(self.fk(q), dtype=float)

    def fk_err(self, q, T):
        '''How far FK(q) is from T, in meters:  pose_error()'s metric with
           w_rot = L_reach, as in numerical_closed_loop_sol_check.fk_miss().
           inf when q is not finite.'''
        if not np.all(np.isfinite(q)):
            return np.inf
        Tq = self.T(q)
        if not np.all(np.isfinite(Tq)):
            return np.inf
        return nik.pose_error(Tq, T, self.w_rot)[1]

    def cond(self, q):
        '''cond(J) in the base frame, rotation rows scaled by w_rot, over the
           min(n, 6) singular values.'''
        J = nik.jacobian_base(self.T(q), self.jac(q))
        J = np.diag([1, 1, 1, self.w_rot, self.w_rot, self.w_rot]) @ J
        s = np.linalg.svd(J, compute_uv=False)
        return float(s[0] / s[-1]) if s[-1] > 0 else np.inf

    def same(self, qa, qb):
        d = np.asarray(qa) - np.asarray(qb)
        d = np.where(self.revolute, (d + np.pi) % (2 * np.pi) - np.pi, d)
        return bool(np.all(np.abs(d) < DUP_TOL))

    def near(self, qa, qb, tol=1e-4):
        d = np.asarray(qa) - np.asarray(qb)
        d = np.where(self.revolute, (d + np.pi) % (2 * np.pi) - np.pi, d)
        return bool(np.all(np.abs(d) < tol))

    def has(self, qs, q0):
        for q in qs:
            d = np.asarray(q) - np.asarray(q0)
            d = np.where(self.revolute, (d + np.pi) % (2 * np.pi) - np.pi, d)
            if np.all(np.abs(d) < PROBE_TOL):
                return True
        return False


###############################################################################
#
#    The three target families.  Each target is (family, T, q0).
#

def snap(T):
    T = np.array(T, dtype=float)
    for v in (0.0, 1.0, -1.0):
        T[np.abs(T - v) < SNAP] = v
    return T


def halfpi_targets(arm, n, rng):
    out = []
    for _ in range(n):
        q0 = np.where(arm.revolute,
                      rng.integers(-1, 3, arm.ndof) * (np.pi / 2),
                      rng.uniform(-1, 1, arm.ndof) * arm.length)
        out.append(('halfpi', snap(arm.T(q0)), q0))
    return out


def random_targets(arm, n, rng):
    out = []
    for _ in range(n):
        q0 = np.where(arm.revolute, rng.uniform(-np.pi, np.pi, arm.ndof),
                      rng.uniform(-1, 1, arm.ndof) * arm.length)
        out.append(('random', arm.T(q0), q0))
    return out


def axis_rotations():
    '''The 24 proper rotations whose columns are signed base axes.'''
    rots = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for c, (r, s) in enumerate(zip(perm, signs)):
                R[r, c] = s
            if np.linalg.det(R) > 0:
                rots.append(R)
    return rots


def reach(arm, R, rng, starts=8):
    '''A joint-pose whose FK has rotation exactly R, at a position the arm
       reaches, or None.  Position from a random joint-pose;  then DLS from
       there to (R, p).  Returns (T, q0) with T holding R and p exactly.'''
    for _ in range(starts):
        qs = np.where(arm.revolute, rng.uniform(-np.pi, np.pi, arm.ndof),
                      rng.uniform(-1, 1, arm.ndof) * arm.length)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = arm.T(qs)[:3, 3]
        r = nik.solve_numeric(arm.fk, arm.jac, qs, T, w_rot=arm.w_rot,
                              tol=1e-14, max_iter=200)
        if arm.fk_err(r['q'], T) < 1e-12:
            return T, r['q']
    return None


def axis_targets(arm, per_rot, rng):
    out, missed = [], 0
    for R in axis_rotations():
        for _ in range(per_rot):
            got = reach(arm, R, rng)
            if got is None:
                missed += 1
            else:
                out.append(('axis', got[0], got[1]))
    return out, missed


def down_targets(arm, n, rng):
    out, missed = [], 0
    for _ in range(n):
        yaw = rng.uniform(-np.pi, np.pi)
        c, s = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])
        got = reach(arm, R, rng)
        if got is None:
            missed += 1
        else:
            out.append(('down', got[0], got[1]))
    return out, missed


###############################################################################
#
#    The reference repair (§2.2)
#

def perturb_T(T, rng, eps=PERTURB):
    '''T turned by eps about a random axis and moved by eps.'''
    a = rng.normal(size=3)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    Rp = np.eye(3) + np.sin(eps) * K + (1 - np.cos(eps)) * K @ K
    Tp = np.array(T, dtype=float)
    Tp[:3, :3] = Rp @ Tp[:3, :3]
    d = rng.normal(size=3)
    Tp[:3, 3] += eps * d / np.linalg.norm(d)
    return Tp


def repair(arm, T, rng, first=None, trouble=True):
    '''Every valid joint-solution-vector the seeds of §2.2 polish to.

       trouble:  the call at T raised, returned a wrong vector, or returned
       fewer valid vectors than the closed form has branches.  It turns on
       the multistart fallback.'''

    def polish(seeds, found):
        new = 0
        for q in seeds:
            if not np.all(np.isfinite(q)):
                continue
            #  A seed next to a vector already found polishes onto it.
            if any(arm.near(q, f) for f in found):
                continue
            r = nik.solve_numeric(arm.fk, arm.jac, q, T, w_rot=arm.w_rot,
                                  tol=1e-12, max_iter=POLISH_ITER)
            qq = r['q']
            if arm.fk_err(qq, T) < TOL and not any(arm.same(qq, f) for f in found):
                found.append(qq)
                new += 1
        return new

    found = []
    seeds = list(first) if first is not None else arm.ikin(T)[0]
    for _ in range(3):
        seeds += arm.ikin(perturb_T(T, rng))[0]
    polish(seeds, found)

    #  THE FALLBACK (§6 of the plan):  a DLS multistart on the true arm,
    #  keeping every distinct vector, when the call at T was in trouble.  An
    #  arm with n < 6 needs it.  T' moved off T is off the set such an arm
    #  reaches, where its closed form, built from a subset of the equations,
    #  returns vectors that miss T by O(1):  source 2 gives no usable seed.
    #  And at a degenerate T it can have several regular postures where
    #  its closed form has one branch (B = 1 on Wachtveitl, Sims11, Palm13),
    #  each on its own sheet, which source 3 cannot cross.
    if trouble or not found:
        for _ in range(MULTISTART):
            q = np.where(arm.revolute, rng.uniform(-np.pi, np.pi, arm.ndof),
                         rng.uniform(-1, 1, arm.ndof) * arm.length)
            r = nik.solve_numeric(arm.fk, arm.jac, q, T, w_rot=arm.w_rot,
                                  tol=1e-12, max_iter=MULTISTART_ITER)
            qq = r['q']
            if arm.fk_err(qq, T) < TOL and not any(arm.same(qq, f) for f in found):
                found.append(qq)

    #  Around every vector found so far, at a target reachable by construction.
    #  Where two branches meet at T a perturbed TARGET can land on the side
    #  where one does not exist;  a perturbed JOINT-POSE cannot.  Not around
    #  an arm-singular vector:  it is one point of a continuum, and every
    #  perturbation finds another point of it.
    done = 0
    for _ in range(3):
        todo = [q for q in found[done:] if arm.cond(q) < SINGULAR_COND]
        done = len(found)
        if not todo:
            break
        more = []
        for q in todo:
            more += arm.ikin(arm.T(q + PERTURB * rng.normal(size=arm.ndof)))[0]
        if not polish(more, found):
            break
    return found


###############################################################################
#
#    The measurement
#

def blank():
    return {'targets': 0, 'singular': 0, 'unreached': 0, 'raised': 0,
            'returned': 0, 'wrong': 0, 'missing': 0, 'none': 0,
            'postures': 0, 'trouble': 0,
            'slots': 0, 'parity': 0, 'flagged': 0, 'unsound': 0,
            'trigger': 0, 'ms_checked': 0.0, 'ms_repaired': 0.0, 'ms_max': 0.0,
            'r_missing': 0, 'r_none': 0, 'r_postures': 0,
            'regular': 0, 'ok_max': 0.0, 'bad_min': np.inf, 'examples': []}


def measure_target(arm, fam, T, q0, rng, c):
    singular = arm.cond(q0) > SINGULAR_COND
    c['targets'] += 1
    c['singular'] += singular
    c['regular'] += not singular

    sols, raised = arm.ikin(T)
    c['raised'] += raised is not None
    c['returned'] += len(sols)
    valid, n_ok = [], 0
    for q in sols:
        e = arm.fk_err(q, T)
        m = (nik.pose_error(arm.T(q), T, w_rot=arm.w_rot)[1]
             if np.isfinite(e) else np.inf)
        if e < TOL:
            n_ok += 1
            c['ok_max'] = max(c['ok_max'], m)
            if not any(arm.same(q, v) for v in valid):
                valid.append(q)
        else:
            c['wrong'] += 1
            c['bad_min'] = min(c['bad_min'], m)
    trouble = raised is not None or n_ok < len(sols) or len(valid) < arm.B
    c['trouble'] += trouble
    if arm.solve is None:
        fixed = repair(arm, T, rng, first=sols, trouble=trouble)
    else:
        fixed = check_generated(arm, T, c)

    #  Postures on regular targets only:  at a singular one they are points
    #  of a continuum, and how many is how many the seeds happened to hit.
    if not singular:
        c['postures'] += len(valid)
        c['r_postures'] += len(fixed)

    if singular:
        c['none'] += not valid
        c['r_none'] += not fixed
    else:
        lost = not arm.has(valid, q0)
        c['missing'] += lost
        c['r_missing'] += not arm.has(fixed, q0)
        if lost and len(c['examples']) < 3:
            c['examples'].append((q0, len(sols), len(sols) - len(valid), raised))


def check_generated(arm, T, c):
    '''The generated checked and repaired modes at T, against the rules of
       §4;  returns repaired mode's valid vectors, distinct.'''
    rows = arm.rows(T)
    t0 = time.time()
    checked = arm.solve(T)
    t1 = time.time()
    repaired = arm.solve(T, repair=True)
    t2 = time.time()
    c['ms_checked'] += 1e3 * (t1 - t0)
    c['ms_repaired'] += 1e3 * (t2 - t1)
    c['ms_max'] = max(c['ms_max'], 1e3 * (t2 - t1))

    c['slots'] += not (len(rows) == len(checked) == len(repaired) == arm.B)
    for b, (r, s) in enumerate(zip(rows, checked)):
        q = s['q']
        if np.all(np.isfinite(q)):
            scale = 1e-9 * max(1.0, float(np.max(np.abs(r))))
            c['parity'] += not (np.all(np.isfinite(r))
                                and np.max(np.abs(q - r)) < scale)
        else:
            #  NaN needs a reason:  no branch, an undefined joint, or a miss
            c['parity'] += (s['exists'] and not s['undefined']
                            and 'misses_target' not in s['warnings'])
        if np.all(np.isfinite(r)) and arm.fk_err(r, T) >= TOL:
            c['flagged'] += not s['warnings'] or bool(np.all(np.isfinite(q)))

    c['trigger'] += any(s['degenerate'] for s in checked) or \
        not any(arm._mod_ok(s['q'], T) for s in checked)
    out = []
    for s in repaired:
        for v in [s] + s['alternates']:
            q = v['q']
            if not np.all(np.isfinite(q)):
                continue
            if not arm._mod_ok(q, T):
                #  A slot that misses T is NaN (misses_target), so a finite
                #  one here is unsound;  an alternate exists only because it
                #  reproduced T.
                c['unsound'] += v is not s or not v['warnings']
            elif not any(arm.same(q, f) for f in out):
                out.append(q)
    return out


def measure(name, n_halfpi=80, per_rot=2, n_down=40, seed=0,
            families=FAMILIES):
    '''Measure robot `name`'s generated closed form on the three families.
       Returns {family: counts}.'''
    rng = np.random.default_rng(seed)
    arm = Arm(name)
    out = {}
    for fam in families:
        c = blank()
        t0 = time.time()
        if fam == 'halfpi':
            targets = halfpi_targets(arm, n_halfpi, rng)
        elif fam == 'axis':
            targets, c['unreached'] = axis_targets(arm, per_rot, rng)
        elif fam == 'down':
            targets, c['unreached'] = down_targets(arm, n_down, rng)
        else:
            targets = random_targets(arm, n_halfpi, rng)
        for _, T, q0 in targets:
            measure_target(arm, fam, T, q0, rng, c)
        c['seconds'] = time.time() - t0
        out[fam] = c
    return arm, out


def report(name, arm, res):
    '''One block of lines per robot:  "a -> b" is before and after repair.'''
    lines = [f'  {name}  (n = {arm.ndof}, B = {arm.B}, w_rot = {arm.w_rot:.4g})']
    for fam, c in res.items():
        if c['targets'] == 0:
            lines.append(f'    {fam:<7} no targets ({c["unreached"]} not reached)')
            continue
        bits = [f'{c["targets"]} targets ({c["singular"]} singular)',
                f'wrong {c["wrong"]}/{c["returned"]} -> 0',
                f'missing {c["missing"]} -> {c["r_missing"]} of {c["regular"]}']
        if c['singular']:
            bits.append(f'none {c["none"]} -> {c["r_none"]} of {c["singular"]}')
        if c['raised']:
            bits.append(f'raised {c["raised"]}')
        if arm.solve is not None:
            bits.append(f'repair ran at {c["trigger"]}')
            bits.append(f'{c["ms_checked"] / c["targets"]:.1f} / '
                        f'{c["ms_repaired"] / c["targets"]:.1f} ms '
                        f'(max {c["ms_max"]:.0f}) checked / repaired')
            for k in ('slots', 'parity', 'flagged', 'unsound'):
                if c[k]:
                    bits.append(f'{k} {c[k]}')
        else:
            bits.append(f'multistart at {c["trouble"]}')
        bits.append(f'postures {c["postures"]} -> {c["r_postures"]} (regular)')
        bits.append(f'err accepted <= {c["ok_max"]:.1e}, rejected >= {c["bad_min"]:.1e}')
        if c['unreached']:
            bits.append(f'{c["unreached"]} not reached')
        bits.append(f'{c["seconds"]:.1f} s')
        lines.append(f'    {fam:<7} ' + ',  '.join(bits))
        for q0, nret, nwrong, raised in c['examples']:
            qs = ', '.join(f'{x:.4g}' for x in q0)
            why = f'raised {raised}' if raised else f'{nret} returned, {nwrong} wrong'
            lines.append(f'              q0 missing: [{qs}]  ({why})')
    return lines


def failures(res):
    '''What repair still fails to do:  the S1 requirements of §4.'''
    bad = []
    for fam, c in res.items():
        if c['r_missing']:
            bad.append(f'{fam}: q0 missing after repair at {c["r_missing"]} target(s)')
        if c['r_none']:
            bad.append(f'{fam}: no valid vector after repair at {c["r_none"]} '
                       f'singular target(s)')
        if c['slots']:
            bad.append(f'{fam}: a mode did not return B dicts at {c["slots"]} target(s)')
        if c['parity']:
            bad.append(f'{fam}: checked mode differs from symbolic mode in {c["parity"]} slot(s)')
        if c['flagged']:
            bad.append(f'{fam}: {c["flagged"]} wrong symbolic vector(s) carry no warning')
        if c['unsound']:
            bad.append(f'{fam}: {c["unsound"]} repaired-mode vector(s) miss T unflagged')
    return bad
