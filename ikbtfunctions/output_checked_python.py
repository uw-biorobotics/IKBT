#!/usr/bin/python
#
#   output_checked_python.py --  IK_checked<Robot>.py:  the CHECKED and
#                                REPAIRED IK modes of a symbolic solve
#
#   IKdocs/degeneracy_fix_plan.md §3.  A closed form can break where the arm
#   is fine:  a denominator vanishes, or both atan2 arguments do (Diankov
#   2010, §4.1, "degenerate cases").  IK_equations<Robot>.py (symbolic mode)
#   returns what the formula gives there.  This module writes its partner:
#
#       solve_<R>(T)               checked mode:  the same B branches, each a
#                                  dict saying how far to trust it
#       solve_<R>(T, repair=True)  repaired mode:  wrong or undefined
#                                  branches at a degenerate target replaced
#                                  by perturb-and-polish on the true arm
#       closest_<R>(T)             the nearest end-effector-pose the arm
#                                  reaches, for a T it cannot:  damped least
#                                  squares from the real part of each branch
#                                  (IKdocs/manip_subspace.md section 3)
#
#   ITS OWN COPY OF THE CLOSED FORM, from the same sympy expressions in the
#   same run as IK_equations<Robot>.py, so the two cannot drift apart.  In it
#   every form that can degenerate goes through a GUARD that also records a
#   WATCH VALUE, its distance from the degenerate condition:
#
#       x / D          x / den_w(D)    |D| / scale(D)
#       atan2(y, x)    atan2_w(y, x)   hypot(y, x) / scale
#       acos(a)        acos_w(a)       1 - a^2        (two branches meet)
#       asin(a)        asin_w(a)       1 - a^2
#       sqrt(u)        sqrt_w(u)       u / scale(u)   (two branches meet)
#
#   THE SCALE IS A NUMBER FIXED AT CODEGEN:  the largest the expression can
#   be, from |r_ij| <= 1, |P| <= L, |sin|, |cos| <= 1 and the parameter
#   values.  Rounding error in the expression is about eps times that, so
#   value/scale is the relative precision left:  1e-16/(value/scale) is the
#   size of the digits lost.  A value below WATCH_TOL marks the branch
#   DEGENERATE.  An exact zero gives NaN (undefined), where symbolic mode
#   gives atan2(0, 0) = 0 or inf.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os
import re

import sympy as sp

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_python import py_identifier
from ikbtfunctions.output_numeric_common import (DIR_NAME, MODULE_HEADER,
                                                 POSE_ERROR_CORE)
from ikbtfunctions.output_hybrid_python import DLS_CORE
from ikbtfunctions.solution_keys import docstring_lines, warning_block_py

#  The accept tolerance, relative to the arm's length scale L:  a
#  joint-solution-vector is right if its pose_error metric < ACCEPT_REL * L.
#  Measured in stage S1a over 26 robots and four target families:  accepted
#  errors at most 5.7e-8 L, rejected ones at least 6e-4 L.
ACCEPT_REL = 1e-6

#  The damped-least-squares budget of one closest() seed, in both languages.
#  Why it is this large:  the comment above it in CLOSEST_CORE.
CLOSEST_ITER = 1000

#  A watch value below this marks a branch degenerate.  The digits lost are
#  about 1e-16 / value, so at 1e-8 a branch is still good to about 1e-8,
#  well inside ACCEPT_REL.
WATCH_TOL = 1e-8


class den_w(sp.Function):
    '''D itself, as a denominator, recording |D|/scale.'''


class atan2_w(sp.Function):
    '''atan2(y, x), recording hypot(y, x)/scale.'''


class acos_w(sp.Function):
    '''acos(a), recording 1 - a^2.'''


class asin_w(sp.Function):
    '''asin(a), recording 1 - a^2.'''


class sqrt_w(sp.Function):
    '''sqrt(u), recording u/scale.'''


GUARD_CLASSES = (den_w, atan2_w, acos_w, asin_w, sqrt_w)

W = sp.Symbol('_w')                # the watch array, inside the generated code

RIJ = {f'r_{i}{j}' for i in (1, 2, 3) for j in (1, 2, 3)}
POS = {'Px', 'Py', 'Pz'}


class WatchCatalog:
    '''Every watch value of one closed form:  rewrite() swaps the guards into
       a right-hand side and appends one entry per guard.'''

    def __init__(self, pvals, length, prismatic, known=None):
        self.pvals = pvals            # {name: float}
        self.length = length          # L
        self.prismatic = prismatic    # joint names that are prismatic
        self.known = known            # the one-variable path's assumed joint, an input
        self.entries = []             # dicts: variable, form, condition, scale

    #  The largest |e| can be.  Rounding error in e is about eps times this.
    def mag(self, e):
        if e.is_Number or isinstance(e, sp.NumberSymbol):
            return abs(float(e))
        if e.is_Symbol:
            n = str(e)
            if n in RIJ:
                return 1.0
            if n in POS:
                return self.length
            if n in self.pvals:
                return abs(self.pvals[n])
            if n == self.known:
                return self.length if n in self.prismatic else float(sp.pi)
            m = re.match(r'(.*)v\d+$', n)          # a version:  th_2v1, d_1v1
            if m:
                return self.length if m.group(1) in self.prismatic else float(sp.pi)
            return 1.0
        if e.is_Add:
            return sum(self.mag(a) for a in e.args)
        if e.is_Mul:
            p = 1.0
            for a in e.args:
                p *= self.mag(a)
            return p
        if e.is_Pow and e.exp.is_Number:
            b = self.mag(e.base)
            return b ** float(e.exp) if b > 0 else 1.0
        if isinstance(e, (sp.sin, sp.cos)):
            return 1.0
        if isinstance(e, (sp.atan2, sp.atan, sp.acos, sp.asin)):
            return float(sp.pi)
        if isinstance(e, sp.Abs):
            return self.mag(e.args[0])
        if isinstance(e, den_w):
            return self.mag(e.args[0])
        if isinstance(e, sqrt_w):
            return self.mag(e.args[0]) ** 0.5
        if isinstance(e, (atan2_w, acos_w, asin_w)):
            return float(sp.pi)
        return 1.0

    def constant(self, e):
        '''No joint and no element of T in it:  nothing to watch.'''
        return all(str(s) in self.pvals for s in e.free_symbols)

    def add(self, variable, form, condition, scale, watched):
        '''One watch value;  watched is the expression it measures, whose
           symbols psi_dependent() reads.'''
        self.entries.append({'variable': variable, 'form': form,
                             'condition': condition,
                             'scale': scale if scale > 0 else 1.0,
                             'symbols': sorted(str(x) for x in watched.free_symbols)})
        return sp.Integer(len(self.entries) - 1)

    def rewrite(self, e, variable):
        '''e with every watchable form swapped for its guard;  the new
           entries' indices are returned too.'''
        first = len(self.entries)
        out = self._rw(sp.sympify(e), variable)
        return out, list(range(first, len(self.entries)))

    def _rw(self, e, v):
        if e.is_Atom:
            return e
        #  Bottom up:  the arguments first, so an inner guard is recorded and
        #  the outer one's scale sees it.
        if e.is_Pow and e.exp.is_Rational and e.exp.q in (1, 2) \
                and not self.constant(e.base):
            b = self._rw(e.base, v)
            p, q = int(e.exp.p), int(e.exp.q)
            if q == 2:                                  # a square root
                k = self.add(v, 'sqrt', f'{e.base} = 0', self.mag(e.base), e.base)
                b = sqrt_w(b, W, k)
            if p < 0:                                   # a denominator
                #  x / den_w(D), never x * (1/D):  the printer writes it as
                #  the same division IK_equations does, so the two modes
                #  agree to the last bit, which matters exactly where a
                #  degenerate condition amplifies rounding.
                k = self.add(v, 'denominator', f'{e.base} = 0',
                             self.mag(e.base) ** (1.0 / q) if q == 2
                             else self.mag(e.base), e.base)
                b = den_w(b, W, k)
            return b ** p if p != 1 else b
        args = [self._rw(a, v) for a in e.args]
        if isinstance(e, sp.atan2) and not self.constant(e):
            y, x = e.args
            k = self.add(v, 'atan2', f'{y} = 0 and {x} = 0',
                         max(self.mag(y), self.mag(x)), e)
            return atan2_w(args[0], args[1], W, k)
        if isinstance(e, (sp.acos, sp.asin)) and not self.constant(e):
            nm = 'acos' if isinstance(e, sp.acos) else 'asin'
            k = self.add(v, nm, f'{e.args[0]} = +-1', 1.0, e.args[0])
            return (acos_w if nm == 'acos' else asin_w)(args[0], W, k)
        return e.func(*args)


#  The guards and the guarded closed form's helpers, emitted verbatim.
GUARDS = '''
#############################################################
#
#   The guards.  Each computes its function and records, in w[k], how far
#   its argument is from the degenerate condition, relative to SCALE[k].
#   An exact zero gives NaN -- the formula is undefined there -- where the
#   unguarded closed form in IK_equations gives 0 or inf.
#
#############################################################


def den_w(D, w, k):
    w[k] = abs(D) / SCALE[k]
    return D if D != 0 else float('nan')


def atan2_w(y, x, w, k):
    w[k] = hypot(y, x) / SCALE[k]
    return atan2(y, x) if (y != 0 or x != 0) else float('nan')


def acos_w(a, w, k):
    w[k] = 1.0 - a * a          # negative:  out of range, no such branch
    return acos(a) if -1.0 <= a <= 1.0 else float('nan')


def asin_w(a, w, k):
    w[k] = 1.0 - a * a
    return asin(a) if -1.0 <= a <= 1.0 else float('nan')


def sqrt_w(u, w, k):
    w[k] = u / SCALE[k]         # negative:  no such branch
    return sqrt(u) if u >= 0.0 else float('nan')


def acos_dc(x):
    return acos(x) if -1.0 <= x <= 1.0 else float('nan')


def asin_dc(x):
    return asin(x) if -1.0 <= x <= 1.0 else float('nan')


def sqrt_dc(x):
    return sqrt(x) if x >= 0.0 else float('nan')
'''


#  The check and the repair, emitted verbatim.  **IDENT** is the robot.
SOLVE_CORE = '''
#############################################################
#
#   Checked and repaired modes
#
#############################################################

_DOMAIN = ('acos', 'asin', 'sqrt')


def _wrap(d):
    d = np.asarray(d, dtype=float)
    return np.where(REVOLUTE, (d + np.pi) % (2 * np.pi) - np.pi, d)


def _same(qa, qb, tol=1e-6):
    return bool(np.all(np.abs(_wrap(np.asarray(qa) - np.asarray(qb))) < tol))


def _finite(q):
    return bool(np.all(np.isfinite(q)))


def _fk_error(q, T):
    if not _finite(q):
        return float('nan')
    Tq = fk_**IDENT**(q)
    if not np.all(np.isfinite(Tq)):
        return float('nan')
    return pose_error(Tq, T, w_rot=W_ROT)[1]


def _ok(q, T):
    e = _fk_error(q, T)
    return e == e and e < ACCEPT_TOL


def _cond(q):
    return cond_**IDENT**(q) if _finite(q) else float('nan')


def _slot(T, b, q, w):
    """One branch of the guarded closed form, as a dict."""
    watched = [(k, w[k]) for k in SLOT_WATCHES[b]]
    exists = not any(WATCHES[k][1] in _DOMAIN and v < 0 for k, v in watched)
    q = np.asarray(q, dtype=float)
    if not exists:
        q = np.full(NDOF, np.nan)
    near = [{'variable': WATCHES[k][0], 'form': WATCHES[k][1],
             'condition': WATCHES[k][2], 'value': float(v)}
            for k, v in watched if v == v and abs(v) < WATCH_TOL]
    s = {'q': q, 'branch': b, 'exists': exists,
         'undefined': [n for n, x in zip(JOINT_NAMES, q)
                       if exists and not np.isfinite(x)],
         'source': 'symbolic', 'alternates': [],
         'fk_error': _fk_error(q, T), 'cond_J': _cond(q),
         'degenerate': bool(near), 'watch': near, 'warnings': []}
    _annotate(s)
    return s


def _annotate(s, repair=None):
    """The warning codes of one dict, from its other keys;  repair is the
       code saying how repair found q, if it did."""
    s['warnings'] = []
    if repair:
        _warn(s, repair)
    if s['watch']:
        _warn(s, 'degenerate')
    if s['undefined']:
        _warn(s, 'undefined')
    e = s['fk_error']
    if s['exists'] and not s['undefined'] and not (e < ACCEPT_TOL):
        _warn(s, 'fk_check_failed')
    if s['cond_J'] > SINGULAR_COND:
        _warn(s, 'arm_singular')


def _perturb_T(T, rng, eps):
    a = rng.normal(size=3)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    Rp = np.eye(3) + np.sin(eps) * K + (1 - np.cos(eps)) * K @ K
    Tp = np.array(T, dtype=float)
    Tp[:3, :3] = Rp @ Tp[:3, :3]
    d = rng.normal(size=3)
    Tp[:3, 3] += eps * d / np.linalg.norm(d)
    return Tp


def _rows(T):
    with np.errstate(all='ignore'):
        return _ikin_dc_**IDENT**(T)[0]


def _random_q(rng):
    return np.where(REVOLUTE, rng.uniform(-np.pi, np.pi, NDOF),
                    rng.uniform(-1, 1, NDOF) * LENGTH)


def _special_seeds(T, slots, w, moved):
    """(q, branch) seeds from every special case whose conditions T is on
       or near (a watch value in its list below WATCH_TOL).

       A SPECIAL ROW FILLS A SLOT ITS CONDITION BROKE:  one whose watch value
       for that condition is below WATCH_TOL and whose own vector fails the
       FK check (or is undefined).  Rows and broken slots are paired one to
       one, nearest first, by the slot's rows at targets moved PERTURB off T
       (`moved`, (q, branch) pairs) and its own vector;  a row left over
       goes to the nearest broken slot, as an alternate.  Slots the
       condition did not break are right already and are not offered."""
    seeds = []
    for (subs, ks, _), fn in zip(SPECIAL, _SPECIAL_FNS):
        near = {k for k in ks if w[k] == w[k] and abs(w[k]) < WATCH_TOL}
        if not near:
            continue
        broken = [s['branch'] for s in slots
                  if set(SLOT_WATCHES[s['branch']]) & near and not _ok(s['q'], T)]
        if not broken:
            continue
        with np.errstate(all='ignore'):
            rows = [np.asarray(q, dtype=float) for q in fn(T)]
        rows = [q for q in rows if _finite(q)]

        def dist(q, b):
            refs = [r for r, bb in moved if bb == b and _finite(r)]
            refs += [s['q'] for s in slots if s['branch'] == b and _finite(s['q'])]
            return min((float(np.max(np.abs(_wrap(q - r)))) for r in refs),
                       default=np.inf)

        pairs = sorted((dist(q, b), i, b) for i, q in enumerate(rows) for b in broken)
        used_r, used_b = set(), set()
        for _, i, b in pairs:
            if i not in used_r and b not in used_b:
                seeds.append((rows[i], b))
                used_r.add(i)
                used_b.add(b)
        for i, q in enumerate(rows):
            if i not in used_r:
                seeds.append((q, min(broken, key=lambda b: dist(q, b))))
    return seeds


def _repair(T, slots, w):
    """Perturb-and-polish (degeneracy_fix_plan.md §2.2):  every valid
       joint-solution-vector the seeds polish to, each with the branch that
       seeded it and where it came from ('special' or 'repaired').  The
       special cases' rows go first (redundancy_design.md §4.7).
       Deterministic:  the random numbers restart every call."""
    rng = np.random.default_rng(0)
    found = []                             # (q, branch, iterations, origin)

    def polish(seeds, iters, origin='repaired'):
        new = 0
        for q, b in seeds:
            if not _finite(q):
                continue
            #  A seed next to a vector already found polishes onto it.
            if any(_same(q, f[0], 1e-4) for f in found):
                continue
            r = solve_numeric(fk_**IDENT**, jacobian_**IDENT**, q, T,
                              w_rot=W_ROT, tol=POLISH_TOL, max_iter=iters)
            if _ok(r['q'], T) and not any(_same(r['q'], f[0]) for f in found):
                found.append((r['q'], b, r['iterations'], origin))
                new += 1
        return new

    #  The closed form at three targets moved PERTURB off T, where the
    #  condition no longer holds:  seeds, and what says which branch a
    #  special case's row is.
    moved = []
    for _ in range(3):
        moved += [(np.asarray(q, float), b)
                  for b, q in enumerate(_rows(_perturb_T(T, rng, PERTURB)))]

    #  0. the special cases, exact on their conditions
    polish(_special_seeds(T, slots, w, moved), POLISH_ITER, 'special')

    #  1. every finite vector at T, wrong ones included;  2. the moved rows.
    seeds = [(s['q'], s['branch']) for s in slots] + moved
    polish(seeds, POLISH_ITER)

    #  The fallback:  a DLS multistart on the true arm, when the call at T
    #  was in trouble.  An arm with fewer than six joints needs it:  a
    #  target moved off T is off the set it reaches, so source 2 gives no
    #  usable seed;  and at a degenerate T it can have more postures than
    #  branches.  A find is credited to the branch of the nearest seed.
    trouble = any(s['exists'] and not _ok(s['q'], T) for s in slots) or \\
        len([s for s in slots if _ok(s['q'], T)]) < B
    if trouble or not found:
        for _ in range(MULTISTART):
            r = solve_numeric(fk_**IDENT**, jacobian_**IDENT**, _random_q(rng), T,
                              w_rot=W_ROT, tol=POLISH_TOL, max_iter=MULTISTART_ITER)
            if _ok(r['q'], T) and not any(_same(r['q'], f[0]) for f in found):
                d = [np.max(np.abs(_wrap(r['q'] - q))) if _finite(q) else np.inf
                     for q, _ in seeds]
                found.append((r['q'], seeds[int(np.argmin(d))][1], r['iterations'],
                              'repaired'))

    #  3. around every regular vector found, at T' = FK(q + PERTURB r),
    #  reachable by construction:  where two branches meet at T, a moved
    #  TARGET can land where one does not exist;  a moved JOINT-POSE cannot.
    done = 0
    for _ in range(3):
        todo = [(f[0], f[1]) for f in found[done:] if _cond(f[0]) < SINGULAR_COND]
        done = len(found)
        more = []
        for q, _ in todo:
            Tq = fk_**IDENT**(q + PERTURB * rng.normal(size=NDOF))
            more += [(np.asarray(qq, float), bb) for bb, qq in enumerate(_rows(Tq))]
        if not more or not polish(more, POLISH_ITER):
            break
    return found


def _place(T, slots, found):
    """Each polished vector into the slot of the branch that seeded it:
       the best replaces a slot whose own vector is wrong or undefined, the
       rest go into that slot's alternates."""
    for s in slots:
        mine = [(q, it, o) for q, b, it, o in found if b == s['branch']]
        keep = _ok(s['q'], T)
        if not keep and mine:
            ref = s['q']
            if _finite(ref):
                mine.sort(key=lambda m: float(np.max(np.abs(_wrap(m[0] - ref)))))
            q, it, o = mine.pop(0)
            if o == 'special':
                why = 'special_case'
            else:
                why = 'repaired_wrong' if _finite(ref) else 'repaired_undefined'
            s.update({'q': q, 'exists': True, 'undefined': [],
                      'source': o,
                      'fk_error': _fk_error(q, T), 'cond_J': _cond(q)})
            _annotate(s, why)
        for q, it, o in mine:
            if keep and _same(q, s['q']):
                continue
            a = {'q': q, 'branch': s['branch'], 'exists': True, 'undefined': [],
                 'source': o, 'alternates': [],
                 'fk_error': _fk_error(q, T), 'cond_J': _cond(q),
                 'degenerate': False, 'watch': [], 'warnings': []}
            _annotate(a, 'special_case' if o == 'special' else 'repaired_alternate')
            s['alternates'].append(a)


def solve_**IDENT**(T, repair=False):
    """Target T (4x4) -> list of B dicts, one per branch of the closed form,
       in branch order.

       repair=False  CHECKED mode.  Slot b holds the closed form's own vector
                     b, NaN only where a guard found it undefined or its
                     branch does not exist, with how far to trust it.
       repair=True   REPAIRED mode.  At a degenerate target (a watch value
                     below WATCH_TOL), or where no branch is right, a wrong
                     or undefined slot is replaced by a polished vector that
                     passes the FK check, found by perturb-and-polish on the
                     true arm, seeded first from a special case where T is
                     on or near the condition it solves (source 'special').
                     A branch that is wrong away from any degenerate
                     condition (a spurious branch of the closed form) is
                     left alone, with its warning.

       Each dict:
**KEYS**
    """
    T = np.asarray(T, dtype=float)
    with np.errstate(all='ignore'):
        rows, w = _ikin_dc_**IDENT**(T)
    slots = [_slot(T, b, q, w) for b, q in enumerate(rows)]
    if repair and (any(s['degenerate'] for s in slots)
                   or not any(_ok(s['q'], T) for s in slots)):
        _place(T, slots, _repair(T, slots, w))
    return slots
'''


CLOSEST_CORE = '''
#############################################################
#
#   The closest end-effector-pose the arm reaches
#
#   For a target T the arm cannot reach -- off its subspace (fewer than six
#   joints), or out of reach -- the joint-solution-vectors whose FK comes
#   NEAREST T, in the pose_error metric:  a local minimum of it per branch.
#   Where T is reachable they are the closed form's own, at distance 0.
#
#   SEEDS FROM THE REAL PART OF THE CLOSED FORM, evaluated in complex
#   arithmetic (_ikin_complex):  an arccosine past +-1 gives a complex angle
#   whose real part is the reach limit, so a branch that does not exist at T
#   still gives a seed -- and measured in stage S3c it is the seed of the
#   best answer at about half of all out-of-reach targets.  The real part is
#   a seed, not the answer:  it is typically 1.2 to 5 times farther from T
#   than the minimum it leads to (IKdocs/DEV_NOTES.md).
#
#############################################################

#  Levenberg-Marquardt converges only LINEARLY at a large residual (the
#  second-order term it leaves out is the residual times the curvature of
#  FK):  measured in stage S3c, the distance settles to four digits in about
#  50 iterations while the joint-pose creeps on, reaching 'stationary' after
#  240 to 810 (Puma, Mackler13).  So a branch seed gets a long budget;  a
#  multistart seed gets MULTISTART_ITER, and the long budget only if it is
#  already nearer than everything found.
CLOSEST_ITER = **CLOSEST_ITER**


def _catan2(y, x):
    """atan2 continued to complex arguments:  -i log((x + iy) / sqrt(x^2 + y^2)),
       which IS atan2(y, x) for real ones."""
    y, x = complex(y), complex(x)
    if y.imag == 0.0 and x.imag == 0.0:
        return atan2(y.real, x.real) if (y.real != 0 or x.real != 0) else float('nan')
    r = cmath.sqrt(x * x + y * y)
    if r == 0:
        return float('nan')
    return -1j * cmath.log((x + 1j * y) / r)


#  The guards, continued to complex arguments:  no watch value, and no NaN
#  for an argument out of the real domain -- that is what the complex
#  evaluation is for.  A zero divisor is still NaN.
def _den_c(D, w, k):
    return D if D != 0 else float('nan')


def _atan2_c(y, x, w, k):
    return _catan2(y, x)


def _acos_c(a, w, k):
    return cmath.acos(a)


def _asin_c(a, w, k):
    return cmath.asin(a)


def _sqrt_c(u, w, k):
    return cmath.sqrt(u)


def _seeds(T):
    """B seeds, branch order:  the real parts of the complex closed form,
       or, if it cannot be evaluated in complex arithmetic, the real one."""
    try:
        with np.errstate(all='ignore'):
            return [np.array(r, dtype=float) for r in _ikin_complex_**IDENT**(T)]
    except (TypeError, ValueError, ZeroDivisionError, OverflowError):
        return [np.asarray(q, dtype=float) for q in _rows(T)]


def _closest_dict(T, b, q_seed, r):
    q = _wrap(r['q'])                    # revolute joints into [-pi, pi)
    s = {'q': q, 'branch': b, 'exists': True, 'undefined': [],
         'source': 'closest', 'alternates': [],
         'fk_error': _fk_error(q, T), 'cond_J': _cond(q),
         'degenerate': False, 'watch': [], 'warnings': [],
         'q_seed': np.asarray(q_seed, dtype=float),
         'iterations': int(r['iterations'])}
    if r['reason'] not in ('converged', 'stationary'):
        _warn(s, 'dls_stopped_short')
    if s['cond_J'] > SINGULAR_COND:
        _warn(s, 'arm_singular')
    return s


def closest_**IDENT**(T, q_current=None, multistart=MULTISTART):
    """Target T (4x4) -> list of dicts:  the joint-solution-vectors whose FK
       comes nearest T.  fk_error is the distance that remains, 0 (below
       ACCEPT_TOL) where T is reachable.

       The first B, in branch order, are damped least squares from the real
       part of each branch of the closed form:  a local minimum each.  Two
       branches can lead to one minimum;  the second says so in its
       warnings.  Then, nearest first, a minimum from q_current (the
       caller's present joint-pose, if given) that no branch found, and any
       from `multistart` random joint-poses that is nearer than everything
       before it.  Deterministic:  the random numbers restart every call.

       Each dict:
**KEYS**
    """
    T = np.asarray(T, dtype=float)
    out = []
    for b, q0 in enumerate(_seeds(T)):
        if not _finite(q0):
            out.append({'q': np.full(NDOF, np.nan), 'branch': b, 'exists': False,
                        'undefined': [], 'source': 'closest', 'alternates': [],
                        'fk_error': float('nan'), 'cond_J': float('nan'),
                        'degenerate': False, 'watch': [], 'q_seed': q0,
                        'iterations': 0, 'warnings': ['no_seed']})
            continue
        r = solve_numeric(fk_**IDENT**, jacobian_**IDENT**, q0, T,
                          w_rot=W_ROT, tol=POLISH_TOL, max_iter=CLOSEST_ITER)
        s = _closest_dict(T, b, q0, r)
        for o in out:
            if o['exists'] and _same(o['q'], s['q']):
                _warn(s, 'duplicate')
                break
        out.append(s)

    errs = [s['fk_error'] for s in out if s['fk_error'] == s['fk_error']]
    best = min(errs) if errs else float('inf')
    rng = np.random.default_rng(0)
    seeds = [] if q_current is None else [(True, np.asarray(q_current, dtype=float))]
    seeds += [(False, None)] * int(multistart)
    extra = []
    for mine, q0 in seeds:
        if q0 is None:
            q0 = _random_q(rng)
        r = solve_numeric(fk_**IDENT**, jacobian_**IDENT**, q0, T, w_rot=W_ROT,
                          tol=POLISH_TOL,
                          max_iter=CLOSEST_ITER if mine else MULTISTART_ITER)
        if not mine and not (r['metric'] < best - ACCEPT_TOL):
            continue
        if r['reason'] not in ('converged', 'stationary'):
            more = solve_numeric(fk_**IDENT**, jacobian_**IDENT**, r['q'], T,
                                 w_rot=W_ROT, tol=POLISH_TOL, max_iter=CLOSEST_ITER)
            more['iterations'] += r['iterations']
            r = more
        e = _fk_error(r['q'], T)
        if not (e == e) or any(s['exists'] and _same(r['q'], s['q'])
                               for s in out + extra):
            continue
        if not mine and not (e < best - ACCEPT_TOL):
            continue
        extra.append(_closest_dict(T, -1, q0, r))
        best = min(best, e)
    extra.sort(key=lambda s: s['fk_error'])
    return out + extra
'''


#  The guards of watch_<R>_given(), the one-variable path's watch values
#  (redundancy_design.md §4.6).  As GUARDS above, with one difference:  a
#  denominator's watch value is SIGNED, D / scale, not |D| / scale, because
#  the search LOCATES a pole by the sign change of its denominator, and an
#  absolute value has none.
GIVEN_GUARDS = '''

def _g_den(D, w, k):
    w[k] = D / WATCH_SCALE[k]                # signed:  the search bisects it
    return D if D != 0 else float('nan')


def _g_atan2(y, x, w, k):
    w[k] = hypot(y, x) / WATCH_SCALE[k]
    return atan2(y, x) if (y != 0 or x != 0) else float('nan')


def _g_acos(a, w, k):
    w[k] = 1.0 - a * a
    return acos(a) if -1.0 <= a <= 1.0 else float('nan')


def _g_asin(a, w, k):
    w[k] = 1.0 - a * a
    return asin(a) if -1.0 <= a <= 1.0 else float('nan')


def _g_sqrt(u, w, k):
    w[k] = u / WATCH_SCALE[k]
    return sqrt(u) if u >= 0.0 else float('nan')
'''


def given_watch_section(Robot, known):
    '''The text of watch_<R>_given(T, <known>), for IK_conditional<R>.py:
       the conditional closed form's watch values, one list per branch in
       the positions ikin_<R>_given() returns its rows.  Written from the
       same guarded_closed_form() as checked mode's guards, with `known` an
       input.  Raises if the closed form cannot be guarded.'''

    G = guarded_closed_form(Robot, known=known)
    ident = G['ident']
    L = ['', '',
         '#############################################################',
         '#',
         '#   WATCH VALUES of the closed form above (redundancy_design.md §4.6)',
         '#',
         '#   Where a formula of the closed form breaks -- a denominator',
         f'#   vanishes, both arguments of an atan2 do, an arccosine reaches',
         f'#   +-1 -- as a function of {known}.  The search in IK_onevar locates',
         '#   each break on its grid (a sign change of a denominator, a small',
         '#   minimum of the hypot of an atan2) and polishes a seed beside it on',
         '#   the true arm, because a root next to a pole is a spike no grid',
         '#   resolves.  The value of a denominator is SIGNED.',
         '#',
         '#############################################################',
         '',
         'from math import hypot',
         '',
         '#  Every watch value:  (variable, form, condition, scale).',
         'WATCHES = [']
    for e in G['cat'].entries:
        L.append(f"    ({e['variable']!r}, {e['form']!r}, {e['condition']!r},")
        L.append(f"     {e['scale']!r}),")
    L += [']',
          'WATCH_SCALE = [w[3] for w in WATCHES]',
          '#  Which watch values each branch (row of ikin_given) depends on.',
          f"SLOT_WATCHES = {G['slot_watches']!r}",
          f'#  The watch values that do not move with {known}:  degenerate',
          '#  conditions of T alone, the same at every value the search tries,',
          '#  so no grid locates them.  IK_onevar evaluates them at T and warns.',
          f"TARGET_WATCHES = {target_watches(G, known)!r}",
          GIVEN_GUARDS,
          '',
          f'def watch_{ident}_given(T, {known}):',
          f'    """Watch values at {known}:  B lists, list b holding the values',
          '    of SLOT_WATCHES[b] in that order.  NaN for one not reached."""',
          '    den_w, atan2_w, acos_w, asin_w, sqrt_w = _g_den, _g_atan2, _g_acos, _g_asin, _g_sqrt']
    for a in (1, 2, 3):
        for b in (1, 2, 3):
            L.append(f'    r_{a}{b} = float(T[{a-1}, {b-1}])')
    L += ['    Px = float(T[0, 3])', '    Py = float(T[1, 3])', '    Pz = float(T[2, 3])',
          f'    {known} = float({known})',
          '    _w = [float("nan")] * len(WATCHES)']
    for var, eqs in G['body']:
        L.append(f'    #  {var}')
        L += [f'    {lhs} = {g}' for lhs, g in eqs]
    L.append('    return [[_w[k] for k in ks] for ks in SLOT_WATCHES]')
    return '\n'.join(L) + '\n'


def guarded_closed_form(Robot, known=None):
    '''Everything both languages' checked modes are written from, computed
       once so the python and the C++ cannot disagree about it:  the arm's
       constants, the guarded copy of the closed form, the watch catalog,
       and which versions and watch values each branch uses.

       Returns a dict:
           name, ident, ndof, jnames, revolute, pvals, length, w_rot
           cat           the WatchCatalog;  cat.entries is the watch table
           body          [(variable, [(lhs, guarded rhs), ...]), ...]  in
                         solve order, with the same emission test as
                         output_python.output_python_code
           slot_rows     B lists of version names, JOINT_NAMES order
           slot_watches  B sorted lists of watch indices
       known:  the one-variable path's assumed joint (IK_conditional<R>.py).
       It is an input, not a solved variable:  its slot in every row holds
       its own name.
       Raises ValueError if a joint was not solved.'''

    M = Robot.Mech
    name = Robot.name.replace('test: ', '')
    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    revolute = [bool(M.vv[i] == 1) for i in range(ndof)]
    pvals = {str(k): float(v) for k, v in nik.pvals_numeric(M).items()}
    length = nik.L_reach(M)
    prismatic = {j for j, r in zip(jnames, revolute) if not r}
    cat = WatchCatalog(pvals, length, prismatic, known)

    order = [nd.unknown.name for nd in Robot.solution_nodes]
    missing = [j for j in jnames if j not in order and j != known]
    if missing:
        raise ValueError(f'joints {missing} were not solved')

    body, vwatch = [], {}
    for node in Robot.solution_nodes:
        eqs = []
        col = node.unknown.solveorder - 1
        seen = set()
        for row in range(Robot.nversions):
            e = Robot.FinalEqnMatrix[row][col]
            lhs = str(e.LHS)
            if lhs in seen:
                continue
            seen.add(lhs)
            rhs = e.RHS
            has_dc = bool(sp.sympify(rhs).atoms(sp.asin, sp.acos))
            if not (has_dc or re.search('atan', str(rhs))
                    or node.solvemethod == 'algebra'):
                continue
            g, ks = cat.rewrite(rhs, str(node.symbol))
            vwatch[lhs] = ks
            eqs.append((lhs, g))
        body.append((str(node.symbol), eqs))

    slot_rows = [[j if j == known else row[order.index(j)] for j in jnames]
                 for row in Robot.solListMatrix]
    #  From the WHOLE row, sum-of-angle versions (Puma's th_23) included:
    #  a joint computed from one inherits its watch values.
    slot_watches = [sorted({k for v in row for k in vwatch.get(v, [])})
                    for row in Robot.solListMatrix]
    return {'name': name, 'ident': py_identifier(name), 'ndof': ndof,
            'jnames': jnames, 'revolute': revolute, 'pvals': pvals,
            'length': length, 'w_rot': length, 'cat': cat,
            'body': body, 'slot_rows': slot_rows,
            'slot_watches': slot_watches}


def psi_dependent(defs, known):
    """The names in defs that move with the assumed variable `known`.

       defs:  (name, expression) pairs in solve order, each expression
       mentioning only T, the parameters, `known` and names defined earlier.
       A name depends on `known` when its expression mentions `known` or a
       name that does:  the solution graph, followed from the expressions
       themselves, so sin(th_3v1) is constant in `known` when th_3 was solved
       from T alone, though it holds a joint symbol.  A version referred to
       but never defined counts as dependent, so a gap in defs can only cost
       a warning, never raise a false one."""
    dep, defined = {known}, set()
    for name, e in defs:
        syms = {str(x) for x in sp.sympify(e).free_symbols}
        undefined = {x for x in syms - defined if re.match(r'.*v\d+$', x)}
        if syms & dep or undefined:
            dep.add(name)
        defined.add(name)
    return dep


def target_watches(G, known):
    """The watch values of a guarded closed form (guarded_closed_form(...,
       known=known)) that do not move with `known`:  a degenerate condition
       of T alone, the same at every value the one-variable search tries,
       so no grid can locate it (roadmap S4c).  Sorted indices."""
    dep = psi_dependent([d for _, eqs in G['body'] for d in eqs], known)
    return [k for k, e in enumerate(G['cat'].entries)
            if not set(e['symbols']) & dep]


def special_closed_forms(Robot, G):
    """The special cases of Robot (special_cases.py, redundancy_design.md
       §4.7), ready for both languages' checked modules:  one dict each,
       {subs, conditions, watch_ks, body, slot_rows}.

       watch_ks are the indices, in G's watch catalog (the main closed form,
       guarded_closed_form(Robot)), of the watch values whose conditions the
       special case solves:  below WATCH_TOL at T, repaired mode seeds from
       it.  body and slot_rows are the special case's own guarded closed
       form, with the substituted joint an input set to its value.  A
       special case whose conditions match no watch value is skipped:  it
       could never be chosen."""
    from ikbtfunctions.degenerate_conditions import _strip
    out = []
    for c in getattr(Robot, 'special_cases', None) or []:
        #  A substituted entry of T needs nothing at run time:  the special
        #  closed form no longer mentions it.  A substituted joint is set to
        #  its value.  One joint at most, for now.
        joints = [k for k in c['subs'] if k in G['jnames']]
        if len(joints) > 1:
            continue
        joint = joints[0] if joints else None
        want = set(c['conditions'])
        ks = [k for k, e in enumerate(G['cat'].entries)
              if f"{e['variable']} {e['form']}: {_strip(e['condition'])}" in want]
        if not ks:
            continue
        Gs = guarded_closed_form(c['Robot'], known=joint)
        out.append({'subs': {k: (float(v) if k in G['jnames'] else str(v))
                             for k, v in c['subs'].items()},
                    'joint': joint, 'value': float(c['subs'][joint]) if joint else None,
                    'conditions': list(c['conditions']), 'watch_ks': ks,
                    'body': Gs['body'], 'slot_rows': Gs['slot_rows']})
    return out


SPECIAL_GUARDS = '''
#############################################################
#
#   SPECIAL CASES (redundancy_design.md §4.7):  the arm solved again on a
#   clean degenerate condition of the closed form above -- a joint at a
#   fixed value.  Exact on the condition, within about the watch value of
#   it nearby;  repaired mode polishes each row on the true arm.  Inside a
#   special case the guards are rebound to these, which record nothing:  a
#   special case's own degenerate conditions are left to the polish.
#
#############################################################


def _den_s(D, w, k):
    return D if D != 0 else float('nan')


def _atan2_s(y, x, w, k):
    return atan2(y, x) if (y != 0 or x != 0) else float('nan')


def _acos_s(a, w, k):
    return acos(a) if -1.0 <= a <= 1.0 else float('nan')


def _asin_s(a, w, k):
    return asin(a) if -1.0 <= a <= 1.0 else float('nan')


def _sqrt_s(u, w, k):
    return sqrt(u) if u >= 0.0 else float('nan')
'''


def write_special_python(specials, ident, p):
    """Emit SPECIAL (substitution, main watch indices, conditions) and one
       _special_<i>_<ident>(T) per special case, returning its rows in
       JOINT_NAMES order, NaN in place;  [] of each when there are none."""
    p(SPECIAL_GUARDS)
    p('#  (substitution, the watch values whose conditions it solves, the conditions)')
    p('SPECIAL = [')
    for sc in specials:
        p(f"    ({sc['subs']!r}, {sc['watch_ks']!r},")
        p(f"     {sc['conditions']!r}),")
    p(']')
    p()
    for i, sc in enumerate(specials):
        p()
        p(f"def _special_{i}_{ident}(T):")
        p(f'    """Special case {i}:  {", ".join(f"{k} = {v}" for k, v in sc["subs"].items())}."""')
        p('    den_w, atan2_w, acos_w, asin_w, sqrt_w = _den_s, _atan2_s, _acos_s, _asin_s, _sqrt_s')
        p('    _w = None')
        for a in (1, 2, 3):
            for b in (1, 2, 3):
                p(f'    r_{a}{b} = float(T[{a-1}, {b-1}])')
        p('    Px = float(T[0, 3])')
        p('    Py = float(T[1, 3])')
        p('    Pz = float(T[2, 3])')
        if sc['joint']:
            p(f"    {sc['joint']} = {sc['value']!r}")
        for var, eqs in sc['body']:
            p(f'    #  {var}')
            for lhs, g in eqs:
                p(f'    {lhs} = {g}')
        rows = ['[' + ', '.join(r) + ']' for r in sc['slot_rows']]
        p('    return [' + ',\n            '.join(rows) + ']')
    p()
    p()
    p('_SPECIAL_FNS = [' + ', '.join(f'_special_{i}_{ident}' for i in range(len(specials))) + ']')
    p()
    p()


def write_checked_module(Robot, dirname=DIR_NAME):
    '''Write CodeGen/Python/IK_checked<Robot>.py.  Needs the robot's
       FK_numeric<Robot>.py beside it, which it imports.  Returns the path.'''

    G = guarded_closed_form(Robot)
    name, ident, ndof = G['name'], G['ident'], G['ndof']
    jnames, revolute, pvals = G['jnames'], G['revolute'], G['pvals']
    length, w_rot, cat = G['length'], G['w_rot'], G['cat']
    slot_watches = G['slot_watches']
    rows = G['slot_rows']
    slot_rows = ['[' + ', '.join(r) + ']' for r in rows]
    body = []
    for var, eqs in G['body']:
        body.append(f'    #  {var}')
        body += [f'    {lhs} = {g}' for lhs, g in eqs]

    decl = '\n'.join(f'{p} = {pvals[p]!r}' for p in sorted(pvals))

    if not os.path.isdir(dirname):
        os.makedirs(dirname)
    path = os.path.join(dirname, f'IK_checked{name}.py')
    with open(path, 'w') as f:
        p = lambda s='': print(s, file=f)
        p(MODULE_HEADER.replace('**WHAT**',
                                f'CHECKED and REPAIRED inverse kinematics for {name}'))
        p('from math import hypot')
        p('import cmath')
        p('import importlib.util')
        p('import os')
        p()
        p('#  solve_%s(T)               checked mode' % ident)
        p('#  solve_%s(T, repair=True)  repaired mode' % ident)
        p('#  closest_%s(T)             the nearest end-effector-pose reached' % ident)
        p('#')
        p('#  The pure closed form is IK_equations%s.py (symbolic mode);' % name)
        p('#  this module carries its own GUARDED copy of it, written from the')
        p('#  same expressions in the same run, so the two give the same')
        p('#  branches wherever no guard fires.')
        p()
        p('_HERE = os.path.dirname(os.path.abspath(__file__))')
        p(f"_spec = importlib.util.spec_from_file_location('checked_fk_{ident}', "
          f"os.path.join(_HERE, 'FK_numeric{name}.py'))")
        p('_fk = importlib.util.module_from_spec(_spec)')
        p('_spec.loader.exec_module(_fk)')
        p(f'fk_{ident} = _fk.fk_{ident}')
        p(f'jacobian_{ident} = _fk.jacobian_{ident}')
        p(f'cond_{ident} = _fk.cond_{ident}')
        p()
        p(f'JOINT_NAMES = {jnames!r}')
        p(f'NDOF = {ndof}')
        p(f'B = {len(rows)}             #  branches:  every call returns B dicts')
        p(f'REVOLUTE = np.array({revolute!r})')
        p(f'LENGTH = {length!r}       #  L_reach:  half the arm stretched out, m')
        p(f'W_ROT = {w_rot!r}        #  one L_reach per radian')
        p(f'ACCEPT_TOL = {ACCEPT_REL * length!r}   #  fk_error below this is right')
        p(f'WATCH_TOL = {WATCH_TOL!r}      #  a watch value below this is degenerate')
        p('SINGULAR_COND = 1e8      #  cond_J above this:  the arm is singular')
        p('PERTURB = 1e-7           #  how far repair moves a target or a joint-pose')
        p(f'POLISH_TOL = {1e-12 * length!r}')
        p('POLISH_ITER = 30')
        p('MULTISTART = 32')
        p('MULTISTART_ITER = 100')
        p()
        p('#  The parameters (link lengths etc.)')
        p(decl)
        p()
        p('#  Every watch value:  (variable, form, condition, scale).')
        p('WATCHES = [')
        for e in cat.entries:
            p(f"    ({e['variable']!r}, {e['form']!r}, {e['condition']!r},")
            p(f"     {e['scale']!r}),")
        p(']')
        p('SCALE = [w[3] for w in WATCHES]')
        p('#  Which watch values each branch depends on.')
        p(f'SLOT_WATCHES = {slot_watches!r}')
        p(GUARDS)
        p()
        p(f'def _ikin_dc_{ident}(T):')
        p('    """The guarded closed form:  (B rows in JOINT_NAMES order, watch values)."""')
        for a in (1, 2, 3):
            for b in (1, 2, 3):
                p(f'    r_{a}{b} = float(T[{a-1}, {b-1}])')
        p('    Px = float(T[0, 3])')
        p('    Py = float(T[1, 3])')
        p('    Pz = float(T[2, 3])')
        p('    _w = [float("nan")] * len(WATCHES)')
        for line in body:
            p(line)
        p('    return [' + ',\n            '.join(slot_rows) + '], _w')
        p()
        p()
        write_special_python(special_closed_forms(Robot, G), ident, p)
        p(f'def _ikin_complex_{ident}(T):')
        p('    """The same closed form in COMPLEX arithmetic:  B rows of the real')
        p('    parts, branch order.  A branch that does not exist at T (an')
        p('    arccosine past +-1) still has a real part, which is the seed')
        p('    closest() starts from.  The guards are rebound, as locals, to')
        p('    their complex continuations;  the body is the same text."""')
        p('    sin, cos, sqrt, atan2 = cmath.sin, cmath.cos, cmath.sqrt, _catan2')
        p('    den_w, atan2_w, acos_w, asin_w, sqrt_w = _den_c, _atan2_c, _acos_c, _asin_c, _sqrt_c')
        for a in (1, 2, 3):
            for b in (1, 2, 3):
                p(f'    r_{a}{b} = float(T[{a-1}, {b-1}])')
        p('    Px = float(T[0, 3])')
        p('    Py = float(T[1, 3])')
        p('    Pz = float(T[2, 3])')
        p('    _w = [float("nan")] * len(WATCHES)')
        for line in body:
            p(line)
        p('    return [[complex(v).real for v in r] for r in [' + ',\n            '.join(slot_rows) + ']]')
        p()
        p(POSE_ERROR_CORE)
        p(DLS_CORE)
        p(warning_block_py(('symbolic', 'closest')))
        p(SOLVE_CORE.replace('**IDENT**', ident)
                    .replace('**KEYS**', '\n'.join(docstring_lines())))
        p(CLOSEST_CORE.replace('**IDENT**', ident)
                      .replace('**CLOSEST_ITER**', str(CLOSEST_ITER))
                      .replace('**KEYS**', '\n'.join(docstring_lines(path='closest'))))
        p(MAIN.replace('**IDENT**', ident).replace('**NAME**', name))
    return path


MAIN = '''

#
#    TEST CODE:  a random joint-pose, then the same with every revolute joint
#    at a multiple of pi/2 (a common degenerate target).  The seed is
#    printed;  pass it back to get the same joint-poses again.
#
if __name__ == "__main__":
    import sys
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else int(np.random.SeedSequence().entropy % 100000)
    rng = np.random.default_rng(seed)
    print('seed', seed)
    q0 = _random_q(rng)
    q1 = np.where(REVOLUTE, rng.integers(-1, 3, NDOF) * (np.pi / 2), q0)
    for label, q in (('random joint-pose', q0), ('pi/2 joint-pose', q1)):
        T = fk_**IDENT**(q)
        T[np.abs(T) < 1e-12] = 0.0
        print()
        print(label, np.round(q, 4))
        for mode in (False, True):
            print('  repair=%s' % mode)
            for s in solve_**IDENT**(T, repair=mode):
                print('    branch %d  %-9s fk_error %.1e  q %s'
                      % (s['branch'], s['source'], s['fk_error'], np.round(s['q'], 4)))
                for w in s['warnings']:
                    print(f'        {w}: {WARNING_MEANING[w]}')
                for a in s['alternates']:
                    print('        alternate  fk_error %.1e  q %s'
                          % (a['fk_error'], np.round(a['q'], 4)))
'''


###############################################################################
#
#    Tests:  two toy closed forms, each wrong at a degenerate target
#

import importlib.util
import math
import shutil
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np
import ikbtbasics.kin_cl as kc


class TestSolver035(unittest.TestCase):
    '''Checked and repaired modes, on two TOY closed forms of a planar 2R arm
       (both links 1, tool frame turned by th_1 + th_2), each degenerate where
       the arm is regular -- at Px = 0, where only the formula is at fault:

         atan2   th_1 = atan2(Px*(Py - s12), Px*(Px - c12))
                 Px = 0 makes both arguments 0, and atan2(0, 0) = 0:  a
                 wrong, finite angle.
         inv     th_1 = atan2((Py - s12)/Px**2, (Px - c12)/Px**2)
                 Px = 0 divides by zero:  inf or nan in symbolic mode.

       Each test first shows symbolic mode wrong at the target, then checked
       mode flagging it, then repaired mode returning the right
       joint-solution-vector.  A toy, not a robot, because a robot means a
       solve of minutes;  the robots are measured by
       numerical_closed_loop_sol_check --degenerate.'''

    def setUp(self):
        print('\n\n==========  Test checked and repaired IK modes  ============')

    def runTest(self):
        self.test_ckA_atan2_zero_zero()
        self.test_ckB_division_by_zero()
        self.test_ckC_regular_target_is_untouched()
        self.test_ckD_closest()

    FK_TOY = """
import numpy as np


JOINT_NAMES = ['th_1', 'th_2']
NDOF = 2


def fk_**IDENT**(q):
    t1, t2 = [float(v) for v in q]
    c, s = np.cos(t1 + t2), np.sin(t1 + t2)
    return np.array([[c, -s, 0.0, np.cos(t1) + c],
                     [s, c, 0.0, np.sin(t1) + s],
                     [0.0, 0.0, 1.0, 0.0],
                     [0.0, 0.0, 0.0, 1.0]])


def jacobian_**IDENT**(q):
    '''In frame 6:  the base-frame columns rotated back by R^T.'''
    t1, t2 = [float(v) for v in q]
    c, s = np.cos(t1 + t2), np.sin(t1 + t2)
    J0 = np.array([[-np.sin(t1) - s, -s], [np.cos(t1) + c, c], [0, 0],
                   [0, 0], [0, 0], [1, 1]], dtype=float)
    R = fk_**IDENT**(q)[:3, :3]
    Z = np.zeros((3, 3))
    return np.vstack([np.hstack([R.T, Z]), np.hstack([Z, R.T])]) @ J0


def jacobian_base(T, J66):
    R = np.asarray(T, dtype=float)[:3, :3]
    Z = np.zeros((3, 3))
    return np.vstack([np.hstack([R, Z]), np.hstack([Z, R])]) @ np.asarray(J66)


W_ROT = 1.0


def cond_**IDENT**(q):
    J = jacobian_base(fk_**IDENT**(q), jacobian_**IDENT**(q))
    s = np.linalg.svd(J, compute_uv=False)
    return float(s[0] / s[-1]) if s[-1] > 0 else float('inf')
"""

    th_1, th_2, th_12 = sp.symbols('th_1 th_2 th_12')
    v1, v2, v12 = sp.symbols('th_1v1 th_2v1 th_12v1')
    r_11, r_21, Px, Py = sp.symbols('r_11 r_21 Px Py')

    def robot(self, th1_rhs):
        '''A Robot with just what write_checked_module() reads.'''
        dh = sp.Matrix([[0, 0, 0, self.th_1], [0, 1, 0, self.th_2], [0, 1, 0, 0],
                        [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]])
        M = kc.mechanism(dh, [], [1, 1, 1, 1, 1, 1])
        M.pvals = {}
        M.ndof = 2
        rhs = [sp.atan2(self.r_21, self.r_11), th1_rhs, self.v12 - self.v1]
        lhs = [self.v12, self.v1, self.v2]
        nodes = []
        for i, (sym, meth) in enumerate(((self.th_12, 'atan2'), (self.th_1, 'atan2'),
                                         (self.th_2, 'algebra'))):
            nodes.append(SimpleNamespace(
                symbol=sym, solvemethod=meth,
                unknown=SimpleNamespace(name=str(sym), solveorder=i + 1)))
        return SimpleNamespace(
            name='ToyChecked', Mech=M, solution_nodes=nodes, nversions=1,
            FinalEqnMatrix=[[SimpleNamespace(LHS=l, RHS=r) for l, r in zip(lhs, rhs)]],
            solListMatrix=[['th_12v1', 'th_1v1', 'th_2v1']]), lhs, rhs

    def build(self, th1_rhs):
        d = tempfile.mkdtemp(prefix='ikbt_checked_')
        R, lhs, rhs = self.robot(th1_rhs)
        with open(os.path.join(d, 'FK_numericToyChecked.py'), 'w') as f:
            f.write(self.FK_TOY.replace('**IDENT**', 'ToyChecked'))
        path = write_checked_module(R, dirname=d)
        spec = importlib.util.spec_from_file_location('toy_checked', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return d, mod, lhs, rhs

    @staticmethod
    def symbolic(lhs, rhs, T):
        '''Symbolic mode, as IK_equations evaluates it:  the unguarded
           expressions, on the numpy floats of np.matrix(T).'''
        T = np.matrix(T)
        ns = {'atan2': math.atan2, 'sin': math.sin, 'cos': math.cos,
              'r_11': T[0, 0], 'r_21': T[1, 0], 'Px': T[0, 3], 'Py': T[1, 3]}
        with np.errstate(all='ignore'):
            for l, r in zip(lhs, rhs):
                try:
                    ns[str(l)] = eval(str(r), ns)
                except (ZeroDivisionError, ValueError):
                    ns[str(l)] = float('nan')
        return np.array([ns['th_1v1'], ns['th_2v1']], dtype=float)

    def target(self, mod):
        '''Px = 0 exactly:  q0 = (pi/3, pi/3), entries snapped.'''
        q0 = np.array([np.pi / 3, np.pi / 3])
        T = mod.fk_ToyChecked(q0)
        T[np.abs(T) < 1e-12] = 0.0
        self.assertEqual(T[0, 3], 0.0, 'test set-up: Px should be exactly 0')
        return q0, T

    def degenerate_case(self, th1_rhs, fs):
        d, mod, lhs, rhs = self.build(th1_rhs)
        try:
            q0, T = self.target(mod)
            self.assertLess(mod.cond_ToyChecked(q0), 1e3,
                            fs + ' (test set-up: the arm should be regular at q0)')

            #  symbolic mode is wrong there
            q = self.symbolic(lhs, rhs, T)
            bad = not np.all(np.isfinite(q)) or not mod._ok(q, T)
            self.assertTrue(bad, fs + ' (test set-up: symbolic mode should be '
                            'wrong at Px = 0, gave %s)' % q)

            #  checked mode:  one slot, flagged, not repaired
            S = mod.solve_ToyChecked(T)
            self.assertEqual(len(S), mod.B, fs + ' (checked mode: not B dicts)')
            self.assertTrue(S[0]['degenerate'], fs + ' (checked mode did not flag it)')
            self.assertIn('degenerate', S[0]['warnings'],
                          fs + ' (checked mode gave no degenerate warning)')
            for w in S[0]['warnings']:
                self.assertIn(w, mod.WARNING_MEANING, fs + ' (not a warning code)')
            self.assertEqual(S[0]['source'], 'symbolic', fs)
            self.assertTrue(S[0]['undefined'] or not mod._ok(S[0]['q'], T),
                            fs + ' (checked mode should not be right here)')

            #  repaired mode:  right, and it says so
            S = mod.solve_ToyChecked(T, repair=True)
            self.assertEqual(len(S), mod.B, fs + ' (repaired mode: not B dicts)')
            self.assertTrue(mod._ok(S[0]['q'], T),
                            fs + ' (repaired mode is wrong: fk_error %s)'
                            % S[0]['fk_error'])
            self.assertEqual(S[0]['source'], 'repaired', fs)
            got = [S[0]['q']] + [a['q'] for a in S[0]['alternates']]
            self.assertTrue(any(mod._same(g, q0, 1e-6) for g in got),
                            fs + ' (q0 = %s not among %s)' % (q0, got))
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_ckA_atan2_zero_zero(self):
        '''atan2(0, 0) = 0 in symbolic mode:  wrong;  flagged;  repaired.'''
        s12, c12 = sp.sin(self.v12), sp.cos(self.v12)
        self.degenerate_case(sp.atan2(self.Px * (self.Py - s12),
                                      self.Px * (self.Px - c12)),
                             ' checked/repaired atan2(0, 0) FAIL')

    def test_ckB_division_by_zero(self):
        '''x / 0 in symbolic mode:  inf or nan;  undefined;  repaired.'''
        s12, c12 = sp.sin(self.v12), sp.cos(self.v12)
        self.degenerate_case(sp.atan2((self.Py - s12) / self.Px**2,
                                      (self.Px - c12) / self.Px**2),
                             ' checked/repaired 1/0 FAIL')

    def test_ckC_regular_target_is_untouched(self):
        '''Away from Px = 0 checked mode is symbolic mode, and repair does
           nothing.'''
        fs = ' checked/repaired regular target FAIL'
        s12, c12 = sp.sin(self.v12), sp.cos(self.v12)
        d, mod, lhs, rhs = self.build(sp.atan2((self.Py - s12) / self.Px**2,
                                               (self.Px - c12) / self.Px**2))
        try:
            q0 = np.array([0.3, 1.1])
            T = mod.fk_ToyChecked(q0)
            q = self.symbolic(lhs, rhs, T)
            for repair in (False, True):
                S = mod.solve_ToyChecked(T, repair=repair)
                self.assertFalse(S[0]['degenerate'], fs)
                self.assertEqual(S[0]['warnings'], [], fs)
                self.assertEqual(S[0]['source'], 'symbolic', fs)
                self.assertTrue(np.allclose(S[0]['q'], q, atol=1e-12), fs)
                self.assertTrue(mod._same(S[0]['q'], q0), fs)
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def elbow_robot(self):
        '''Planar 2R, the textbook closed form with an elbow arccosine:
           two branches, th_2 = +-acos((Px^2 + Py^2 - 2)/2), and
           th_1 = atan2(Py, Px) - atan2(sin th_2, 1 + cos th_2).  Out of
           reach (|P| > 2) both branches go complex.'''
        dh = sp.Matrix([[0, 0, 0, self.th_1], [0, 1, 0, self.th_2], [0, 1, 0, 0],
                        [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]])
        M = kc.mechanism(dh, [], [1, 1, 1, 1, 1, 1])
        M.pvals = {}
        M.ndof = 2
        a = (self.Px**2 + self.Py**2 - 2) / 2
        w1, w2 = sp.symbols('th_2v1 th_2v2')
        u1, u2 = sp.symbols('th_1v1 th_1v2')
        rows = [[(w1, sp.acos(a)),
                 (u1, sp.atan2(self.Py, self.Px) - sp.atan2(sp.sin(w1), 1 + sp.cos(w1)))],
                [(w2, -sp.acos(a)),
                 (u2, sp.atan2(self.Py, self.Px) - sp.atan2(sp.sin(w2), 1 + sp.cos(w2)))]]
        nodes = [SimpleNamespace(symbol=self.th_2, solvemethod='arccos',
                                 unknown=SimpleNamespace(name='th_2', solveorder=1)),
                 SimpleNamespace(symbol=self.th_1, solvemethod='atan2',
                                 unknown=SimpleNamespace(name='th_1', solveorder=2))]
        return SimpleNamespace(
            name='ToyChecked', Mech=M, solution_nodes=nodes, nversions=2,
            FinalEqnMatrix=[[SimpleNamespace(LHS=l, RHS=r) for l, r in row]
                            for row in rows],
            solListMatrix=[['th_2v1', 'th_1v1'], ['th_2v2', 'th_1v2']])

    def test_ckD_closest(self):
        '''closest():  at a reachable target, the closed form's own vectors
           at distance 0;  at a target out of reach AND off the plane, where
           both branches vanish, the arm stretched straight at it -- seeded
           from the real parts -- at the right distance, stopped as a
           minimum.'''
        fs = ' closest FAIL'
        d = tempfile.mkdtemp(prefix='ikbt_closest_')
        try:
            with open(os.path.join(d, 'FK_numericToyChecked.py'), 'w') as f:
                f.write(self.FK_TOY.replace('**IDENT**', 'ToyChecked'))
            path = write_checked_module(self.elbow_robot(), dirname=d)
            spec = importlib.util.spec_from_file_location('toy_closest', path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)

            #  reachable:  distance 0 at q0.  The tool frame fixes
            #  th_1 + th_2, so only branch 0 reaches T;  branch 1's seed
            #  polishes onto the same vector and says so.
            q0 = np.array([0.4, 1.2])
            T = mod.fk_ToyChecked(q0)
            C = mod.closest_ToyChecked(T, multistart=0)
            self.assertEqual(len(C), 2, fs + ' (reachable: not B dicts)')
            for s in C:
                self.assertLess(s['fk_error'], mod.ACCEPT_TOL, fs + ' (reachable: not 0)')
                self.assertEqual(s['source'], 'closest', fs)
            self.assertTrue(mod._same(C[0]['q'], q0), fs + ' (q0 missing)')
            self.assertEqual(C[0]['warnings'], [], fs + ' %s' % C[0]['warnings'])
            self.assertEqual(C[0]['iterations'], 0, fs + ' (an exact seed was moved)')

            #  out of reach (|P| = 2.5) and off the plane (Pz = 0.3), the
            #  hand turned to point at the target:  the answer is the arm
            #  straight, th_2 = 0, at distance sqrt(0.5^2 + 0.3^2)
            phi = 0.7
            Tf = np.eye(4)
            Tf[:2, :2] = [[np.cos(phi), -np.sin(phi)], [np.sin(phi), np.cos(phi)]]
            Tf[:3, 3] = [2.5 * np.cos(phi), 2.5 * np.sin(phi), 0.3]
            S = mod.solve_ToyChecked(Tf)
            self.assertFalse(any(s['exists'] for s in S),
                             fs + ' (test set-up: both branches should vanish)')
            C = mod.closest_ToyChecked(Tf)
            self.assertEqual(len(C), 2, fs + ' (out of reach: %d dicts, want 2)' % len(C))
            want = np.sqrt(0.5**2 + 0.3**2)
            for s in C:
                self.assertTrue(s['exists'], fs + ' (a vanished branch gave no seed)')
                self.assertAlmostEqual(s['fk_error'], want, places=9,
                                       msg=fs + ' (distance %r, want %r)' % (s['fk_error'], want))
                self.assertTrue(mod._same(s['q'], [phi, 0.0], 1e-6),
                                fs + ' (q %s, want the arm straight)' % s['q'])
            self.assertEqual(C[0]['warnings'], [], fs + ' %s' % C[0]['warnings'])
            self.assertIn('duplicate', C[1]['warnings'],
                          fs + ' (the duplicate is not flagged)')
        finally:
            shutil.rmtree(d, ignore_errors=True)


    def test_ckE_psi_dependence(self):
        '''psi_dependent() follows the solution graph, not the symbols:
           th_3v1 solved from T alone is constant in the assumed th_2, so a
           denominator sin(th_3v1) is a condition of T alone, while d_6v1,
           whose expression mentions th_2, moves with it, and so does
           everything solved from d_6v1.  A version never defined counts as
           moving, so a gap can only cost a warning.'''
        fs = 'psi_dependent'
        th_2, th_3v1, d_6v1, th_1v1, r_23, Py = sp.symbols('th_2 th_3v1 d_6v1 th_1v1 r_23 Py')
        defs = [('th_3v1', sp.atan2(r_23, Py)),
                ('d_6v1', (Py + sp.cos(th_2)) / r_23),
                ('th_1v1', sp.atan2(d_6v1, sp.sin(th_3v1))),
                ('th_4v1', sp.Symbol('th_9v1') + r_23)]
        dep = psi_dependent(defs, 'th_2')
        self.assertNotIn('th_3v1', dep, fs + ' (solved from T alone)')
        self.assertIn('d_6v1', dep, fs)
        self.assertIn('th_1v1', dep, fs + ' (solved from d_6v1)')
        self.assertIn('th_4v1', dep, fs + ' (an undefined version must count as moving)')
        #  target_watches() on a guarded closed form built from those defs
        cat = WatchCatalog({}, 1.0, set(), known='th_2')
        body = []
        for lhs, e in defs[:3]:
            g, _ = cat.rewrite(e, lhs[:4])
            body.append((lhs[:4], [(lhs, g)]))
        ks = target_watches({'body': body, 'cat': cat}, 'th_2')
        got = sorted((cat.entries[k]['form'], cat.entries[k]['condition']) for k in ks)
        self.assertEqual(got, [('atan2', 'r_23 = 0 and Py = 0'),
                               ('denominator', 'r_23 = 0')], fs + ' %s' % got)


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver035)
    unittest.TextTestRunner(verbosity=2).run(suite)


##   Self Tests
if __name__ == "__main__":
    run_test()
