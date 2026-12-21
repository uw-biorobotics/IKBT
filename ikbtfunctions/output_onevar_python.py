#!/usr/bin/python
#
#   output_onevar_python.py --  generated python for the ONE-VARIABLE method
#
#   The one-variable method answers a robot IKBT cannot solve outright by
#   assuming ONE of its unknowns is known and solving the rest in closed form.
#   That closed form is exact for the TRUE arm -- no DH parameter was touched --
#   but only where the assumed value is right, which is a 1-D set.  Finding it
#   is a 1-D search, and this module writes the code that does it.
#
#   WHAT THE USER GETS, for a one-variable robot called C-Arm:
#
#       IK_onevarC-Arm.py                <- the top level, the search
#         loads IK_conditionalC-Arm.py     closed form, th_6 as an argument
#         loads FK_numericC-Arm.py         the TRUE arm's FK
#
#   THREE FILES, NOT ONE, for the reason the hybrid method has four:  the thing
#   that can go wrong here is using the conditional closed form as though it
#   were an answer, and a file named for what it is makes that visible.
#
#   THE ENTRY POINT IS solve_<Robot>(T).  Unlike the hybrid method there is no
#   posture to choose between phases -- the search finds every branch that
#   reaches T and returns them all, so there is nothing for a caller to commit
#   to in the middle.  The pieces are exposed anyway (branches_at, errors,
#   error_curves), because a 1-D error curve is worth plotting when a pose
#   comes back unreachable.
#
#   HOW THE SEARCH WORKS.  See SEARCH_CORE below:  uniform sampling of the
#   assumed variable, local minima of the pose error bracketed per branch,
#   each bracket refined by golden section, and a minimum accepted only if it
#   reaches ZERO.  A reachable pose drives a true root to zero;  a dip that
#   stops short is an artifact of that branch, not a solution.
#
#   AND THEN THE WHOLE THING AGAIN AT TWICE THE RESOLUTION, until two
#   successive grids agree about the answer.  Two roots can sit closer
#   together than one sample spacing -- C-Arm has poses where they are 0.045
#   rad apart -- and a grid that steps over the pair returns one posture where
#   there are two, with nothing in the output to say so.  A fixed resolution
#   cannot rule that out;  a grid that is refined until the answer repeats
#   can, and costs little more, because the doubling re-uses every sample.
#
#   Friedman, D.C.W., Kowalewski, T., Jovanovic, R., Rosen, J. and Hannaford, B.
#   "Freeing the serial mechanism designer from inverse kinematic solvability
#   constraints", Applied Bionics and Biomechanics 7(3), 2010, 209-216.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os

import numpy as np
import sympy as sp

import ikbtbasics.kin_cl as kc
import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_python import py_identifier
from ikbtfunctions.solution_keys import docstring_lines, warning_block_py
from ikbtfunctions.output_hybrid_python import DLS_CORE
from ikbtfunctions.output_checked_python import WATCH_TOL
from ikbtfunctions.output_numeric_common import (DIR_NAME, MODULE_HEADER,
                                                 POSE_ERROR_CORE,
                                                 write_fk_module)


#  The constants of locate-seed-polish (a root beside a pole), written into
#  the generated search in both languages from here.  Their meaning:  the
#  comment above that section of SEARCH_CORE.
LOCATE_ITER = 60        # bisections of a denominator's sign change
WATCH_NEAR = 0.25       # an atan2 hypot below this on the grid is refined ...
WATCH_ZERO = 1e-2       # ... and is a break if it gets below this
SEED_DEPTH = 40         # samples down the halving ladder, each side of a break
SEED_STRIDE = 6         # every SEED_STRIDE-th of them seeds a polish
POLISH_REL = 1e-12      # the polish's tolerance, times L_reach
POLISH_ACCEPT_REL = 1e-9  # a polished root is kept only below this, times L_reach
POLISH_ITER = 30        # its budget ...
POLISH_FINISH = 50      # ... and the finish from the wrapped joints
TARGET_PROBES = 8       # values of the assumed variable a watch of T alone is read at
PERTURB = 1e-7          # repaired mode:  how far the target is moved off the condition


def search_domain(M, known, ndof=None):
    """(lo, hi, periodic) -- the interval the assumed variable is searched over.

       A revolute joint, and every sum-of-angles variable, is periodic on
       [-pi, pi):  that is the whole domain and the search is complete over it.

       A PRISMATIC joint has no such domain.  Nothing in a DH table records how
       far a slide travels, so the interval is a guess and is documented as one
       in the generated file:  +/- the sum of the arm's own lengths, which is
       past anything the mechanism can reach, at the cost of sampling a range
       that is mostly out of reach.  A user who knows the travel should narrow
       it -- that is why the bounds are module constants and an argument, not
       baked into the loop."""

    ndof = ndof or M.ndof
    syms = [str(s) for s in nik.joint_symbols(M, ndof)]
    vv = list(getattr(M, 'vv', None) or [])

    if known in syms and vv:
        i = syms.index(known)
        if i < len(vv) and not vv[i]:          # vv[i] == 0 -> prismatic
            pv = nik.pvals_numeric(M)
            reach = 0.0
            for r in range(ndof):
                for c in (1, 2):               # the a and d columns
                    try:
                        reach += abs(float(sp.Matrix(M.DH)[r, c].subs(pv)))
                    except (TypeError, ValueError):
                        pass
            reach = reach or 1.0
            return -reach, reach, False

    import math
    return -math.pi, math.pi, True

############################################################################
#
#   The following code blocks are used to construct robot-specific 1D search
#     script (IK_onevarC-Arm.py)
#

#  The search, emitted verbatim.  A generated module stands on numpy alone and
#  cannot import IKBT, so this is the only copy -- unlike the hybrid method's
#  damped least squares, which is also a library (ikbtbasics/numeric_ik.py)
#  because the hybrid branch is not its only caller.  Nothing but generated
#  code runs this, so a second copy would be one to keep in step for nobody.
#  TestSolver029 generates a module and exercises it instead.
SEARCH_CORE = '''

#############################################################
#
#   The 1-D search over the assumed variable
#
#   The closed form above solves every OTHER joint given a value for
#   KNOWN_VARIABLE.  Feed it the wrong value and it still returns joint
#   vectors -- they just do not reach the goal pose.  So the error between
#   the goal and where those joints actually put the arm is a function of
#   one variable, and the solutions of the true arm are its ZEROS.
#
#   SAMPLING IS A UNIFORM GRID, AND THE GRID IS HALVED UNTIL THE ANSWER
#   STOPS CHANGING.  Two solutions of a real arm can sit closer together in
#   the assumed variable than one sample spacing -- measured on C-Arm, the
#   arm this method comes from:  reachable poses whose roots are 0.045 rad
#   apart, against a spacing of 0.049 at 128 samples -- and a scan that steps
#   over such a pair sees one dip where
#   there are two and returns one posture where there are two.  Silently.
#   No fixed resolution can be ARGUED to be enough, so this does not argue
#   one:  it solves at n samples, again at 2n, and again, until two
#   successive resolutions return the SAME set of postures, or MAX_SAMPLES
#   is reached.  Doubling a uniform grid re-uses every point of the coarser
#   one -- n is a power of two, so the values are bit-identical -- and every
#   sample's error is cached, so the whole ladder costs little more than its
#   finest rung.  N_SAMPLES is where the ladder STARTS, not where it stops.
#
#   ONE ERROR CURVE PER BRANCH.  The closed form returns several branches
#   (elbow up/down, wrist flipped), and they are separate functions of the
#   assumed variable with separate zeros -- and separate domains, since a
#   branch vanishes where its own arcsin leaves [-1, 1].  Mixing them into
#   one curve would bracket minima that no single branch has.
#
#   ACCEPTED ONLY IF IT REACHES ZERO.  This is root finding wearing
#   minimisation's clothes:  a reachable pose drives a true solution's error
#   to zero, so a local minimum that stops above ACCEPT_TOL is a feature of
#   that branch's curve and not a solution.  Returning it would be worse
#   than returning nothing.
#
#############################################################


def sample_values(n_samples=N_SAMPLES, lo=None, hi=None):
    """`n_samples` evenly spaced values of the assumed variable, ASCENDING.

       A UNIFORM GRID.  On a periodic domain the two ends are the same point,
       so the top one is left off and there are exactly n_samples of them;  on
       a finite range both ends are wanted, so there are n_samples + 1.

       Written as lo + span * (k / n) rather than by accumulating a step:  for
       n a power of two, k / n is exact in binary and (2k) / (2n) is the SAME
       float, which is what lets the doubling ladder re-use the coarse grid's
       cached errors instead of recomputing them a bit away."""
    lo = SEARCH_LO if lo is None else lo
    hi = SEARCH_HI if hi is None else hi
    n = int(n_samples)
    span = hi - lo
    top = n if PERIODIC else n + 1
    return [lo + span * (k / float(n)) for k in range(top)]


def branches_at_**IDENT**(T, value):
    """Every closed-form branch at one assumed value.

       -> list of joint vectors, NDOF floats each, in JOINT_NAMES order and
       INCLUDING the assumed variable in its own chain position.  [] when the
       closed form reports the pose unreachable for that value, which is
       ordinary: a branch is defined on part of the range, not all of it."""

    T = np.matrix(np.asarray(T, dtype=float))
    try:
        #  errstate:  at some values of the assumed variable the closed form
        #  can divide by zero or take a root of a negative.  That is the
        #  branch being undefined there, which is the same answer as an
        #  arcsine out of range and is DATA, not a fault;  numpy would
        #  otherwise print a RuntimeWarning for each of a thousand samples.
        #  The non-finite result it produces is caught by the isfinite test in
        #  errors_**IDENT**().
        with np.errstate(all='ignore'):
            sols = cond_ik.ikin_**IDENT**_given(T, float(value))
    except Exception:
        #  A domain error inside the closed form means "not here", not "stop".
        return []
    if sols is False or sols is None:
        return []
    return [[float(v) for v in row] for row in sols]


def errors_**IDENT**(T, value):
    """Pose error of each branch at one assumed value;  np.inf where undefined.

       This is the function the search minimises, one entry per branch."""

    out = []
    for q in branches_at_**IDENT**(T, value):
        try:
            with np.errstate(all='ignore'):
                Tq = np.asarray(true_fk.fk_**IDENT**(q), dtype=float)
        except Exception:
            out.append(np.inf)
            continue
        if not np.all(np.isfinite(Tq)):
            out.append(np.inf)
            continue
        out.append(pose_error(Tq, T)[1])
    return out


def _cached_errors_**IDENT**(T, value, cache):
    """errors_**IDENT**(), with each result cached against its sample value.

       The doubling ladder revisits every coarse sample at every finer
       resolution, and a sample costs one closed-form solve plus one FK per
       branch.  Keyed on the float itself, which is exact across a doubling
       for a power-of-two n -- see sample_values()."""
    key = float(value)
    if key not in cache:
        cache[key] = errors_**IDENT**(T, key)
    return cache[key]


def _scan_**IDENT**(T, n_samples, cache):
    """(values, curves) at one resolution;  curves[branch][i] is the error.

       EVERY REAL SAMPLE GETS TWO NEIGHBOURS, so every one of them can be the
       middle of a bracket.  On a periodic domain that is a wrap:  the last
       sample is repeated below SEARCH_LO and the first above SEARCH_HI,
       without which a root sitting at either end is a minimum with only one
       neighbour and is never found -- a whole posture missing, silently.
       _wrap() puts anything found out there back inside.

       On a finite (prismatic) range there is nothing to wrap to, so the grid
       is extended by one step past each end instead:  the closed form is as
       evaluable there as anywhere, and a root found just outside a GUESSED
       range is worth more than a root not found."""

    values = sample_values(n_samples)
    if not values:
        return values, []
    cols = [_cached_errors_**IDENT**(T, t, cache) for t in values]
    if PERIODIC:
        span = SEARCH_HI - SEARCH_LO
        values = [values[-1] - span] + values + [values[0] + span]
        cols = [cols[-1]] + cols + [cols[0]]
    else:
        step = (SEARCH_HI - SEARCH_LO) / float(int(n_samples))
        lo_x, hi_x = values[0] - step, values[-1] + step
        values = [lo_x] + values + [hi_x]
        cols = ([_cached_errors_**IDENT**(T, lo_x, cache)] + cols
                + [_cached_errors_**IDENT**(T, hi_x, cache)])
    nb = max([len(c) for c in cols] or [0])
    curves = [[(c[b] if b < len(c) else np.inf) for c in cols]
              for b in range(nb)]
    return values, curves


def error_curves_**IDENT**(T, n_samples=N_SAMPLES):
    """The raw scan at ONE resolution:  (values, curves).

       For plotting, and for understanding a pose that comes back unreachable.
       solve_**IDENT**() does not stop at one resolution -- it climbs a ladder
       of them until the answer repeats."""
    return _scan_**IDENT**(T, n_samples, {})


def _golden(f, a, b, iters=80, xtol=1e-15):
    """Minimise f on [a, b] by golden section.  -> (x, f(x)).

       Golden section and not a derivative method:  near a solution the error
       is a V, not a parabola -- it is a norm going to zero -- so its slope
       jumps sign and nothing based on curvature behaves.  Unimodality on the
       bracket is all this needs.

       It stops early, when the bracket reaches float resolution (xtol):
       0.618**80 is far below it, so the last dozen-odd of `iters` passes
       would only decide between two floats that are equal.  The ladder in
       solve_**IDENT**() calls this many times per resolution, so that tail is
       worth not walking."""

    invphi = (5.0 ** 0.5 - 1.0) / 2.0
    invphi2 = (3.0 - 5.0 ** 0.5) / 2.0
    h = b - a
    c, d = a + invphi2 * h, a + invphi * h
    fc, fd = f(c), f(d)
    for _ in range(int(iters)):
        if h <= xtol * (1.0 + abs(a) + abs(b)):
            break
        if fc < fd:
            b, d, fd = d, c, fc
            h *= invphi
            c = a + invphi2 * h
            fc = f(c)
        else:
            a, c, fc = c, d, fd
            h *= invphi
            d = a + invphi * h
            fd = f(d)
    return (c, fc) if fc < fd else (d, fd)


def _local_minima(curve):
    """Indices i where curve dips:  curve[i] < curve[i-1] and <= curve[i+1].

       A neighbour of np.inf is allowed and is often where a real solution is:
       inf means the branch is undefined there, so the curve falls off a cliff
       at the edge of that branch's domain and the minimum sits against it.

       Index 0 and the last index are never candidates and do not need to be:
       _scan_**IDENT**() has already given every real sample two neighbours."""

    out = []
    for i in range(1, len(curve) - 1):
        if not np.isfinite(curve[i]):
            continue
        if curve[i] < curve[i - 1] and curve[i] <= curve[i + 1]:
            out.append(i)
    return out


def _wrap(t):
    """A value back into [SEARCH_LO, SEARCH_HI) on a periodic domain."""
    if not PERIODIC:
        return t
    span = SEARCH_HI - SEARCH_LO
    return SEARCH_LO + (t - SEARCH_LO) % span


def _dedup(found):
    """One entry per posture, keeping the most accurate of each.  Revolute
       joints are compared modulo 2*pi:  the closed form can return an angle
       outside [-pi, pi), and a polished root is wrapped into it.

       Two branches can converge on the same posture -- IKBT enumerates
       version combinations without discarding duplicates, and a bracket found
       from either side lands in the same place.  Same joints, same solution."""
    unique = []
    for s in sorted(found, key=lambda s: s['error']):
        if not any(np.max(np.abs(_wrap_q(np.array(s['q']) - np.array(u['q']))))
                   < DEDUP_TOL for u in unique):
            unique.append(s)
    return unique


def _roots_in_**IDENT**(T, values, curve, b, cache, tol, refine_iters):
    """Bracket every dip in one branch's sampled curve and refine it.

       -> the accepted ones, as solve()'s dicts.  This is the whole
       scan-then-optimise step, and it is used both on the global grid and on
       the narrow windows _hunt_near_**IDENT**() opens around what it finds."""

    def err_at(t):
        e = _cached_errors_**IDENT**(T, _wrap(t), cache)
        return e[b] if b < len(e) else np.inf

    out = []
    for i in _local_minima(curve):
        t_star, e_star = _golden(err_at, values[i - 1], values[i + 1],
                                 refine_iters)
        if e_star > tol:
            continue                     # a dip, not a root -- see the header
        t_star = _wrap(t_star)
        qs = branches_at_**IDENT**(T, t_star)
        if b >= len(qs):
            continue
        out.append({'q': qs[b], 'known_value': float(t_star),
                    'branch': int(b), 'error': float(e_star)})
    return out


def _hunt_near_**IDENT**(T, found, h, cache, tol, refine_iters,
                    fanout=16, rounds=3):
    """Look again, finely, in a window one grid step wide around each root.

       ROOTS COME IN CLOSE PAIRS, and a pair closer together than the sample
       spacing is one dip on the grid:  the search finds one of the two and
       nothing says the other is missing.  Refining the WHOLE grid until they
       separate is the general answer and solve() does that too, but it is
       luck -- two successive resolutions can both step over the same pair.

       This is the targeted answer, and it is not luck:  a root that a grid
       hides is by definition within one grid step of a root the grid found,
       so every root that IS found gets its neighbourhood re-scanned at
       `fanout` times the resolution.  Anything new found there is itself
       re-scanned, `fanout` times finer again, for `rounds` rounds.  The cost
       goes with the number of roots, not with the size of the domain."""

    known = list(found)
    frontier = list(found)
    for _ in range(int(rounds)):
        fresh = []
        for s in frontier:
            b, t0 = int(s['branch']), float(s['known_value'])
            vals = [t0 - h + 2.0 * h * (k / float(fanout))
                    for k in range(int(fanout) + 1)]
            curve = []
            for t in vals:
                e = _cached_errors_**IDENT**(T, _wrap(t), cache)
                curve.append(e[b] if b < len(e) else np.inf)
            for r in _roots_in_**IDENT**(T, vals, curve, b, cache, tol,
                                         refine_iters):
                if not any(np.max(np.abs(_wrap_q(np.array(r['q']) - np.array(u['q']))))
                           < DEDUP_TOL for u in known + fresh):
                    fresh.append(r)
        if not fresh:
            break
        known += fresh
        frontier = fresh
        h = h / float(fanout)
    return _dedup(known)


def _domain_edges(curve):
    """Adjacent index pairs where one sample is defined and the next is not.

       np.inf means the closed form had no answer there -- an arcsine out of
       range, a division by zero -- so a finite/infinite pair straddles the
       edge of this branch's domain."""
    out = []
    for i in range(len(curve) - 1):
        if np.isfinite(curve[i]) != np.isfinite(curve[i + 1]):
            out.append((i, i + 1))
    return out


def _hunt_edges_**IDENT**(T, values, curve, b, cache, tol, refine_iters,
                     bisect=40, depth=40):
    """Probe inward from every edge of this branch's domain, in halving steps.

       A BASIN CAN BE NARROWER THAN ANY AFFORDABLE GRID, and when it is, it is
       pressed against the edge of the branch's domain -- because that edge is
       where the closed form's denominators vanish and its arcsines leave
       range, so it is where the joint values, and the pose error built from
       them, move fastest.  Measured on C-Arm, the arm this method comes
       from:  with th_2 assumed, its d_1 goes as 1 / cos(th_2), with poses whose
       third and fourth solutions sit within 1e-3 of th_2 = +/- pi/2, a spike whose
       sides rise at a slope of 1000.  A uniform grid would need
       about six thousand points to see one, and approaching it from inside the
       curve RISES first, so the nearest sample is a local maximum and the
       ordinary scan never even brackets it.

       So: bisect each finite/infinite transition down to the edge, then walk
       back inward in halving steps, one grid step down to nothing.  A
       geometric ladder resolves a feature at any scale for the price of its
       logarithm."""

    def err_at(t):
        e = _cached_errors_**IDENT**(T, _wrap(t), cache)
        return e[b] if b < len(e) else np.inf

    out = []
    for i, j in _domain_edges(curve):
        if np.isfinite(curve[i]):
            inside, outside = values[i], values[j]
        else:
            inside, outside = values[j], values[i]
        step = abs(outside - inside)
        if not step:
            continue

        #  the edge itself, to a part in 2**bisect of one grid step
        near, far = inside, outside
        for _ in range(int(bisect)):
            mid = 0.5 * (near + far)
            if np.isfinite(err_at(mid)):
                near = mid
            else:
                far = mid

        inward = 1.0 if inside > outside else -1.0
        probes = sorted(near + inward * step * (0.5 ** k)
                        for k in range(int(depth)))
        out += _roots_in_**IDENT**(T, probes, [err_at(t) for t in probes], b,
                              cache, tol, refine_iters)
    return out


#############################################################
#
#   A root beside a pole of the closed form:  locate, seed, polish
#
#   A ROOT BESIDE A POLE OF THE CLOSED FORM IS A SPIKE NO GRID RESOLVES.
#   With th_6 assumed, C-Arm's d_1 has 1/cos(th_2) in it:  a pole in th_6,
#   finite at every sample, so the domain-edge probe never fires, and the
#   root beside it sits in a basin whose width shrinks with the distance
#   to the pole.  The arm is not singular there (cond(J) 18).
#
#   So the search does not look for that root on the error curve.  It looks
#   for the POLE, on curves that are smooth:  the closed form's own watch
#   values (watch_<R>_given in IK_conditional) -- a denominator's sign
#   change, bisected, or an atan2's hypot dipping to zero, golden-sectioned.
#   Then the branch, evaluated on a halving ladder either side of the break,
#   gives a SEED -- its lowest-error sample, no acceptance test -- and damped
#   least squares on the TRUE arm polishes it.  Accepted only at the same
#   tolerance as every other root.  The polished q carries its own value of
#   the assumed variable.
#
#############################################################


def _watches_**IDENT**(T, value, cache):
    """watch_<R>_given() at one value, cached;  None where it has none."""
    key = float(value)
    if key not in cache:
        fn = getattr(cond_ik, 'watch_**IDENT**_given', None)
        try:
            with np.errstate(all='ignore'):
                cache[key] = fn(T, key) if fn else None
        except Exception:
            cache[key] = None
    return cache[key]


def _watch_breaks_**IDENT**(T, values, b, wcache):
    """[(k, t*)]:  every break of branch b's watch values this grid brackets.

       A denominator:  a sign change between neighbouring samples, bisected.
       An atan2:  a local minimum of its hypot below WATCH_NEAR, refined by
       golden section and kept if it reaches WATCH_ZERO.  (A branch's
       arccosines and square roots end its domain, which the edge probe
       already handles.)"""
    slots = getattr(cond_ik, 'SLOT_WATCHES', None)
    table = getattr(cond_ik, 'WATCHES', None)
    if not slots or table is None or b >= len(slots):
        return []

    def w_at(t, j):
        w = _watches_**IDENT**(T, _wrap(t), wcache)
        if w is None or b >= len(w) or j >= len(w[b]):
            return float('nan')
        return float(w[b][j])

    out = []
    for j, k in enumerate(slots[b]):
        form = table[k][1]
        col = [w_at(t, j) for t in values]
        if form == 'denominator':
            for i in range(len(col) - 1):
                a, c = col[i], col[i + 1]
                if not (np.isfinite(a) and np.isfinite(c)) or a * c > 0:
                    continue
                lo, hi, f_lo = values[i], values[i + 1], a
                for _ in range(LOCATE_ITER):
                    mid = 0.5 * (lo + hi)
                    f_mid = w_at(mid, j)
                    if not np.isfinite(f_mid) or f_mid == 0.0:
                        lo = hi = mid
                        break
                    if (f_mid < 0) == (f_lo < 0):
                        lo, f_lo = mid, f_mid
                    else:
                        hi = mid
                out.append((k, 0.5 * (lo + hi)))
        elif form == 'atan2':
            def f(t, j=j):
                v = w_at(t, j)
                return v if np.isfinite(v) else np.inf
            for i in _local_minima(col):
                if not col[i] < WATCH_NEAR:
                    continue
                t_star, v = _golden(f, values[i - 1], values[i + 1])
                if v < WATCH_ZERO:
                    out.append((k, t_star))
    return out


def _wrap_q(q):
    """Revolute joints into [-pi, pi);  prismatic ones as they are."""
    q = np.asarray(q, dtype=float)
    return np.where(REVOLUTE, (q + np.pi) % (2 * np.pi) - np.pi, q)


def _polish_breaks_**IDENT**(T, values, b, cache, wcache, tol, step):
    """Every root beside a break of branch b, polished on the true arm.

       THE SEEDS ARE LADDER SAMPLES AT A FIXED STRIDE, NOT DIPS OF THE ERROR.
       A root delta from a pole sits in a basin about delta**2 wide in the
       assumed variable, so the error along the ladder rises monotonically
       toward the pole and shows no dip at all.  But every joint other than
       the one with the pole is already right there, and measured on C-Arm,
       damped least squares on the true arm reaches the root from every
       ladder sample between about 2**-6 and 2**-25 of a grid step.  So every
       SEED_STRIDE-th sample is polished, and the local minima of the error
       along the ladder as well (two roots on one side of a pole).

       A break is the same pole at every resolution of the doubling ladder,
       so the breaks are LOCATED once, on the first (coarsest) grid -- a sign
       change and a V-shaped dip of a smooth watch value both show there --
       and their polished roots are cached:  each runs once per target."""
    out = []
    pcache = cache.setdefault('polish', {})
    bcache = cache.setdefault('breaks', {})
    if b not in bcache:
        breaks = []
        for k, t_star in _watch_breaks_**IDENT**(T, values, b, wcache):
            #  one pole often shows in several watch values (C-Arm:  th_3's
            #  and d_1's denominators are both cos(th_2))
            if not any(abs(t_star - t) < 1e-9 for _, t in breaks):
                breaks.append((k, t_star))
        bcache[b] = breaks
    for k, t_star in bcache[b]:
        key = (int(b), round(float(t_star), 9))
        if key not in pcache:
            pcache[key] = _polish_near_**IDENT**(T, b, k, t_star, cache, tol, step)
        out += pcache[key]
    return out


def _polish_near_**IDENT**(T, b, k, t_star, cache, tol, step):
    found = []
    for side in (-1.0, 1.0):
        ts = [_wrap(t_star + side * step * 0.5 ** m) for m in range(SEED_DEPTH)]
        es = []
        for t in ts:
            e = _cached_errors_**IDENT**(T, t, cache)
            es.append(e[b] if b < len(e) else np.inf)
        picks = set(range(0, len(ts), SEED_STRIDE))
        for i, e in enumerate(es):
            left = es[i - 1] if i > 0 else np.inf
            right = es[i + 1] if i + 1 < len(es) else np.inf
            if np.isfinite(e) and e < left and e <= right:
                picks.add(i)
        for i in sorted(picks):
            if not np.isfinite(es[i]):
                continue
            qs = branches_at_**IDENT**(T, ts[i])
            if b >= len(qs):
                continue
            for r in _polish_one_**IDENT**(T, qs[b], b, k, tol):
                if not any(np.max(np.abs(_wrap_q(np.array(r['q']) - np.array(u['q']))))
                           < DEDUP_TOL for u in found):
                    found.append(r)
    return found


def _polish_one_**IDENT**(T, seed, b, k, tol):
    """One seed polished on the true arm:  [root dict], or [] if it does not
       reach tol."""
    T = np.asarray(T, dtype=float)
    r = solve_numeric(true_fk.fk_**IDENT**, true_fk.jacobian_**IDENT**, seed, T,
                      w_rot=W_ROT, tol=POLISH_TOL, max_iter=POLISH_ITER)
    #  FINISH FROM THE WRAPPED JOINTS.  A seed beside a pole starts with that
    #  joint far off (1/delta), and the first damped steps can throw the
    #  revolute joints out to tens of thousands of radians (C-Arm:  6e4),
    #  where sin and cos are good to only ~1e-11:  the polish stalls there,
    #  accepted but short of POLISH_TOL, a few 1e-6 from the same vector
    #  polished from another seed, which the dedup then cannot merge.
    #  Wrapped, it finishes in a step or two.
    if tol >= r['metric'] > POLISH_TOL:
        r = solve_numeric(true_fk.fk_**IDENT**, true_fk.jacobian_**IDENT**,
                          _wrap_q(r['q']), T, w_rot=W_ROT, tol=POLISH_TOL,
                          max_iter=POLISH_FINISH)
    q = _wrap_q(r['q'])
    try:
        e = pose_error(np.asarray(true_fk.fk_**IDENT**(q), dtype=float), T)[1]
    except Exception:
        return []
    #  A POLISHED ROOT MUST CONVERGE, to POLISH_ACCEPT, not merely pass tol.
    #  A genuine root beside a pole polishes to ~1e-15.  One that stops short
    #  is at or near an arm singularity, where damped least squares slides
    #  toward the singular set and stops at points that are NOT solutions,
    #  each passing tol (ArmRobo at th_3 ~ 0:  cond(J) 1e7-1e8, fk_error
    #  4e-8, dozens of them per target).
    if not e <= min(tol, POLISH_ACCEPT):
        return []
    return [{'q': [float(v) for v in q], 'known_value': _wrap(float(q[KNOWN_INDEX])),
             'branch': int(b), 'error': float(e), 'polished': k}]


def _solve_at_**IDENT**(T, n_samples, cache, tol, refine_iters):
    """Every root found at ONE global resolution.  -> what solve() returns.

       Four passes, because roots hide in four ways.  The GRID finds the
       ordinary ones.  The DOMAIN EDGES are probed geometrically, because a
       spike too narrow for the grid is pressed against one of them.  The
       BREAKS of the closed form (its watch values) are located and a seed
       beside each is polished on the true arm, because a spike beside a
       pole is narrower still and pressed against nothing the curve shows.
       And then the neighbourhood of everything found so far is re-scanned,
       because a root the grid stepped over is within one step of a root it
       did not."""

    values, curves = _scan_**IDENT**(T, n_samples, cache)
    step = (SEARCH_HI - SEARCH_LO) / float(int(n_samples))
    wcache = cache.setdefault('watch', {})

    found = []
    for b, curve in enumerate(curves):
        found += _roots_in_**IDENT**(T, values, curve, b, cache, tol,
                                refine_iters)
        found += _hunt_edges_**IDENT**(T, values, curve, b, cache, tol,
                                  refine_iters)
        found += _polish_breaks_**IDENT**(T, values, b, cache, wcache, tol,
                                     step)

    return _hunt_near_**IDENT**(T, _dedup(found), step, cache, tol, refine_iters)


def _same_postures(a, b):
    """Do two solution lists describe the same set of postures?"""
    if len(a) != len(b):
        return False
    for s in a:
        if not any(np.max(np.abs(_wrap_q(np.array(s['q']) - np.array(u['q']))))
                   < DEDUP_TOL for u in b):
            return False
    return True


def _as_solution_**IDENT**(s, T, n, settled):
    """One accepted root as the dict every IK entry point returns
       (ikbtfunctions/solution_keys.py).  fk_error is RE-MEASURED from the q
       returned, as on the other paths, not the minimum the search accepted.
       Revolute joints are returned in [-pi, pi)."""
    q = _wrap_q(s['q'])
    T = np.asarray(T, dtype=float)
    try:
        fk_error = float(pose_error(np.asarray(true_fk.fk_**IDENT**(q),
                                               dtype=float), T)[1])
    except Exception:
        fk_error = float('nan')
    cond = getattr(true_fk, 'cond_**IDENT**', None)
    try:
        cond_J = float(cond(q)) if cond else float('nan')
    except Exception:
        cond_J = float('nan')
    out = {'q': q, 'branch': int(s['branch']), 'exists': True,
           'undefined': [], 'source': 'onevar', 'alternates': [],
           'fk_error': fk_error, 'cond_J': cond_J, 'degenerate': False,
           'watch': [], 'warnings': [],
           'known_value': float(s['known_value']), 'n_samples': int(n)}
    if not settled:
        _warn(out, 'may_be_incomplete')
    #  A root found by polishing beside a break of the closed form says
    #  which break, in `watch`, and is marked `degenerate`:  it sits near a
    #  condition where the formula, not necessarily the arm, fails.
    watch = []
    if 'polished' in s:
        k = s['polished']
        w = cond_ik.WATCHES[k]
        watch = [{'variable': w[0], 'form': w[1], 'condition': w[2],
                  'value': float('nan')}]
        try:
            row = cond_ik.watch_**IDENT**_given(T, float(s['known_value']))
            j = cond_ik.SLOT_WATCHES[int(s['branch'])].index(k)
            watch[0]['value'] = float(row[int(s['branch'])][j])
        except Exception:
            pass
        if cond_J > SINGULAR_COND:
            _warn(out, 'arm_singular')
    out['watch'], out['degenerate'] = watch, bool(watch)
    return out


def _target_breaks_**IDENT**(T):
    """The degenerate conditions of T ALONE that T is near:  watch dicts for
       the watch values in TARGET_WATCHES (IK_conditional) below WATCH_TOL.

       Such a watch value is the same at every value of the assumed
       variable, so the search's grid cannot locate it, and near it the
       closed form loses precision at every value tried:  roots come back
       imprecise or not at all (ArmRobo's d_6 divides by r_23).
       Read at TARGET_PROBES values, keeping the smallest finite magnitude,
       so a branch undefined at one value cannot hide it."""
    fn = getattr(cond_ik, 'watch_**IDENT**_given', None)
    ks = set(getattr(cond_ik, 'TARGET_WATCHES', None) or [])
    if fn is None or not ks:
        return []
    best = {}
    for i in range(TARGET_PROBES):
        v = SEARCH_LO + (SEARCH_HI - SEARCH_LO) * (i + 0.5) / TARGET_PROBES
        try:
            with np.errstate(all='ignore'):
                rows = fn(T, v)
        except Exception:
            continue
        for b, row in enumerate(rows):
            for j, k in enumerate(cond_ik.SLOT_WATCHES[b]):
                x = abs(row[j])
                if k in ks and x == x and x < best.get(k, float('inf')):
                    best[k] = x
    return [{'variable': cond_ik.WATCHES[k][0], 'form': cond_ik.WATCHES[k][1],
             'condition': cond_ik.WATCHES[k][2], 'value': float(best[k])}
            for k in sorted(best) if best[k] < WATCH_TOL]


def _perturb_T(T, rng, eps):
    """T rotated by eps radians about a random axis and moved eps in a
       random direction, as the symbolic path's repaired mode does."""
    a = rng.normal(size=3)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    Rp = np.eye(3) + np.sin(eps) * K + (1 - np.cos(eps)) * K @ K
    Tp = np.array(T, dtype=float)
    Tp[:3, :3] = Rp @ Tp[:3, :3]
    d = rng.normal(size=3)
    Tp[:3, 3] += eps * d / np.linalg.norm(d)
    return Tp


def _repair_target_**IDENT**(T, out, n, n_samples, tol, refine_iters, max_samples):
    """Repaired mode, near a degenerate condition of T alone:  search again
       at a target moved PERTURB off T, where the closed form is regular,
       and polish each root found there on the true arm against T;  the
       search's own roots at T are polished too, since the closed form is
       imprecise there.  Roots not already found are added, source
       'repaired'.  The same perturb-and-polish as the symbolic path's
       repaired mode.  The move is drawn
       again (up to 8 times) while the moved target is still near the
       condition:  a move along it does not help.  Deterministic:  the
       random numbers restart on every call."""
    rng = np.random.default_rng(0)
    for _ in range(8):
        Tp = _perturb_T(T, rng, PERTURB)
        if not _target_breaks_**IDENT**(Tp):
            break
    seeds = [(s['q'], s['branch']) for s in out]
    seeds += [(s['q'], s['branch']) for s in
              _search_**IDENT**(Tp, n_samples, tol, refine_iters, max_samples)[0]]
    found = []
    for q0, b in seeds:
        for r in _polish_one_**IDENT**(T, q0, b, None, tol):
            q = np.array(r['q'])
            if any(np.max(np.abs(_wrap_q(q - f['q']))) < DEDUP_TOL for f in found):
                continue
            del r['polished']
            d = _as_solution_**IDENT**(r, T, n, True)
            d['source'] = 'repaired'
            found.append(d)
    #  a root of the search at T that did not polish stays as it was
    for s in out:
        if not any(np.max(np.abs(_wrap_q(s['q'] - f['q']))) < 1e-4 for f in found):
            found.append(s)
    return found


def _warn_target_**IDENT**(T, out, n):
    """Mark every solution degenerate_target where T is near a degenerate
       condition of T alone.  An empty answer says so too:  one dict with
       exists False, so [] keeps meaning nothing found AND nothing near."""
    near = _target_breaks_**IDENT**(np.asarray(T, dtype=float))
    if not near:
        return out
    if not out:
        out = [{'q': np.full(NDOF, np.nan), 'branch': -1, 'exists': False,
                'undefined': [], 'source': 'onevar', 'alternates': [],
                'fk_error': float('nan'), 'cond_J': float('nan'),
                'degenerate': True, 'watch': [], 'warnings': [],
                'known_value': float('nan'), 'n_samples': int(n)}]
    for s in out:
        s['degenerate'] = True
        s['watch'] = s['watch'] + [dict(w) for w in near]
        _warn(s, 'degenerate_target')
        _warn(s, 'may_be_incomplete')    # the search can miss postures here
    return out


def _search_**IDENT**(T, n_samples, tol, refine_iters, max_samples):
    """The doubling ladder:  (roots, resolution reached, settled)."""
    cache = {}
    n = max(2, int(n_samples))
    prev = None
    while True:
        sols = _solve_at_**IDENT**(T, n, cache, tol, refine_iters)
        settled = prev is not None and _same_postures(prev, sols)
        if settled or 2 * n > int(max_samples):
            return sols, n, settled
        prev = sols
        n *= 2


def solve_**IDENT**(T, n_samples=N_SAMPLES, tol=None, refine_iters=80,
               max_samples=MAX_SAMPLES, repair=False):
    """Goal pose T (4x4) -> every joint-solution-vector that reaches it.

       A list of dicts, one per root found (ikbtfunctions/solution_keys.py):

**KEYS**

       THE RESOLUTION IS NOT ASSUMED, IT IS REACHED.  A pair of roots closer
       together than one sample spacing looks exactly like a single root until
       the grid is fine enough to separate them, and the arms this method
       exists for do have such poses -- so a single-resolution answer is a
       guess.  Two things check it.  Globally, the scan runs at n_samples,
       then at 2*n_samples, and on up, and returns as soon as two successive
       resolutions agree about the whole set of postures.  Locally, and this
       is the one that is not luck, _hunt_near_**IDENT**() re-scans the
       neighbourhood of every root that IS found at far higher resolution,
       because a root the grid hides is within one grid step of one it did
       not.

       max_samples is where the checking gives up.  The solutions returned
       there are still SOUND -- every one of them reaches T to within tol --
       but their completeness is once again unproven:  each carries the
       warning may_be_incomplete.  Raise it for a pose whose count looks wrong.

       [] means no solution was FOUND, which is not quite "unreachable".
       Near a degenerate condition of T alone every dict carries the warnings
       degenerate_target and may_be_incomplete and the condition in watch,
       and where nothing was found the list holds one dict with exists False
       saying so.

       repair=True:  there, the search is run again at a target moved
       PERTURB off T and its roots polished back onto T, which recovers
       the postures the closed form loses precision on (source
       'repaired').  Away from such a condition repair changes nothing."""

    tol = ACCEPT_TOL if tol is None else tol
    T = np.asarray(T, dtype=float)
    sols, n, settled = _search_**IDENT**(T, n_samples, tol, refine_iters,
                                    max_samples)
    out = [_as_solution_**IDENT**(s, T, n, settled) for s in sols]
    if repair and _target_breaks_**IDENT**(T):
        out = _repair_target_**IDENT**(T, out, n, n_samples, tol, refine_iters,
                                    max_samples)
    return _warn_target_**IDENT**(T, out, n)


def solve_**IDENT**_labeled(T, n_samples=N_SAMPLES, tol=None):
    """solve_**IDENT**(), with each q keyed by joint name."""
    out = []
    for s in solve_**IDENT**(T, n_samples=n_samples, tol=tol):
        s = dict(s)
        s['q'] = dict(zip(JOINT_NAMES, s['q']))
        out.append(s)
    return out
'''


MAIN_BLOCK = '''

#
#    TEST CODE:  pick a pose the arm can reach, and go back to it
#
#    THE POSE IS RANDOM AND THE SEED IS PRINTED.  A fixed seed exercises one
#    pose forever, and what goes wrong here is pose-dependent -- a pair of
#    roots too close for the starting grid, a branch undefined over most of
#    the range.  Pass the printed seed back to get the same pose again:
#
#        python3 IK_onevar**ROBOT**.py <seed>
#
if __name__ == "__main__":

    import random
    import sys

    seed = int(sys.argv[1]) if len(sys.argv) > 1 else random.randrange(10 ** 9)
    random.seed(seed)
    q_true = [random.uniform(-1.0, 1.0) for _ in range(NDOF)]
    T = true_fk.fk_**IDENT**(q_true)

    print('%s:  searching over %s in [%.3f, %.3f]   (seed %d)'
          % (ROBOT, KNOWN_VARIABLE, SEARCH_LO, SEARCH_HI, seed))
    print('  a reachable pose, from joints:')
    print('   ', dict(zip(JOINT_NAMES, [round(v, 4) for v in q_true])))

    sols = solve_**IDENT**(T)
    for w in sorted({w for s in sols for w in s['warnings']}):
        print(f'  warning {w}:  {WARNING_MEANING[w]}')
    sols = [s for s in sols if s['exists']]
    print('  %d solution(s) found, at %d samples:'
          % (len(sols), sols[0]['n_samples'] if sols else N_SAMPLES))

    #  THE ERROR IS RE-MEASURED HERE, from the joint vector actually returned.
    #  The search's own number is what it accepted;  a self-test that prints
    #  that number is testing nothing.
    worst = 0.0
    for s in sols:
        e = pose_error(np.asarray(true_fk.fk_**IDENT**(s['q']), dtype=float),
                       np.asarray(T, dtype=float))[1]
        worst = max(worst, e)
        print('    %s = %8.4f   error %.3e' % (KNOWN_VARIABLE,
                                               s['known_value'], e))
        print('      ', dict(zip(JOINT_NAMES, [round(float(v), 4) for v in s['q']])))
    if sols:
        print('  worst round-trip error %.3e   (accept tolerance %.1e)'
              % (worst, ACCEPT_TOL))
        #  the pose was built from q_true, so q_true had better be among them
        near = min(max(abs(a - b) for a, b in zip(s['q'], q_true))
                   for s in sols)
        if near >= 1e-6:
            print('  The random starting pose is MISSING -- the closest is %.1e away' % near)
    else:
        print('    none -- try a larger max_samples')
'''


def write_onevar_top(M, name, known, dirname=DIR_NAME, n_samples=128,
                     max_samples=4096):
    '''Write IK_onevar<name>.py -- the 1-D search over the assumed variable.

       M            the TRUE arm's mechanism (nothing here is approximated)
       name         the robot the user asked about
       known        the variable the closed form assumes is known, e.g. 'th_2'
       n_samples    where the resolution ladder starts
       max_samples  where it gives up looking for more

       Returns the path written.'''

    ident = py_identifier(name)
    #  BOTH ROUNDED UP TO A POWER OF TWO.  The ladder doubles, and it only
    #  re-uses the coarse grid's cached errors when lo + span*(2k)/(2n) is the
    #  same float as lo + span*k/n -- which it is exactly when n is a power of
    #  two.  Off a power of two the answers are the same and the work is not.
    n_samples = 1 << max(1, int(n_samples) - 1).bit_length()
    max_samples = max(n_samples, 1 << max(1, int(max_samples) - 1).bit_length())
    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    #  L_reach, never 0 (a pure wrist gets 1.0):  w_rot scales the acceptance
    #  tolerance, which at 0 would be a test no root can pass.
    w_rot = nik.L_reach(M)
    lo, hi, periodic = search_domain(M, known, ndof)

    if not os.path.isdir(dirname):      #  generated dir, not in a fresh clone
        os.makedirs(dirname)

    path = os.path.join(dirname, 'IK_onevar%s.py' % name)
    with open(path, 'w') as f:
        hdr = MODULE_HEADER.replace('**WHAT**',
                          'ONE-VARIABLE inverse kinematics for %s' % name)
        print(hdr, file=f)

        #  THE COMPANION MODULES ARE LOADED BY PATH, not imported by name.
        #  ("Sibling" below = the other generated modules for this robot, which
        #  sit in the same directory:  IK_conditional<Robot>.py and
        #  FK_numeric<Robot>.py.)
        #
        #  A robot name is not always a python identifier -- 'C-Arm' and
        #  'Raven-II' are not -- so `import IK_conditionalC-Arm` is a syntax
        #  error.  The file names keep the robot's real name, because that is
        #  what makes a directory listing readable, and the loader below takes
        #  the strain instead.
        print('import os', file=f)
        print('import importlib.util', file=f)
        print('', file=f)
        print('_HERE = os.path.dirname(os.path.abspath(__file__))', file=f)
        print('''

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

''', file=f)
        print("cond_ik = _sibling('IK_conditional%s.py', 'onevar_cond_%s')"
              % (name, ident), file=f)
        print("true_fk = _sibling('FK_numeric%s.py', 'onevar_fk_%s')"
              % (name, ident), file=f)
        print('', file=f)

        print('''
#############################################################
#
#   READ THIS FIRST.
#
#   %s could not be solved in closed form outright.  What
#   IK_conditional%s.py holds is a closed form for every OTHER
#   joint, given a value of %s -- exact for THIS arm, no DH parameter
#   changed, but only where that value is right.
#
#   solve_%s(T) is the entry point:  it searches %s for the
#   values that are right, and returns complete joint vectors that reach T.
#   A joint vector taken straight from the conditional closed form, at a
#   value you picked yourself, does NOT put the robot at the pose you asked
#   for.
#
#############################################################
''' % (name, name, known, ident, known), file=f)

        print('ROBOT          = %r' % name, file=f)
        print('KNOWN_VARIABLE = %r' % known, file=f)
        print('#  Chain order -- what a q vector is, and what comes back.', file=f)
        print('JOINT_NAMES    = %r' % jnames, file=f)
        print('NDOF           = %d' % ndof, file=f)
        print('', file=f)
        print('#  One L_reach (half the arm stretched out) per radian:  the weight', file=f)
        print('#  that puts position error and orientation error in comparable', file=f)
        print('#  units, the same for a small arm and a large one.  Meters.', file=f)
        print('W_ROT          = %r' % float(w_rot), file=f)
        print('', file=f)
        if periodic:
            print('#  %s is periodic, so this is the WHOLE domain:  there is'
                  % known, file=f)
            print('#  nothing outside it to search.', file=f)
        else:
            print('#  %s is PRISMATIC and its travel is not recorded anywhere in'
                  % known, file=f)
            print('#  a DH table, so these bounds are a guess:  the sum of the', file=f)
            print("#  arm's own lengths, which is past anything it can reach.", file=f)
            print('#  Narrow them to the real travel if you know it -- the search', file=f)
            print('#  spends its samples evenly over whatever range it is given.', file=f)
        print('SEARCH_LO      = %r' % float(lo), file=f)
        print('SEARCH_HI      = %r' % float(hi), file=f)
        print('PERIODIC       = %r' % bool(periodic), file=f)
        print('', file=f)
        print('#  Where the resolution ladder STARTS.  solve() scans at this', file=f)
        print('#  many samples, then twice as many, until two grids running agree', file=f)
        print('#  about the answer -- so this is a starting cost, not a limit on', file=f)
        print('#  what can be found.  A sample costs one closed-form solve plus', file=f)
        print('#  one FK per branch.', file=f)
        print('N_SAMPLES      = %d' % int(n_samples), file=f)
        print('', file=f)
        print('#  ... and where it gives up.  Reaching this means the answer was', file=f)
        print('#  still changing:  the solutions returned are sound, but there', file=f)
        print('#  may be more of them.  Both are powers of two, which is what', file=f)
        print('#  makes a doubling re-use the coarser grid exactly.', file=f)
        print('MAX_SAMPLES    = %d' % int(max_samples), file=f)
        print('', file=f)
        print('#  A refined minimum is a SOLUTION only if it gets this close --', file=f)
        print('#  a millionth of L_reach.  Loose enough to survive float', file=f)
        print('#  noise in the closed form, tight enough that a local dip which', file=f)
        print('#  is not a root cannot pass.', file=f)
        print('ACCEPT_TOL     = %r' % (1e-6 * float(w_rot)), file=f)
        print('', file=f)
        print('#  Two solutions closer than this in every joint are one solution.',
              file=f)
        print('DEDUP_TOL      = 1e-6', file=f)
        print('', file=f)
        print('#  Locate, seed, polish (a root beside a pole):  how finely a break', file=f)
        print('#  is bisected;  an atan2 hypot below WATCH_NEAR on the grid is', file=f)
        print('#  refined, and a break if it reaches WATCH_ZERO;  how far down the', file=f)
        print('#  halving ladder a seed is sought;  and the polish on the true arm.', file=f)
        print('LOCATE_ITER    = %d' % LOCATE_ITER, file=f)
        print('WATCH_NEAR     = %r' % WATCH_NEAR, file=f)
        print('WATCH_ZERO     = %r' % WATCH_ZERO, file=f)
        print('SEED_DEPTH     = %d' % SEED_DEPTH, file=f)
        print('SEED_STRIDE    = %d' % SEED_STRIDE, file=f)
        print('POLISH_TOL     = %r' % (POLISH_REL * float(w_rot)), file=f)
        print('POLISH_ACCEPT  = %r' % (POLISH_ACCEPT_REL * float(w_rot)), file=f)
        print('POLISH_ITER    = %d' % POLISH_ITER, file=f)
        print('POLISH_FINISH  = %d' % POLISH_FINISH, file=f)
        print('SINGULAR_COND  = 1e8', file=f)
        print('', file=f)
        print('#  A watch value of T alone (TARGET_WATCHES) below WATCH_TOL:  the', file=f)
        print('#  target is near a degenerate condition no grid can locate.  It is', file=f)
        print('#  the same at every value, so it is read at TARGET_PROBES of them.', file=f)
        print('WATCH_TOL      = %r' % WATCH_TOL, file=f)
        print('TARGET_PROBES  = %d' % TARGET_PROBES, file=f)
        print('#  Repaired mode:  how far the target is moved off such a condition.', file=f)
        print(f'PERTURB        = {PERTURB!r}', file=f)
        print('KNOWN_INDEX    = %d' % jnames.index(known), file=f)
        print('REVOLUTE       = np.array(%r)' % [bool(M.vv[i] == 1) for i in range(ndof)], file=f)

        print(POSE_ERROR_CORE, file=f)
        print(DLS_CORE, file=f)
        print(warning_block_py(('onevar',)), file=f)
        print(SEARCH_CORE.replace('**IDENT**', ident)
                         .replace('**KEYS**', '\n'.join(
                             docstring_lines(path='onevar'))), file=f)
        print(MAIN_BLOCK.replace('**IDENT**', ident)
                        .replace('**ROBOT**', name), file=f)

    return path


#####################################################################
#
#   Test code
#

import math
import shutil
import tempfile
import importlib.util
import unittest


class TestSolver029(unittest.TestCase):
    '''The one-variable code generator:  the search range, and the search.

       THE SEARCH IS TESTED ON A TOY, not on a robot.  Every piece of it --
       sampling, the per-branch curves, bracketing, the wrap, the refinement,
       what is accepted -- is generic, and a toy whose roots are known by
       arithmetic pins all of it in a second.  Generating a real robot's search
       means solving a real robot first, which is minutes and belongs where the
       rest of the end-to-end checking is:  scripts/numerical_closed_loop_sol_check.py,
       which round-trips C-Arm through exactly these generated files.'''

    def setUp(self):
        print('\n\n==========  Test one-variable code generator  ============')
        return

    def runTest(self):
        self.test_ovgA_revolute_range_is_the_whole_circle()
        self.test_ovgB_prismatic_range_is_a_documented_guess()
        self.test_ovgC_search_finds_every_root()
        self.test_ovgD_a_dip_that_is_not_a_root_is_rejected()
        self.test_ovgE_roots_at_the_wrap_are_found()
        self.test_ovgF_two_roots_inside_one_sample_gap()
        self.test_ovgG_a_root_at_the_end_of_a_finite_range()
        self.test_ovgH_a_spike_against_the_edge_of_a_domain()
        self.test_ovgI_a_root_beside_a_pole()

    #  -------------------------------------------------  test set-up

    @staticmethod
    def mech(dh, vv, pvals=None):
        '''A REAL mechanism -- __init__ does no FK, so it costs no more than
           a fake would, and it carries .ndof.'''
        M = kc.mechanism(dh, [], vv)
        M.pvals = pvals or {}
        return M

    def two_link(self, prismatic=False):
        """A 2-joint planar arm, padded to 6 DH rows like every real table."""
        th_1, th_2 = sp.symbols('th_1 th_2')
        d_1 = sp.Symbol('d_1')
        first = d_1 if prismatic else th_1
        rows = [[0, sp.Integer(0), first if prismatic else sp.Integer(0),
                 sp.Integer(0) if prismatic else th_1],
                [0, sp.Integer(2), sp.Integer(0), th_2]]
        rows += [[0, sp.Integer(0), sp.Integer(0), sp.Integer(0)]
                 for _ in range(4)]
        vv = [0 if prismatic else 1, 1, 1, 1, 1, 1]
        return TestSolver029.mech(sp.Matrix(rows), vv, {d_1: 1})

    #  A toy pair of sibling modules.  The FK reports the SECOND joint as an x
    #  displacement, so the pose error of a branch is |q[1]|, and the branches
    #  below make that a function of the assumed variable with roots we know.
    FK_TOY = '''
import numpy as np


JOINT_NAMES = ['th_1', 'th_2']
NDOF = 2


def fk_**IDENT**(q):
    th_1, th_2 = [float(v) for v in q]
    return np.array([[1.0, 0.0, 0.0, th_2],
                     [0.0, 1.0, 0.0, 0.0],
                     [0.0, 0.0, 1.0, 0.0],
                     [0.0, 0.0, 0.0, 1.0]], dtype=float)
'''

    #  branch 0:  sin(3t), zero at every multiple of pi/3  -> 6 roots in [-pi, pi)
    #  branch 1:  t/2,     zero at 0                       -> the same posture
    #                                                          as one of those,
    #                                                          so it is dropped
    #  branch 2:  1 + cos(t)/2, never below 0.5             -> dips, never a root
    IK_TOY = '''
import numpy as np


KNOWN_VARIABLE = 'th_1'


def ikin_**IDENT**_given(T, th_1):
    t = float(th_1)
    return [[t, np.sin(3.0 * t)],
            [t, 0.5 * t],
            [t, 1.0 + 0.5 * np.cos(t)]]
'''

    #  Two roots 0.02 apart.  The error is |(t - 0.40)(t - 0.42)|, whose hump
    #  between them tops out at 1e-4 -- far above ACCEPT_TOL, so this really is
    #  two roots and not one -- but 0.02 is under the sample spacing of any
    #  grid coarser than 512 points, so a single-resolution scan sees one dip.
    #  This is C-Arm's failure in miniature:  it has poses whose roots are 0.045
    #  apart against a spacing of 0.049.
    IK_TOY_PAIR = '''
import numpy as np


KNOWN_VARIABLE = 'th_1'


def ikin_**IDENT**_given(T, th_1):
    t = float(th_1)
    return [[t, (t - 0.40) * (t - 0.42)]]
'''

    #  A root 5e-4 inside the edge of the branch's domain, in a spike of slope
    #  1000, with a HILL between it and the rest of the domain -- so approaching
    #  from inside, the curve RISES, and the grid sample nearest the root is a
    #  local maximum that no scan will ever bracket.  This is C-Arm's third and
    #  fourth solutions, th_2 assumed, at a pose where they sit against
    #  th_2 = pi/2, where d_1 = (...)/cos(th_2) blows up.  A uniform grid needs ~6000 points.
    IK_TOY_EDGE = '''
import numpy as np


KNOWN_VARIABLE = 'th_1'


def ikin_**IDENT**_given(T, th_1):
    t = float(th_1)
    if t > 0.5:
        return False                  # the branch's domain ends here
    d = 0.4995 - t                    # how far below the root we are
    if abs(d) <= 0.004:
        return [[t, 1000.0 * d]]      # the spike:  slope 1000, zero at the root
    return [[t, 4.0 * np.exp(-(abs(d) - 0.004))]]   # the hill that hides it
'''

    #  A root at t = 3.0, which on the prismatic toy's guessed range [-3, 3] is
    #  the very last grid point.  Nothing wraps on a finite range, so without
    #  the grid being extended past each end this sample has one neighbour and
    #  is never bracketed.
    IK_TOY_END = '''
import numpy as np


KNOWN_VARIABLE = 'd_1'


def ikin_**IDENT**_given(T, d_1):
    t = float(d_1)
    return [[t, t - 3.0]]
'''

    def build_toy(self, name='ToyOneVar', ik=None, mech=None, known='th_1',
                  **kw):
        """Generate a search module over the toy siblings.  -> (dir, module)."""
        d = tempfile.mkdtemp(prefix='ikbt_onevar_')
        ident = py_identifier(name)
        for tmpl, fn in (((self.FK_TOY, 'FK_numeric%s.py' % name),
                          (ik or self.IK_TOY, 'IK_conditional%s.py' % name))):
            with open(os.path.join(d, fn), 'w') as f:
                f.write(tmpl.replace('**IDENT**', ident))

        path = write_onevar_top(mech if mech is not None else self.two_link(),
                                name, known, dirname=d, **kw)
        spec = importlib.util.spec_from_file_location('toy_' + ident, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return d, mod

    def toy_solutions(self, mod, **kw):
        """solve_*() on the target x = 0, as (known_value, error) pairs."""
        T = np.eye(4)
        solve = getattr(mod, 'solve_' + py_identifier('ToyOneVar'))
        return [(s['known_value'], s['fk_error']) for s in solve(T, **kw)]

    #  ----------------------------------------------------------  the range

    def test_ovgA_revolute_range_is_the_whole_circle(self):
        '''A revolute assumed variable is searched over [-pi, pi), and that is
           the complete domain -- so a search over it is a complete search.'''
        fs = ' onevar search range FAIL'

        lo, hi, periodic = search_domain(self.two_link(), 'th_1')
        self.assertAlmostEqual(lo, -math.pi, msg=fs)
        self.assertAlmostEqual(hi, math.pi, msg=fs)
        self.assertTrue(periodic, fs + ' (a revolute joint is periodic)')

        #  and so is a sum-of-angles variable, which is not in the DH table
        lo, hi, periodic = search_domain(self.two_link(), 'th_12')
        self.assertTrue(periodic, fs + ' (a sum of angles is periodic too)')

    def test_ovgB_prismatic_range_is_a_documented_guess(self):
        '''A prismatic assumed variable has no domain -- nothing records how far
           a slide travels -- so the range is a guess, and must be finite, not
           periodic, and big enough to contain the arm.'''
        fs = ' onevar prismatic range FAIL'

        lo, hi, periodic = search_domain(self.two_link(prismatic=True), 'd_1')
        self.assertFalse(periodic, fs + ' (a slide does not wrap)')
        self.assertLess(lo, 0.0, fs)
        self.assertGreaterEqual(hi, 2.0,
                                fs + " (narrower than the arm's own length)")
        self.assertAlmostEqual(lo, -hi, msg=fs + ' (not symmetric)')

    #  ----------------------------------------------------------  the search

    def test_ovgC_search_finds_every_root(self):
        '''sin(3t) is zero at six values of t in [-pi, pi).  All six, and
           nothing else, and each one to machine precision.'''
        fs = ' onevar search FAIL'

        d, mod = self.build_toy()
        try:
            found = self.toy_solutions(mod)
        finally:
            shutil.rmtree(d, ignore_errors=True)

        want = sorted(k * math.pi / 3.0 for k in range(-3, 3))
        got = sorted(t for t, e in found)
        self.assertEqual(len(got), len(want),
                         fs + ' (found %s, expected %s)'
                         % ([round(t, 4) for t in got],
                            [round(t, 4) for t in want]))
        for g, w in zip(got, want):
            self.assertAlmostEqual(g, w, places=7,
                                   msg=fs + ' (root off by %.2e)' % abs(g - w))
        for t, e in found:
            self.assertLess(e, 1e-9, fs + ' (accepted an error of %.2e)' % e)

        #  branch 1 has its own root at t = 0, which is the same posture as
        #  branch 0's root there -- one solution, not two
        self.assertEqual(len([t for t in got if abs(t) < 1e-9]), 1,
                         fs + ' (the duplicate posture was not removed)')

    def test_ovgD_a_dip_that_is_not_a_root_is_rejected(self):
        '''Branch 2 is 1 + cos(t)/2:  a clean local minimum of 0.5 at t = +/-pi,
           and not a solution.  Accepting it would be worse than returning
           nothing -- the caller would drive the arm somewhere else entirely.'''
        fs = ' onevar acceptance FAIL'

        d, mod = self.build_toy()
        try:
            found = self.toy_solutions(mod)
            #  it IS a local minimum:  the curve is there to be found
            values, curves = getattr(mod, 'error_curves_' + py_identifier('ToyOneVar'))(
                np.eye(4))
            self.assertEqual(len(curves), 3, fs + ' (expected three branches)')
            self.assertGreater(min(curves[2]), 0.49,
                               fs + ' (test set-up: branch 2 should never reach 0)')
            self.assertLess(min(curves[2]), 0.51, fs + ' (test set-up)')
        finally:
            shutil.rmtree(d, ignore_errors=True)

        for t, e in found:
            self.assertLess(e, 1e-9,
                            fs + ' (a minimum of %.3f was returned as a '
                            'solution)' % e)

    def test_ovgE_roots_at_the_wrap_are_found(self):
        '''t = -pi is a root of sin(3t) and sits at the very edge of the range.

           Sampling that does not wrap leaves it with one neighbour, so it is
           never bracketed and never found.  That is a whole posture missing
           from the answer, silently, so it gets its own test.'''
        fs = ' onevar wrap FAIL'

        d, mod = self.build_toy()
        try:
            found = self.toy_solutions(mod)
        finally:
            shutil.rmtree(d, ignore_errors=True)

        edge = [t for t, e in found if abs(abs(t) - math.pi) < 1e-6]
        self.assertEqual(len(edge), 1,
                         fs + ' (the root at the wrap was %s)'
                         % ('found twice, once at each end' if edge
                            else 'not found'))


    def test_ovgF_two_roots_inside_one_sample_gap(self):
        '''Two roots 0.02 apart, on a grid whose spacing is 0.049.

           THE GRID SEES ONE DIP WHERE THERE ARE TWO ROOTS, and that is what
           C-Arm was doing: returning one posture of a pair and saying nothing
           about the other.  Refining the whole grid would eventually separate
           them, but two successive resolutions can both step over the same
           pair, so agreement is not proof.  What makes this sound is the
           window opened around every root that IS found -- a hidden twin is
           within one grid step of its sibling by definition.'''
        fs = ' onevar resolution FAIL'

        d, mod = self.build_toy(ik=self.IK_TOY_PAIR)
        try:
            #  the test set-up really is one dip on the starting grid
            values, curves = mod.error_curves_ToyOneVar(np.eye(4))
            dips = [i for i in mod._local_minima(curves[0])
                    if curves[0][i] < 1e-3]
            self.assertEqual(len(dips), 1,
                             fs + ' (test set-up: 128 samples should show one '
                             'dip, showed %d)' % len(dips))
            found = mod.solve_ToyOneVar(np.eye(4))
        finally:
            shutil.rmtree(d, ignore_errors=True)

        got = sorted(s['known_value'] for s in found)
        self.assertEqual(len(got), 2,
                         fs + ' (found %s, expected both roots)'
                         % [round(t, 5) for t in got])
        for g, w in zip(got, (0.40, 0.42)):
            self.assertAlmostEqual(g, w, places=7,
                                   msg=fs + ' (root off by %.2e)' % abs(g - w))
        for s in found:
            self.assertLess(s['fk_error'], 1e-9,
                            fs + ' (accepted an error of %.2e)' % s['fk_error'])
        self.assertTrue(all('n_samples' in s for s in found),
                        fs + ' (the answer must say what resolution it '
                        'settled at)')

    def test_ovgG_a_root_at_the_end_of_a_finite_range(self):
        '''A root at t = 3.0, the last sample of the prismatic range [-3, 3].

           A periodic domain wraps and a root at either end still has two
           neighbours.  A finite one has nothing to wrap to, so the grid is
           extended one step past each end instead;  without that the last
           sample can never be the middle of a bracket and the root is gone.'''
        fs = ' onevar finite-range end FAIL'

        d, mod = self.build_toy(ik=self.IK_TOY_END,
                                mech=self.two_link(prismatic=True),
                                known='d_1')
        try:
            self.assertFalse(mod.PERIODIC, fs + ' (test set-up: should be finite)')
            self.assertAlmostEqual(mod.SEARCH_HI, 3.0, msg=fs + ' (test set-up)')
            found = self.toy_solutions(mod)
        finally:
            shutil.rmtree(d, ignore_errors=True)

        self.assertEqual(len(found), 1,
                         fs + ' (found %s, expected the root at 3.0)'
                         % [round(t, 5) for t, e in found])
        self.assertAlmostEqual(found[0][0], 3.0, places=7, msg=fs)


    def test_ovgH_a_spike_against_the_edge_of_a_domain(self):
        '''A root in a spike 5e-4 wide, pressed against the domain edge.

           NOT FINDABLE BY REFINING THE GRID at any affordable resolution, and
           not findable by looking near the roots that were found, because this
           one is nowhere near them.  It is findable because of WHERE it is:
           against the edge of the branch's domain, which is where the closed
           form's denominators vanish and everything moves fastest.  Probing
           geometrically inward from that edge costs 40 samples and finds a
           feature of any width.'''
        fs = ' onevar domain-edge FAIL'

        d, mod = self.build_toy(ik=self.IK_TOY_EDGE)
        try:
            #  the test set-up really is invisible to the grid:  the sample nearest
            #  the root is a local MAXIMUM, so the scan brackets nothing there
            values, curves = mod.error_curves_ToyOneVar(np.eye(4))
            near = [i for i in mod._local_minima(curves[0])
                    if abs(values[i] - 0.4995) < 0.05]
            self.assertEqual(near, [],
                             fs + ' (test set-up: the grid should see no dip near '
                             'the root, saw %s)'
                             % [round(values[i], 4) for i in near])
            self.assertTrue(mod._domain_edges(curves[0]),
                            fs + ' (test set-up: the branch should have an edge)')
            found = self.toy_solutions(mod)
        finally:
            shutil.rmtree(d, ignore_errors=True)

        self.assertEqual(len(found), 1,
                         fs + ' (found %s, expected the root at 0.4995)'
                         % [round(t, 6) for t, e in found])
        self.assertAlmostEqual(found[0][0], 0.4995, places=9, msg=fs)
        self.assertLess(found[0][1], 1e-9,
                        fs + ' (accepted an error of %.2e)' % found[0][1])


    #  A ROOT BESIDE A POLE (locate, seed, polish).
    #  The closed form gives th_2 = (t - t0)/cos(t)**2, with the root t0 just
    #  1e-3 below the pole at t = pi/2.  Its error rises as about 1/distance
    #  all the way toward the pole and drops to zero only in a notch ~1e-6
    #  wide:  no grid sample is a local minimum, so no resolution brackets it,
    #  and the domain-edge probe never fires (cos(t)**2 is finite at every
    #  sample).  C-Arm with th_6 assumed, in miniature.  The true arm puts
    #  th_2 in x and KAPPA*(th_1 - t0) in y, so its only root is (t0, 0) and
    #  a polish cannot accept anything else.  watch_given() reports the
    #  signed denominator cos(t).
    T0_POLE = math.pi / 2 - 1e-3
    FK_TOY_ROOT = """
import numpy as np


JOINT_NAMES = ['th_1', 'th_2']
NDOF = 2
KAPPA = 0.01
T0 = **T0**


def fk_**IDENT**(q):
    th_1, th_2 = [float(v) for v in q]
    return np.array([[1.0, 0.0, 0.0, th_2],
                     [0.0, 1.0, 0.0, KAPPA * (th_1 - T0)],
                     [0.0, 0.0, 1.0, 0.0],
                     [0.0, 0.0, 0.0, 1.0]], dtype=float)


def jacobian_**IDENT**(q):
    '''In the hand frame, which is the base frame here (no rotation).'''
    J = np.zeros((6, 2))
    J[0, 1] = 1.0
    J[1, 0] = KAPPA
    return J
"""
    IK_TOY_POLE = """
import numpy as np


KNOWN_VARIABLE = 'th_1'
T0 = **T0**


def ikin_**IDENT**_given(T, th_1):
    t = float(th_1)
    return [[t, (t - T0) / np.cos(t) ** 2]]
"""
    WATCH_TOY_POLE = """

WATCHES = [('th_2', 'denominator', 'cos(th_1) = 0', 1.0)]
SLOT_WATCHES = [[0]]


def watch_**IDENT**_given(T, th_1):
    return [[np.cos(float(th_1))]]
"""

    def test_ovgI_a_root_beside_a_pole(self):
        '''A root 1e-3 from a pole of the closed form:  the search without
           watch values misses it at every resolution;  with them it locates
           the pole, seeds beside it and polishes the root on the true arm,
           labelled with the break it came from.'''
        fs = ' onevar root beside a pole FAIL'
        t0 = repr(self.T0_POLE)
        fk = self.FK_TOY_ROOT.replace('**T0**', t0)
        for watched in (False, True):
            ik = self.IK_TOY_POLE.replace('**T0**', t0)
            if watched:
                ik += self.WATCH_TOY_POLE
            d = tempfile.mkdtemp(prefix='ikbt_onevar_')
            try:
                ident = py_identifier('ToyOneVar')
                for tmpl, fn in ((fk, 'FK_numericToyOneVar.py'),
                                 (ik, 'IK_conditionalToyOneVar.py')):
                    with open(os.path.join(d, fn), 'w') as f:
                        f.write(tmpl.replace('**IDENT**', ident))
                path = write_onevar_top(self.two_link(), 'ToyOneVar', 'th_1',
                                        dirname=d)
                spec = importlib.util.spec_from_file_location('toy_pole', path)
                mod = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(mod)
                S = mod.solve_ToyOneVar(np.eye(4))
                hit = [s for s in S if abs(s['known_value'] - self.T0_POLE) < 1e-9]
                if not watched:
                    self.assertEqual(hit, [], fs + ' (test set-up: the search without'
                                     ' watch values should miss the root)')
                    continue
                self.assertEqual(len(hit), 1, fs + ' (not found: %s)'
                                 % [(s['known_value'], s['fk_error']) for s in S])
                s = hit[0]
                self.assertLess(s['fk_error'], 1e-12, fs + ' (not polished)')
                self.assertLess(abs(s['q'][1]), 1e-12, fs + ' (th_2 not 0)')
                self.assertTrue(s['degenerate'], fs + ' (not labelled)')
                self.assertEqual(s['watch'][0]['form'], 'denominator', fs)
                self.assertEqual(s['warnings'], [], fs + ' %s' % s['warnings'])
                self.assertEqual(len(S), 1, fs + ' (spurious roots: %s)'
                                 % [s['known_value'] for s in S])
            finally:
                shutil.rmtree(d, ignore_errors=True)


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver029)
    unittest.TextTestRunner(verbosity=2).run(suite)


##   Self Tests
if __name__ == "__main__":
    run_test()
