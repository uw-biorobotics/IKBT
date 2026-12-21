#!/usr/bin/python
#
#   dh_analysis.py --  pure DH-table geometry:  which joint-axis triples satisfy
#                      Pieper's condition, and what it would cost to make one
#
#   No forward kinematics, no symbolic solving, no pickles.  It supports the
#   hybrid method:  when IKBT cannot solve a robot in closed form, find the
#   single DH parameter that is costing the closed form, and measure what
#   changing it would cost.
#
#       pieper_triples(dh, pvals, ndof)              which triples are satisfied
#       chain_triples(dh, pvals, vv, ndof, frozen)   ... in the chain left when
#                                                    some joints are held fixed
#       candidate_simplifications(dh, pvals, vv, ndof)  what would satisfy one
#       rank_candidates(...)                         ordered by task-space cost
#
#   ---------------------------------------------------------------------------
#   THE CONVENTION, and three ways to get it wrong
#
#   kin_cl.forward_kinematics() fixes the column order:  "alpha N-1, a N-1, d N, theta N", and
#   Link_S/Link_N are Craig's  Rot_x(al_{n-1}) Trans_x(a_{n-1}) Rot_z(th_n)
#   Trans_z(d_n).  So 0-indexed row r holds [al_r, a_r, d_{r+1}, th_{r+1}].
#
#   Joint n's axis is the Z line of frame {n}:  th_n enters as Rot_z(th_n) and
#   Trans_z(d_n) only slides along that same line.  In frame {n},
#
#       axis n    passes through the origin along z
#       axis n+1  passes through [a_n, -sa_n*d_n1, ca_n*d_n1]
#                 along          [0,   -sa_n,      ca_n     ]
#
#   so axes n,n+1 meet iff a_n == 0 (at the origin of {n}), axes n+1,n+2 meet
#   iff a_n1 == 0 (at the origin of {n+1}), and all three share a point iff
#   those two meeting points coincide -- d_n1 == 0.
#
#   Three traps, all of which fail SILENTLY:
#
#     1. `== 0` IS WRONG.  sp.Float(0.0) == 0 is False in sympy, and the DH
#        tables mix Integer 0 with Float 0.0.  Use .is_zero -- which also
#        answers None for an undecidable symbol, the third value we want.
#     2. THE COLLINEAR CASE.  If two of the three axes are the SAME line --
#        iff a == 0 and sin(alpha) == 0 between them -- there are only two
#        distinct lines, and they are concurrent for ANY d_n1, including a
#        prismatic joint VARIABLE.  That is the Stanford arm, and also Bartell,
#        Palm13, Srisuan11 and Raven-II.
#     3. j IS A 1-BASED JOINT NUMBER used as a 0-based ROW index, running
#        1 .. ndof-2.  Looping from j = 0 names a nonexistent joint 0 and reads
#        a_0 / d_1, which are zero on most arms -- a spurious hit.
#
#   scripts/axis_triple_check.py checks every rule here against numeric FK.
#   ---------------------------------------------------------------------------
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import numpy as np
import sympy as sp

from ikbtbasics.pykinsym import Link_N


#  Craig column indices (kin_cl.forward_kinematics() uses the same four)
AL, A, D, TH = 0, 1, 2, 3

#  Stand-ins for a symbol that has no pvals entry, per BH:  "Let's set missing
#  pvals to a sensible value for now.  d_x = 1.0, angles = pi/2".  Measured over
#  all 32 robots NO triple-relevant cell actually needs these -- every
#  undecidable cell is a prismatic joint variable, not a missing value -- so
#  this is a safety net, and use of it is reported rather than hidden.
DEFAULT_LENGTH = 1.0
DEFAULT_ANGLE = np.pi/2


###############################################################################
#
#    Zero tests
#

def numeric_pvals(pvals):
    '''Only the numeric entries of pvals.

       forward_kinematics() invents ca_i/sa_i for a robot whose alpha is not a
       multiple of pi/2 (Craig417 and Raven-II are the two).  Since 2026-09-03
       it EVALUATES them, so every entry is normally a number -- but it still
       falls back to the STRINGS 'np.cos(...)'/'np.sin(...)' for an alpha whose
       symbols have no numeric value, and substituting one of those would
       inject a string into sympy ('np.cos(al_1)' parses as np*cos(al_1)).

       Dropping them is right HERE (the zero-tests only need the cells they can
       decide) and wrong for numeric_ik, which resolves them instead:  a
       dropped ca1 survives as a free symbol and becomes a spurious lambdify
       argument.'''

    return {k: v for k, v in (pvals or {}).items() if not isinstance(v, str)}


def cell(dh, pvals, r, c):
    '''One DH cell with pvals resolved, simplified.'''
    return sp.simplify(sp.sympify(dh[r, c]).subs(numeric_pvals(pvals)))


def is_zero(e):
    '''True / False / None(undecidable).

       NEVER use `e == 0` for this:  sp.Float(0.0) == 0 is False.'''
    return sp.simplify(sp.sympify(e)).is_zero


def _z(e):
    '''is_zero as a hard boolean -- undecidable counts as "not zero", which is
       the safe reading for a joint variable (it is not identically zero).'''
    return bool(is_zero(e))


###############################################################################
#
#    Which triples satisfy Pieper's condition
#

def joint_triples(ndof):
    '''Valid j for the triple of axes (j, j+1, j+2).

       j is a 1-based JOINT number used as a 0-based ROW index -- see trap 3 in
       the header.  Restricting the range is also what keeps the zero-padded
       rows that sub-6-DOF robots must carry from manufacturing triples.'''

    return list(range(1, max(1, ndof - 1)))


def triple_report(dh, pvals, j):
    '''Every condition value for the triple (j, j+1, j+2).  Pure data, so a
       caller (or a test) can see WHY a triple did or did not qualify.'''

    a_j, a_j1 = cell(dh, pvals, j, A),  cell(dh, pvals, j+1, A)
    d_j1      = cell(dh, pvals, j, D)
    al_j, al_j1 = cell(dh, pvals, j, AL), cell(dh, pvals, j+1, AL)
    sa_j  = sp.simplify(sp.sin(al_j))
    sa_j1 = sp.simplify(sp.sin(al_j1))

    #  two axes are collinear iff a == 0 and sin(alpha) == 0.  alpha = pi still
    #  gives the same LINE -- only the direction flips -- so sin, not alpha.
    collin_j_j1  = _z(a_j)  and _z(sa_j)
    collin_j1_j2 = _z(a_j1) and _z(sa_j1)

    intersect = (_z(a_j) and _z(a_j1)
                 and (_z(d_j1) or collin_j1_j2 or collin_j_j1))
    parallel = _z(sa_j) and _z(sa_j1)

    terms = {'a_%d' % j: a_j, 'a_%d' % (j+1): a_j1, 'd_%d' % (j+1): d_j1,
             'al_%d' % j: al_j, 'al_%d' % (j+1): al_j1}
    undecidable = sorted(k for k, v in terms.items() if is_zero(v) is None)

    return {'axes': (j, j+1, j+2),
            'intersect': bool(intersect),
            'parallel': bool(parallel),
            'collinear_j_j1': bool(collin_j_j1),
            'collinear_j1_j2': bool(collin_j1_j2),
            'terms': terms,
            'undecidable': undecidable}


def pieper_triples(dh, pvals, ndof):
    '''Satisfied triples, by kind:  [{'axes': (j,j+1,j+2), 'kind': ...}, ...].

       'intersect' and 'parallel' are reported separately, and one triple can
       be both.  An empty list means Pieper's SUFFICIENT condition is not met
       anywhere -- which does NOT mean the arm has no closed form.  Measured:
       9 of the 32 robots have no triple and still solve completely.'''

    out = []
    for j in joint_triples(ndof):
        r = triple_report(dh, pvals, j)
        if r['intersect']:
            out.append({'axes': r['axes'], 'kind': 'intersect', 'report': r})
        if r['parallel']:
            out.append({'axes': r['axes'], 'kind': 'parallel', 'report': r})
    return out


def _rot_x(al):
    c, s = sp.cos(al), sp.sin(al)
    return sp.Matrix([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_z(th):
    c, s = sp.cos(th), sp.sin(th)
    return sp.Matrix([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def axes_parallel(dh, pvals, p, q):
    '''True if joint axes p < q (1-based) are parallel at every joint-pose.

       The direction of axis q in frame {p} is Rx(al_p) Rz(th_p+1) ... Rx(al_q-1)
       applied to z;  each th cell is used as written, so a revolute joint
       between them stays a symbol and a prismatic joint's constant angle is a
       number.  Parallel means that direction is +-z for every value.'''
    Rm = sp.eye(3)
    for k in range(p, q):                   # 0-based row k: al_k, th_{k+1}
        Rm = Rm * _rot_x(cell(dh, pvals, k, AL))
        if k + 1 < q:
            Rm = Rm * _rot_z(cell(dh, pvals, k, TH))
    z = Rm[:, 2]
    return _z(sp.trigsimp(z[0])) and _z(sp.trigsimp(z[1]))


def chain_triples(dh, pvals, vv, ndof, frozen=()):
    '''Pieper triples of the arm left when the joints in `frozen` (1-based
       joint numbers) are held fixed:  three revolute joints, consecutive once
       the frozen ones are skipped, whose axes are all parallel or meet at one
       point.  [{'axes': (p, q, r), 'kind': 'parallel' | 'intersect'}, ...]

       Freezing a joint makes its two neighbours consecutive.  Freezing a
       revolute joint creates no new triple:  its neighbours' relation still
       turns with its angle.  Freezing the prismatic joint can:  sliding never
       turns an axis, so the neighbours keep a fixed angle, set by the twists
       on either side.  On an arm whose joint 3 is prismatic with twists +pi/2 and
       -pi/2 and axes 1, 2 parallel, with d_3 fixed axes 1, 2 and 4 are parallel.

       Meeting at a point is tested only for a triple that is consecutive in the
       whole arm (triple_report);  a triple spanning a frozen joint is found
       only when parallel.  Prismatic joints are never members:  Pieper's
       condition is about three revolute axes.'''

    keep = [j for j in range(1, ndof + 1)
            if j not in set(frozen) and vv[j - 1] == 1]
    out = []
    for p, q, r in zip(keep, keep[1:], keep[2:]):
        if any(k not in keep for k in range(p, r + 1)
               if k not in set(frozen)):
            continue        # a prismatic joint that still moves lies between them
        if axes_parallel(dh, pvals, p, q) and axes_parallel(dh, pvals, q, r):
            out.append({'axes': (p, q, r), 'kind': 'parallel'})
        if (q, r) == (p + 1, p + 2) and triple_report(dh, pvals, p)['intersect']:
            out.append({'axes': (p, q, r), 'kind': 'intersect'})
    return out


###############################################################################
#
#    Where the FK has sums of joint angles
#

def parallel_runs(dh, pvals, vv, ndof):
    '''The stretches of consecutive joints whose axes are all parallel, as
       lists of the REVOLUTE joints in them (1-based), keeping only those
       with two or more:  [{'joints': [2, 3, 4], 'flipped': False}, ...].

       Inside such a stretch the rotations are all about one axis direction,
       so the joint angles add:  the FK holds sin(th_2 + th_3 + th_4) and the
       shorter sums.  A prismatic joint inside the stretch does not break it
       (its axis is parallel too).  Where the arm's axes are not parallel,
       no sum appears.  An alpha of pi rather than 0 reverses the axis
       direction;  'flipped' is True when that happens BETWEEN two revolute
       joints of the stretch, whose angles then subtract instead of adding.
       (Parkman13's flip is between revolute joint 3 and prismatic joint 4,
       so th_2 + th_3 is an ordinary sum.)'''
    runs, cur, sign = [], [(1, 1)], 1
    for j in range(1, ndof):                    # axes j and j+1 (row j)
        al = cell(dh, pvals, j, AL)
        if _z(sp.sin(al)):
            if not _z(sp.cos(al) - 1):
                sign = -sign
            cur.append((j + 1, sign))
        else:
            runs.append(cur)
            cur, sign = [(j + 1, 1)], 1
    runs.append(cur)
    out = []
    for run in runs:
        rev = [(k, sg) for k, sg in run if vv[k - 1] == 1]
        if len(rev) >= 2:
            out.append({'joints': [k for k, _ in rev],
                        'flipped': len({sg for _, sg in rev}) > 1})
    return out


def angle_sum_check(runs, found):
    '''Problems with the sums of angles a scan found, as plain lines
       ([] when none).  found:  index strings such as '23', '1234'.

       Every sum found must be a run of consecutive revolute joints of one
       parallel stretch (anything else is a coincidence of sp.simplify), and
       each stretch's full sum should have been found (the full FK holds
       it).  A flipped stretch is reported, not checked:  its angles
       subtract, and the scan only knows sums.'''
    allowed, problems = set(), []
    for r in runs:
        js = r['joints']
        name = 'th_' + '+th_'.join(map(str, js))
        for i in range(len(js)):
            for k in range(i + 2, len(js) + 1):
                allowed.add(''.join(map(str, js[i:k])))
        if r['flipped']:
            problems.append(f'joints {js} have parallel axes with alpha = pi between '
                            'some of them:  their angles subtract, which the '
                            'sum-of-angles scan does not handle')
            continue
        full = ''.join(map(str, js))
        if full not in found:
            problems.append(f'expected {name} (parallel axes), but the scan did '
                            f'not find th_{full}')
    for s in sorted(found):
        if s not in allowed:
            problems.append(f'th_{s} was found, but joints {list(s)} are not '
                            'one stretch of parallel axes')
    return problems


###############################################################################
#
#    Fast numeric FK  (for the displacement metric)
#

def joint_cell(dh, vv, r):
    '''(row, column) holding row r's joint variable, and its kind.

       vv[r] == 1 -> rotary, the variable is th_{r+1} in column TH
       vv[r] == 0 -> prismatic, the variable is d_{r+1} in column D'''

    rotary = (vv[r] == 1)
    return (r, TH if rotary else D), ('rot' if rotary else 'pris')


def stretched_length(dh, pvals):
    '''The arm stretched out:  the sum of |a| and |d| over every DH cell that
       is a constant once pvals are substituted.  Every row counts, fixed
       rows included (a tool offset is part of the arm);  a cell holding a
       joint variable, or a parameter with no value, is skipped.  In the
       model's unit, meters (ik_robots.py).'''

    num = numeric_pvals(pvals)
    total = 0.0
    for r in range(dh.shape[0]):
        for c in (A, D):
            e = sp.sympify(dh[r, c]).subs(num)
            if not e.free_symbols:
                total += abs(float(e))
    return total


def L_reach(dh, pvals):
    '''THE arm's length:  half its stretched-out length, roughly its mean
       reach.  1.0 if the arm has no
       constant length at all (a pure wrist).

       It is the one length every unit-dependent number in IKBT is measured
       against:  the rotation weight (one L_reach per radian, the lever arm
       that turns a rotation error into a displacement), the tolerances
       relative to the arm's size, the scale of a watch value, and the range
       a prismatic joint is sampled over.  So a 0.2 m arm and a 2 m arm get
       the same displacement-rotation trade-off relative to their size.

       A prismatic joint's stroke is not counted (no joint limits yet), so a
       prismatic-heavy arm gets an underestimate;  a caller can pass its own
       w_rot.'''

    L = 0.5 * stretched_length(dh, pvals)
    return L if L > 0 else 1.0


def compile_rows(dh, pvals, vv, ndof):
    '''Pre-resolve every constant cell to a float, ONCE.

       Returns (rows, slots, kinds, defaulted):  `rows` is an N x 4 float
       array, one row per DH row (N = dh.shape[0], so a fixed flange row
       after the last joint is kept:  Panda7's row 8), with 0.0 parked in
       each joint-variable slot.  `slots` gives the
       (r,c) of each row's joint variable, `kinds` its type, and `defaulted`
       names any cell that had to fall back on DEFAULT_LENGTH/DEFAULT_ANGLE.

       Doing this once is what makes the metric affordable:  the sampling loop
       is then pure numpy, with no sympy subs per sample.'''

    num = numeric_pvals(pvals)
    N = dh.shape[0]
    rows = np.zeros((N, 4))
    slots, kinds, defaulted = [], [], []

    for r in range(N):
        jr = jc = None
        if r < ndof:                          # a joint row;  after it, fixed
            (jr, jc), kind = joint_cell(dh, vv, r)
            slots.append((jr, jc))
            kinds.append(kind)
        for c in range(4):
            if (r, c) == (jr, jc):
                continue                      # filled in per sample
            e = sp.sympify(dh[r, c]).subs(num)
            for s in sorted(e.free_symbols, key=str):
                defaulted.append('%s (row %d col %d)' % (s, r, c))
                e = e.subs(s, DEFAULT_ANGLE if c == AL else DEFAULT_LENGTH)
            rows[r, c] = float(e)
    return rows, slots, kinds, defaulted


def fk_numeric(rows, ndof=None):
    '''T_0N from pre-resolved numeric rows (compile_rows), over ALL N rows,
       so a fixed flange row is included.  Link_N is pure numpy.  ndof is
       not needed (the joint values are already in the rows);  it is kept
       for old callers.'''
    T = np.matrix(np.eye(4))
    for r in range(rows.shape[0]):
        T = T * Link_N(rows[r, AL], rows[r, A], rows[r, D], rows[r, TH])
    return T


def sample_joints(kinds, rng, L):
    '''One random joint vector.

       Sampling ranges are stated here rather than read from the robot, because
       there is nowhere to read them from:  +-pi for a revolute joint, and
       +-L_reach for a prismatic one.  Both are declared, not discovered.'''

    return [rng.uniform(-np.pi, np.pi) if k == 'rot' else rng.uniform(-L, L)
            for k in kinds]


###############################################################################
#
#    What a simplification would cost, in task space
#

def displacement_metric(dh, dh_simp, pvals, vv, ndof, n=200, seed=0,
                        w_rot=None):
    '''How far the simplified arm's end effector is from the true one.

       Sampled over joint space with the SAME joint values fed to both arms.
       Returns mean and max of

           dp        ||p_true - p_simp||                  (length units)
           dth       angle of R_true^T R_simp              (radians)
           combined  dp + w_rot*dth                        (length units)

       `combined` is the ranking key, and it exists because the whole point of
       ranking in task space is to put zeroing a LENGTH and snapping an ANGLE in
       comparable units.  It is BH's angle/axis scalar -- position error plus
       the rotation angle scaled by a length.

       w_rot defaults to L_reach(), i.e. one radian of orientation error
       counts as much as the arm's mean reach.'''

    L = L_reach(dh, pvals)
    if w_rot is None:
        w_rot = L

    rows_a, slots_a, kinds, defaulted_a = compile_rows(dh, pvals, vv, ndof)
    rows_b, slots_b, _, defaulted_b = compile_rows(dh_simp, pvals, vv, ndof)

    rng = np.random.default_rng(seed)
    dps, dths = [], []
    for _ in range(n):
        q = sample_joints(kinds, rng, L)
        for i, (r, c) in enumerate(slots_a):
            rows_a[r, c] = q[i]
        for i, (r, c) in enumerate(slots_b):
            rows_b[r, c] = q[i]

        Ta = fk_numeric(rows_a, ndof)
        Tb = fk_numeric(rows_b, ndof)

        dps.append(float(np.linalg.norm(np.array(Ta[:3, 3] - Tb[:3, 3]))))
        Rrel = np.array(Ta[:3, :3]).T @ np.array(Tb[:3, :3])
        #  Rotation angle via atan2, NOT arccos((tr-1)/2).  arccos has infinite
        #  derivative at R = I, so an O(1e-16) rounding error in the trace comes
        #  out as O(1e-8) radians -- which is exactly the regime that matters
        #  here, because a candidate that changes only a LENGTH must measure a
        #  clean zero orientation error.  atan2 of the skew norm against the
        #  trace is linear in the perturbation, and gives exactly 0.0 for R = I.
        skew = np.array([Rrel[2, 1] - Rrel[1, 2],
                         Rrel[0, 2] - Rrel[2, 0],
                         Rrel[1, 0] - Rrel[0, 1]])
        dths.append(float(np.arctan2(0.5*np.linalg.norm(skew),
                                     (np.trace(Rrel) - 1.0)/2.0)))

    dps, dths = np.array(dps), np.array(dths)
    comb = dps + w_rot*dths
    return {'mean_dp': float(dps.mean()),   'max_dp': float(dps.max()),
            'mean_dth': float(dths.mean()), 'max_dth': float(dths.max()),
            'mean_combined': float(comb.mean()), 'max_combined': float(comb.max()),
            'w_rot': float(w_rot), 'n': n, 'seed': seed,
            'defaulted': sorted(set(defaulted_a) | set(defaulted_b))}


###############################################################################
#
#    Candidate simplifications
#

def nearest_pi_multiples(x):
    '''The multiples of pi worth snapping x to, nearest first.

       BOTH neighbours are returned, not just the nearest, because sin(alpha)==0
       is satisfied by 0 and by pi alike -- but alpha = pi FLIPS the axis, so the
       two choices give very different arms.  Which one is cheaper in task space
       is not decidable from the angle alone, so both become candidates and the
       ranking settles it.  (alpha = pi/2 is exactly equidistant, and that is the
       single most common value in these tables.)'''

    k = x/np.pi
    lo, hi = int(np.floor(k)), int(np.ceil(k))

    def distance_then_value(t):
        '''Nearest first;  the value itself breaks the tie, so that an angle
           exactly between two multiples (alpha = pi/2, the commonest value in
           these tables) orders deterministically instead of by set iteration.'''
        return (abs(t - x), t)

    return sorted({lo*np.pi, hi*np.pi}, key=distance_then_value)


def apply_edits(dh, edits):
    '''A copy of dh with each edit's cell replaced.'''
    out = sp.Matrix(dh)
    for e in edits:
        r, c = e['cell']
        out[r, c] = sp.sympify(e['to'])
    return out


def _edit(dh, pvals, r, c, to, kind, name):
    frm = cell(dh, pvals, r, c)
    try:
        delta = abs(float(frm) - float(sp.sympify(to)))
    except TypeError:
        delta = None                      # undecidable -- reported, not guessed
    return {'cell': (r, c), 'symbol': name, 'from': frm, 'to': sp.sympify(to),
            'kind': kind, 'delta': delta}


def candidate_simplifications(dh, pvals, vv, ndof):
    '''Every single-triple change that would satisfy Pieper's condition.

       One candidate per (triple, route).  Enumeration is exhaustive and tiny --
       at most 4 triples x (3 intersect routes + 1 parallel route) x 2 choices
       per snapped angle -- so this is arithmetic, not an optimisation problem.

       Routes to make axes (j, j+1, j+2) CONCURRENT:

         'zero_offsets'  zero whichever of a_j, a_j1, d_j1 are non-zero.
                         UNAVAILABLE when d_j1 is a prismatic joint variable --
                         you cannot zero a joint variable, and pretending
                         otherwise is how the collinear case gets missed.
         'collinear_hi'  zero a_j, a_j1 and snap al_j1 to a multiple of pi, so
                         axes j+1 and j+2 become one line.  Needs no d_j1 = 0,
                         which is what makes it the route for a prismatic arm.
         'collinear_lo'  same, snapping al_j so axes j and j+1 become one line.

       Route to make them PARALLEL:

         'parallel'      snap al_j and al_j1 each to a multiple of pi.

       Already-satisfied triples are skipped -- there is nothing to simplify.

       Axes meeting at a point decouple position from orientation only when
       all three joints are revolute (a spherical wrist), so a triple with a
       prismatic joint gets no 'intersect' candidate:  it is recorded as
       blocked.  On test robot arms with a prismatic joint 6, making (4, 5, 6)
       meet gave a simplified arm with no equation in one unknown.'''

    cands = []
    for j in joint_triples(ndof):
        rep = triple_report(dh, pvals, j)
        if rep['intersect'] or rep['parallel']:
            continue                          # nothing to buy here

        a_j, a_j1 = rep['terms']['a_%d' % j], rep['terms']['a_%d' % (j+1)]
        d_j1 = rep['terms']['d_%d' % (j+1)]
        al_j, al_j1 = rep['terms']['al_%d' % j], rep['terms']['al_%d' % (j+1)]

        #  is d_j1 a joint variable?  (row j's variable is in column D exactly
        #  when joint j+1 is prismatic)
        (jr, jc), _ = joint_cell(dh, vv, j)
        d_is_joint = ((jr, jc) == (j, D))

        zeros = []
        if not _z(a_j):
            zeros.append(_edit(dh, pvals, j,   A, 0, 'zero', 'a_%d' % j))
        if not _z(a_j1):
            zeros.append(_edit(dh, pvals, j+1, A, 0, 'zero', 'a_%d' % (j+1)))

        def add(kind, route, edits, blocked=None):
            cands.append({'axes': (j, j+1, j+2), 'kind': kind, 'route': route,
                          'edits': edits, 'n_edits': len(edits),
                          'magnitude': None if any(e['delta'] is None for e in edits)
                                       else float(sum(e['delta'] for e in edits)),
                          'undecidable': rep['undecidable'],
                          'blocked': blocked,
                          'dh_simp': apply_edits(dh, edits)})

        #  --- intersect:  only for three revolute joints
        prismatic = any(vv[k - 1] == 0 for k in (j, j+1, j+2))
        if prismatic:
            cands.append({'axes': (j, j+1, j+2), 'kind': 'intersect',
                          'route': 'zero_offsets', 'edits': [], 'n_edits': 0,
                          'magnitude': None, 'undecidable': rep['undecidable'],
                          'blocked': 'a prismatic joint cannot be part of a wrist',
                          'dh_simp': None})
        #  --- intersect, by zeroing the offsets
        elif d_is_joint:
            #  recorded rather than dropped:  "this arm cannot be fixed this way"
            #  is a finding, and silently omitting the route looks like a bug.
            cands.append({'axes': (j, j+1, j+2), 'kind': 'intersect',
                          'route': 'zero_offsets', 'edits': [], 'n_edits': 0,
                          'magnitude': None, 'undecidable': rep['undecidable'],
                          'blocked': 'd_%d is a prismatic joint variable' % (j+1),
                          'dh_simp': None})
        else:
            e = list(zeros)
            if not _z(d_j1):
                e.append(_edit(dh, pvals, j, D, 0, 'zero', 'd_%d' % (j+1)))
            if e:
                add('intersect', 'zero_offsets', e)

        #  --- intersect, by making one pair collinear
        for route, (r_al, al, nm) in (('collinear_hi', (j+1, al_j1, 'al_%d' % (j+1))),
                                      ('collinear_lo', (j,   al_j,  'al_%d' % j))):
            if prismatic:
                break
            if _z(sp.sin(al)):
                continue                      # already collinear on that side
            try:
                x = float(al)
            except TypeError:
                continue                      # undecidable angle: no snap target
            for target in nearest_pi_multiples(x):
                add('intersect', route,
                    list(zeros) + [_edit(dh, pvals, r_al, AL, target, 'snap', nm)])

        #  --- parallel, by snapping both alphas
        snaps = []
        ok = True
        for r_al, al, nm in ((j, al_j, 'al_%d' % j), (j+1, al_j1, 'al_%d' % (j+1))):
            if _z(sp.sin(al)):
                continue
            try:
                x = float(al)
            except TypeError:
                ok = False
                break
            snaps.append((r_al, nm, nearest_pi_multiples(x)))
        if ok and snaps:
            #  cross product of the per-angle choices (at most 2x2)
            combos = [[]]
            for r_al, nm, opts in snaps:
                combos = [c + [(r_al, nm, t)] for c in combos for t in opts]
            for combo in combos:
                add('parallel', 'parallel',
                    [_edit(dh, pvals, r_al, AL, t, 'snap', nm)
                     for r_al, nm, t in combo])

    return cands


def candidate_rank_key(c):
    '''Sort key for a simplification candidate:  cheapest in task space first.

       The three tie-breakers after `cost` are there to make the ranking
       REPRODUCIBLE, which the whole phase-gate discipline depends on -- two
       candidates with equal displacement must not swap places between runs.
       Fewer edits first, then axes and route as a stable alphabetical
       backstop.'''

    return (c['cost'], c['n_edits'], str(c['axes']), c['route'])


def rank_candidates(dh, pvals, vv, ndof, n=200, seed=0, w_rot=None):
    '''candidate_simplifications(), each scored by task-space displacement and
       sorted cheapest first.

       Task-space displacement is the ranking key because it is the only thing
       that puts zeroing a length and snapping an angle in the same units, and
       it is cheap enough to run inside a BT leaf.  Blocked candidates (nothing to change, a
       prismatic joint variable in the way, or a simplified arm of lower
       generic rank than the true one) are kept but sort last.'''

    from ikbtbasics.subspace import generic_rank
    joints = [dh[r, TH] if vv[r] else dh[r, D] for r in range(ndof)]
    m_true = generic_rank(dh, vv, pvals, joints)['m']

    scored = []
    for c in candidate_simplifications(dh, pvals, vv, ndof):
        if c['dh_simp'] is not None and c['edits'] and \
                generic_rank(c['dh_simp'], vv, pvals, joints)['m'] < m_true:
            #  e.g. a twist of 0 and the offset a set to 0:  two axes on one
            #  line, and the simplified arm has a joint fewer than it seems
            c['blocked'] = 'the simplified arm loses rank (co-linear axes)'
            c['dh_simp'] = None
        if c['dh_simp'] is None or not c['edits']:
            c['metric'] = None
            c['cost'] = float('inf')
        else:
            m = displacement_metric(dh, c['dh_simp'], pvals, vv, ndof,
                                    n=n, seed=seed, w_rot=w_rot)
            c['metric'] = m
            c['cost'] = m['mean_combined']
        scored.append(c)

    scored.sort(key=candidate_rank_key)
    return scored


def describe_edits(cand):
    '''"d_5: 57 -> 0" -- one short human-readable line for a candidate.'''
    if cand.get('blocked'):
        return '(blocked: %s)' % cand['blocked']
    return ', '.join('%s: %s -> %s' % (e['symbol'], e['from'], e['to'])
                     for e in cand['edits']) or '(no change needed)'


###############################################################################
#
#    A LaTeX statement of the geometry, for the report
#

#  ndof_from_unknowns() lived here.  It counted joints from the SOLVER'S
#  UNKNOWN LIST, which was right until the one-variable branch started removing
#  an entry from that list:  a 6-joint arm then read as 5, joint_triples()
#  stopped at axes (3,4,5), and the triple at (4,5,6) went untested on 7 of the
#  32 robots.  The joint count comes from the DH table now -- M.ndof, set in
#  mechanism.__init__ -- which nothing downstream can shorten.


def latex_symbol(name):
    '''DH cell name -> LaTeX math.  'al_4' -> '\\alpha_4', 'd_5' -> 'd_5'.'''
    if name.startswith('al_'):
        return r'\alpha_{%s}' % name[3:]
    head, _, sub = name.partition('_')
    return '%s_{%s}' % (head, sub) if sub else head


def triple_witness(report, kind):
    '''The LaTeX math showing WHY a triple qualifies -- which cells are zero.

       Reporting the witness rather than just "satisfied" is what makes the
       statement useful to a reader checking our arithmetic against their own
       drawing, and it distinguishes the collinear case from the ordinary one.'''

    j = report['axes'][0]
    a_j, a_j1 = 'a_%d' % j, 'a_%d' % (j+1)
    d_j1 = 'd_%d' % (j+1)
    al_j, al_j1 = 'al_%d' % j, 'al_%d' % (j+1)
    def is_zero_tex(n):
        '''LaTeX for "this symbol is zero".'''
        return '%s = 0' % latex_symbol(n)

    def sin_is_zero_tex(n):
        '''LaTeX for "the sine of this symbol is zero".'''
        return r'\sin \left( %s \right) = 0' % latex_symbol(n)

    if kind == 'parallel':
        return ', \\quad '.join([sin_is_zero_tex(al_j), sin_is_zero_tex(al_j1)]), None

    #  intersecting:  say which of the three routes actually holds
    if _z(report['terms'][d_j1]):
        return ', \\quad '.join([is_zero_tex(a_j), is_zero_tex(a_j1), is_zero_tex(d_j1)]), None
    if report['collinear_j1_j2']:
        return (', \\quad '.join([is_zero_tex(a_j), is_zero_tex(a_j1), sin_is_zero_tex(al_j1)]),
                'axes %d and %d are collinear' % (j+1, j+2))
    if report['collinear_j_j1']:
        return (', \\quad '.join([is_zero_tex(a_j), is_zero_tex(a_j1), sin_is_zero_tex(al_j)]),
                'axes %d and %d are collinear' % (j, j+1))
    return ', \\quad '.join([is_zero_tex(a_j), is_zero_tex(a_j1)]), None


def pieper_latex(dh, pvals, ndof, robot_name=None):
    '''A short LaTeX section stating which joint-axis triples satisfy Pieper's
       condition.  Returns the section as a string.

       This goes into the report whichever branch produced the solution, so it
       must be true of the ROBOT and say nothing about how it was solved.

       The wording is deliberately careful about the logic, because the
       tempting statement is wrong:  Pieper's condition is **sufficient** for a
       closed form to exist and is NOT known to be necessary.  Measured over the
       32 robots in ROBOT_LIST, 9 have no triple and still solve completely, so
       "no triple" must never be reported as "no closed form".'''

    name = (robot_name or '').replace('_', r'\_')
    triples = pieper_triples(dh, pvals, ndof)

    out = [r'\section{Joint Axis Geometry (Pieper Condition)}']
    out.append(r"""Pieper's condition -- that three consecutive joint axes either intersect in a
common point or are mutually parallel -- is \emph{sufficient} for a closed-form
inverse kinematic solution to exist.  It is not known to be necessary, so its
absence does not imply that no closed form exists.""")

    if triples:
        out.append('The following consecutive axis triples of %s satisfy it:'
                   % (name or 'this robot'))
        out.append(r'\begin{itemize}')
        for t in triples:
            j, j1, j2 = t['axes']
            wit, note = triple_witness(t['report'], t['kind'])
            verb = ('intersect in a common point' if t['kind'] == 'intersect'
                    else 'are mutually parallel')
            line = r'\item Axes $(%d, %d, %d)$ %s, since $%s$' % (j, j1, j2, verb, wit)
            if note:
                line += ' (%s)' % note
            out.append(line + '.')
        out.append(r'\end{itemize}')
        out.append(r"""A closed-form solution therefore exists for this manipulator, whether or not
IKBT succeeded in finding one.""")
    else:
        out.append(r"""No triple of consecutive joint axes of %s satisfies Pieper's condition.
Because the condition is sufficient rather than necessary, this does not prove
that no closed form exists;  it does mean that the structure IKBT's solvers
exploit most readily is absent."""
                   % (name or 'this robot'))

    undecided = sorted(set(u for t in triples for u in t['report']['undecidable']))
    if not triples:
        for j in joint_triples(ndof):
            undecided += triple_report(dh, pvals, j)['undecidable']
        undecided = sorted(set(undecided))
    if undecided:
        out.append(r"""The following kinematic parameters are joint variables or carry no numeric
value, so they were treated as non-zero: $%s$."""
                   % ', '.join(latex_symbol(u) for u in undecided))

    return '\n'.join(out) + '\n'


#####################################################################
#
#   Test code
#

import unittest


def _robot(name):
    '''robot_params() without its console noise.

       Imported lazily and only for the tests:  a BT leaf will import this
       module, and production code here must not depend on ikbtfunctions.'''

    import contextlib
    import io
    from ikbtfunctions.ik_robots import robot_params
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        dh, vv, params, pvals, unks = robot_params(name)
    return dh, vv, pvals, len(unks)


def _kinds(dh, pvals, ndof):
    '''{'int(4,5,6)', 'par(2,3,4)', ...} for one robot.'''
    return set('%s(%d,%d,%d)' % (('int' if t['kind'] == 'intersect' else 'par'),
                                 t['axes'][0], t['axes'][1], t['axes'][2])
               for t in pieper_triples(dh, pvals, ndof))


def _table(al, a, d, th=None):
    '''A 6-row DH table from four column values, all rotary.'''
    th = th or ['th_%d' % (i+1) for i in range(6)]
    return sp.Matrix([[sp.sympify(al), sp.sympify(a), sp.sympify(d),
                       sp.sympify(th[r])] for r in range(6)])


class TestSolver019(unittest.TestCase):
    '''dh_analysis: joint-axis triples, and what simplifying one would cost.

       Every expected value here was cross-checked against an independent
       geometric oracle -- axes built from the numeric FK, concurrency tested
       numerically -- over all 32 robots.  See scripts/axis_triple_check.py.'''

    def setUp(self):
        print('\n\n===============  Test dh_analysis  =====================')
        return

    def runTest(self):
        self.test_dhA_zero_test_handles_float_zero()
        self.test_dhB_triple_range_excludes_joint_zero()
        self.test_dhC_spherical_wrists()
        self.test_dhD_parallel_triples()
        self.test_dhE_collinear_axes()
        self.test_dhF_no_triple_robots()
        self.test_dhG_synthetic_tables()
        self.test_dhH_metric_is_zero_for_no_change()
        self.test_dhI_kinovalite_top_candidate()
        self.test_dhJ_compensation_adds_in_quadrature()
        self.test_dhM_fixed_flange_row_is_in_the_fk()
        self.test_dhK_prismatic_route_is_blocked_not_dropped()
        self.test_dhL_latex_statement()
        self.test_dhN_freezing_the_prismatic_joint()
        self.test_dhO_no_wrist_with_a_prismatic_joint()
        self.test_dhP_no_simplified_arm_of_lower_rank()

    #  ----------------------------------------------------  the zero test

    def test_dhA_zero_test_handles_float_zero(self):
        '''is_zero must see Float 0.0 as zero, and an unknown symbol as
           undecidable.

           This is the highest-severity trap in the module:  sp.Float(0.0) == 0
           is FALSE in sympy, and the DH tables mix Integer 0 with Float 0.0
           (Stanford, Bartell, Palm13 ...).  With `== 0` the detector reports NO
           triples for those robots -- silently, looking like bad geometry
           rather than a broken test.'''
        fs = ' dh_analysis is_zero FAIL'
        self.assertTrue(is_zero(sp.Float(0.0)),  fs + ' (Float 0.0)')
        self.assertTrue(is_zero(sp.Integer(0)),  fs + ' (Integer 0)')
        self.assertTrue(is_zero(sp.sympify('0.0')), fs + " ('0.0')")
        self.assertFalse(is_zero(sp.Float(57.0)), fs + ' (57.0 is not zero)')
        self.assertIsNone(is_zero(sp.Symbol('d_2')),
                          fs + ' (a bare symbol must be UNDECIDABLE, not False)')
        #  and the trap itself, so nobody "simplifies" is_zero back to == 0
        self.assertFalse(sp.Float(0.0) == 0,
                         fs + ' (sympy changed: Float(0.0) == 0 is now True, '
                         'the comment in this module needs updating)')

    #  ----------------------------------------------------  the j range

    def test_dhB_triple_range_excludes_joint_zero(self):
        '''j is a 1-based JOINT number used as a 0-based ROW index.

           j = 0 would name a nonexistent joint 0 and read a_0 / d_1, which are
           zero on most arms -- manufacturing a spurious triple almost
           everywhere.  Brad (3 DOF) is the regression case: it reported five
           triples before the range was restricted.'''
        fs = ' dh_analysis joint_triples FAIL'
        self.assertEqual(joint_triples(6), [1, 2, 3, 4], fs + ' (6 dof)')
        self.assertEqual(joint_triples(5), [1, 2, 3], fs + ' (5 dof)')
        self.assertEqual(joint_triples(3), [1], fs + ' (3 dof)')
        for n in range(1, 10):
            self.assertNotIn(0, joint_triples(n), fs + ' (joint 0 does not exist)')

        dh, vv, pvals, ndof = _robot('Brad')
        self.assertEqual(_kinds(dh, pvals, ndof), set(),
                         fs + ' (Brad, 3 DOF, must report NO triples)')

    #  ----------------------------------------------------  known geometry

    def test_dhC_spherical_wrists(self):
        '''The classic spherical wrist: axes 4,5,6 intersecting.'''
        fs = ' dh_analysis spherical wrist FAIL'
        for name in ('Puma', 'KawasakiRS007L', 'KR16', 'Khat6DOF'):
            dh, vv, pvals, ndof = _robot(name)
            self.assertIn('int(4,5,6)', _kinds(dh, pvals, ndof),
                          fs + ' (%s has a spherical wrist)' % name)

    def test_dhD_parallel_triples(self):
        '''The parallel branch of the rule -- otherwise untested by the
           intersecting arms above.'''
        fs = ' dh_analysis parallel FAIL'
        for name, want in (('UR5', 'par(2,3,4)'), ('Arm_3', 'par(1,2,3)'),
                           ('Parkman13', 'par(2,3,4)'),
                           ('JennyGuoSp24', 'par(3,4,5)')):
            dh, vv, pvals, ndof = _robot(name)
            self.assertIn(want, _kinds(dh, pvals, ndof),
                          fs + ' (%s should report %s)' % (name, want))

    def test_dhE_collinear_axes(self):
        '''Stanford: the collinear-axes case.

           Its prismatic joint 3 slides along the very axis joint 4 rotates
           about, so axes 3 and 4 are ONE line and the triples are concurrent
           for any value of the prismatic variable.  The original rule reported
           none of these three, failing on two counts at once -- float zeros and
           the missing collinear clause.'''
        fs = ' dh_analysis collinear FAIL'
        dh, vv, pvals, ndof = _robot('Stanford')
        got = _kinds(dh, pvals, ndof)
        for want in ('int(2,3,4)', 'int(3,4,5)', 'int(4,5,6)'):
            self.assertIn(want, got, fs + ' (Stanford %s)' % want)

    def test_dhF_no_triple_robots(self):
        '''Arms with no triple of any kind.

           Note three of these SOLVE completely (Sims11, Olson13, Wachtveitl):
           Pieper's condition is sufficient, not necessary, so "no triple" must
           never be asserted to mean "unsolvable".'''
        fs = ' dh_analysis no-triple FAIL'
        for name in ('KinovaLite', 'Issue4', 'KawasakiRS05L', 'Sims11',
                     'Olson13', 'Wachtveitl', 'DZhang', 'Mackler13',
                     'Axtman13', 'ICP5p5_A21'):
            dh, vv, pvals, ndof = _robot(name)
            self.assertEqual(_kinds(dh, pvals, ndof), set(),
                             fs + ' (%s should report no triples)' % name)

    def test_dhG_synthetic_tables(self):
        '''Hand-built extremes, independent of any robot definition.'''
        fs = ' dh_analysis synthetic FAIL'

        #  every alpha zero -> parallel at every legal j;  a != 0 -> no intersect
        par = _table(0, 3, 5)
        k = _kinds(par, {}, 6)
        self.assertEqual(k, {'par(%d,%d,%d)' % (j, j+1, j+2)
                             for j in joint_triples(6)},
                         fs + ' (all-parallel table)')

        #  alpha = pi/2 everywhere and a != 0 -> nothing qualifies
        none = _table(sp.pi/2, 3, 5)
        self.assertEqual(_kinds(none, {}, 6), set(), fs + ' (no-triple table)')

        #  alpha = pi is still PARALLEL (sin(pi) == 0): the axis flips, the line
        #  direction is what matters, not the sign
        flip = _table(sp.pi, 3, 5)
        self.assertTrue(all(t['kind'] == 'parallel'
                            for t in pieper_triples(flip, {}, 6)),
                        fs + ' (alpha = pi must count as parallel)')

    #  ----------------------------------------------------  the metric

    def test_dhH_metric_is_zero_for_no_change(self):
        '''An unmodified table must measure exactly zero displacement.'''
        fs = ' dh_analysis metric FAIL'
        dh, vv, pvals, ndof = _robot('Puma')
        m = displacement_metric(dh, sp.Matrix(dh), pvals, vv, ndof, n=25, seed=3)
        self.assertAlmostEqual(m['max_dp'], 0.0, places=9, msg=fs + ' (dp)')
        self.assertAlmostEqual(m['max_dth'], 0.0, places=9, msg=fs + ' (dth)')

    def test_dhI_kinovalite_top_candidate(self):
        '''KinovaLite: the motivating robot.

           Zeroing d_5 = 0.057 m removes a pure translation in a rotated
           frame, so the position error is EXACTLY 0.057 m at every
           configuration and the orientation is untouched.  hybrid_plan.md
           measured the same thing (57 mm), and it must rank first -- the next
           candidate costs 0.245 m.'''
        fs = ' dh_analysis KinovaLite FAIL'
        dh, vv, pvals, ndof = _robot('KinovaLite')
        ranked = rank_candidates(dh, pvals, vv, ndof, n=40, seed=1)
        self.assertTrue(ranked, fs + ' (no candidates at all)')

        top = ranked[0]
        self.assertEqual(top['axes'], (4, 5, 6), fs + ' (wrong triple)')
        self.assertEqual(top['kind'], 'intersect', fs + ' (wrong kind)')
        self.assertEqual(len(top['edits']), 1, fs + ' (should be a single edit)')
        self.assertEqual(top['edits'][0]['symbol'], 'd_5', fs + ' (wrong cell)')
        self.assertTrue(is_zero(top['edits'][0]['to']), fs + ' (should zero it)')

        m = top['metric']
        self.assertAlmostEqual(m['mean_dp'], 0.057, places=9,
                               msg=fs + ' (mean ||dp|| must be exactly 0.057)')
        self.assertAlmostEqual(m['max_dp'], 0.057, places=9, msg=fs + ' (max)')
        self.assertAlmostEqual(m['mean_dth'], 0.0, places=9,
                               msg=fs + ' (orientation must be untouched)')
        self.assertLess(top['cost'], ranked[1]['cost'],
                        fs + ' (must rank strictly first)')

    def test_dhJ_compensation_adds_in_quadrature(self):
        '''Trying to COMPENSATE for a zeroed offset makes things worse.

           Rolling KinovaLite's 0.057 m into d_6 gives 0.057*sqrt(2) = 0.08061,
           not 0,
           because the two offsets are orthogonal and add in quadrature.
           hybrid_plan.md reports 80.6 mm;  reproducing it is an independent
           check on the metric, since nothing in the code knows that number.'''
        fs = ' dh_analysis compensation FAIL'
        dh, vv, pvals, ndof = _robot('KinovaLite')

        plain = sp.Matrix(dh); plain[4, D] = 0
        comp = sp.Matrix(dh);  comp[4, D] = 0
        comp[5, D] = sp.sympify(dh[5, D]) + sp.Rational(57, 1000)

        mp = displacement_metric(dh, plain, pvals, vv, ndof, n=40, seed=7)
        mc = displacement_metric(dh, comp, pvals, vv, ndof, n=40, seed=7)
        self.assertAlmostEqual(mp['mean_dp'], 0.057, places=9, msg=fs + ' (plain)')
        self.assertAlmostEqual(mc['mean_dp'], 0.057*np.sqrt(2.0), places=7,
                               msg=fs + ' (compensated should be 0.057*sqrt(2))')
        self.assertGreater(mc['mean_dp'], mp['mean_dp'],
                           fs + ' (compensating must be WORSE, not better)')

    def test_dhK_prismatic_route_is_blocked_not_dropped(self):
        '''A route that needs zeroing a prismatic joint variable is reported
           BLOCKED, never silently omitted.

           Bartell's d_2 and d_4 are joint variables.  Dropping the route
           quietly would look identical to "this triple needs no work".'''
        fs = ' dh_analysis blocked-route FAIL'
        dh, vv, pvals, ndof = _robot('Bartell')
        cands = candidate_simplifications(dh, pvals, vv, ndof)
        #  Bartell satisfies every triple already, so there is nothing to buy
        self.assertEqual(cands, [], fs + ' (Bartell already has triples)')

        #  a synthetic arm whose middle d IS the joint variable and whose
        #  geometry does not otherwise qualify
        dh2 = _table(sp.pi/2, 0, 5)
        dh2[2, D] = sp.Symbol('d_3')          # joint 3 prismatic
        vv2 = [1, 1, 0, 1, 1, 1]
        blocked = [c for c in candidate_simplifications(dh2, {}, vv2, 6)
                   if c['route'] == 'zero_offsets' and c['blocked']]
        self.assertTrue(blocked,
                        fs + ' (expected a blocked zero_offsets route for the '
                        'prismatic joint variable)')
        self.assertIn('prismatic', blocked[0]['blocked'], fs + ' (say why)')


    def test_dhL_latex_statement(self):
        '''The report statement must be true, and must state the logic right.

           The tempting sentence -- "no triple, therefore no closed form" -- is
           false:  9 of the 32 robots have no triple and solve completely.  A
           report that claimed otherwise would be worse than no report.'''
        fs = ' dh_analysis latex FAIL'

        #  a robot WITH a wrist
        dh, vv, pvals, ndof = _robot('Puma')
        tex = pieper_latex(dh, pvals, ndof, 'Puma')
        self.assertIn(r'\section{Joint Axis Geometry', tex, fs + ' (no section)')
        self.assertIn('(4, 5, 6)', tex, fs + ' (Puma wrist missing)')
        self.assertIn('sufficient', tex, fs)
        self.assertIn('not known to be necessary', tex,
                      fs + ' (must not claim Pieper is necessary)')

        #  a robot with NONE
        dh, vv, pvals, ndof = _robot('KinovaLite')
        tex = pieper_latex(dh, pvals, ndof, 'KinovaLite')
        self.assertIn('No triple', tex, fs + ' (should say none were found)')
        self.assertIn('does not prove', tex,
                      fs + ' (must not imply no closed form exists)')
        self.assertNotIn(r'\begin{itemize}', tex,
                         fs + ' (no list when there is nothing to list)')

        #  underscores in a robot name must be escaped or LaTeX breaks
        dh, vv, pvals, ndof = _robot('Chair_Helper')
        tex = pieper_latex(dh, pvals, ndof, 'Chair_Helper')
        self.assertIn(r'Chair\_Helper', tex, fs + ' (unescaped underscore)')
        self.assertNotIn('Chair_Helper', tex, fs + ' (raw underscore survives)')

        #  the collinear case must be labelled as such, not silently lumped in
        dh, vv, pvals, ndof = _robot('Stanford')
        tex = pieper_latex(dh, pvals, ndof, 'Stanford')
        self.assertIn('collinear', tex,
                      fs + ' (Stanford has a collinear pair -- say so)')
        #  alpha must render as a greek letter, not the raw 'al_' name
        self.assertNotIn('al_', tex, fs + " ('al_4' leaked into the LaTeX")
        self.assertIn(r'\alpha', tex, fs + ' (alpha not rendered)')

    def test_dhM_fixed_flange_row_is_in_the_fk(self):
        '''S6:  a 7-joint arm whose 8th DH row is a fixed flange (d = l_8,
           Panda7's layout).  compile_rows() keeps all 8 rows, with joint
           slots for the first 7 only, and fk_numeric() multiplies all 8:
           the hand sits l_8 beyond frame 7 along its z axis.'''
        fs = ' dh_analysis flange FAIL'
        th = ['th_%d' % (i+1) for i in range(7)] + [0]
        al = [0, -sp.pi/2, sp.pi/2, sp.pi/2, -sp.pi/2, sp.pi/2, sp.pi/2, 0]
        a_ = [0, 0, 0, 'l_3', 0, 0, 0, 0]
        d_ = ['l_1', 0, 0, 0, 'l_5', 0, 0, 'l_8']
        dh = sp.Matrix([[sp.sympify(al[r]), sp.sympify(a_[r]),
                         sp.sympify(d_[r]), sp.sympify(th[r])] for r in range(8)])
        vv = [1]*7 + [0]
        pv = {'l_1': 0.33, 'l_3': 0.08, 'l_5': 0.38, 'l_8': 0.1}
        rows, slots, kinds, defaulted = compile_rows(dh, pv, vv, 7)
        self.assertEqual(rows.shape, (8, 4), fs)
        self.assertEqual(len(slots), 7, fs + ' (the flange is not a joint)')
        self.assertEqual(defaulted, [], fs)
        q = np.random.default_rng(3).uniform(-np.pi, np.pi, 7)
        for i, (r, c) in enumerate(slots):
            rows[r, c] = q[i]
        T = np.asarray(fk_numeric(rows), dtype=float)
        T7 = np.eye(4)
        for r in range(7):
            T7 = T7 @ np.asarray(Link_N(*rows[r]), dtype=float)
        self.assertLess(np.abs(T[:3, 3] - (T7[:3, 3] + 0.1*T7[:3, 2])).max(),
                        1e-12, fs + ' (flange offset missing)')
        self.assertLess(np.abs(T[:3, :3] - T7[:3, :3]).max(), 1e-12, fs)

    def test_dhO_no_wrist_with_a_prismatic_joint(self):
        '''Axes meeting at a point decouple position from orientation only for
           three revolute joints:  with joint 6 prismatic, no 'intersect'
           candidate for a triple holding it is usable;  each is recorded as
           blocked, with the reason.'''
        fs = ' dh_analysis prismatic-wrist FAIL'
        dh = _table(sp.pi/2, sp.Rational(1, 10), sp.Rational(1, 5))
        dh[5, TH] = 0
        dh[5, D] = sp.Symbol('d_6')            # joint 6 prismatic
        vv = [1, 1, 1, 1, 1, 0]
        cands = [c for c in candidate_simplifications(dh, {}, vv, 6)
                 if 6 in c['axes'] and c['kind'] == 'intersect']
        self.assertTrue(cands, fs + ' (the triple (4, 5, 6) was not reported)')
        for c in cands:
            self.assertIsNone(c['dh_simp'], fs + ' (a usable wrist with joint 6)')
            self.assertIn('prismatic', c['blocked'], fs + ' (say why)')
        #  the triples of three revolute joints still get candidates
        self.assertTrue([c for c in candidate_simplifications(dh, {}, vv, 6)
                         if c['axes'] == (1, 2, 3) and c['dh_simp'] is not None], fs)

    def test_dhP_no_simplified_arm_of_lower_rank(self):
        '''A simplification that puts two axes on one line (twist 0 and the
           offset a set to 0) leaves an arm with a joint fewer than it seems:
           rank_candidates blocks every candidate whose simplified arm has a
           lower generic rank than the true arm.  Here twist 0 between axes 5
           and 6:  zeroing a_5 makes them co-linear.'''
        from ikbtbasics.subspace import generic_rank
        fs = ' dh_analysis rank-drop FAIL'
        dh = _table(sp.pi/2, sp.Rational(1, 10), sp.Rational(1, 5))
        dh[5, AL] = 0
        vv = [1] * 6
        joints = [dh[r, TH] for r in range(6)]
        m = generic_rank(dh, vv, {}, joints)['m']
        ranked = rank_candidates(dh, {}, vv, 6, n=20, seed=1)
        lost = [c for c in ranked if c['blocked'] and 'rank' in c['blocked']]
        self.assertTrue(lost, fs + ' (no candidate was blocked for rank)')
        for c in ranked:
            if c['dh_simp'] is not None:
                self.assertEqual(generic_rank(c['dh_simp'], vv, {}, joints)['m'],
                                 m, fs + ' (a usable candidate loses rank)')
                self.assertLess(c['cost'], float('inf'), fs)

    def test_dhN_freezing_the_prismatic_joint(self):
        '''chain_triples:  holding the prismatic joint fixed makes its two
           neighbours consecutive, at a fixed angle.  A 7-joint arm's
           first rows:  twist pi between axes 1 and 2 (parallel), then +pi/2 and
           -pi/2 around prismatic joint 3, so axis 4 is parallel to axis 2
           for any d_3.  Checked against numeric FK on 20 test arms of 7 and 8 joints.'''
        fs = ' dh_analysis chain_triples FAIL'
        th1, th2, th4, th5, d3, a1, a2, a4 = sp.symbols('th_1 th_2 th_4 th_5 d_3 a_1 a_2 a_4')
        dh = sp.Matrix([[0, 0, 0, th1],
                        [sp.pi, a1, 0, th2],
                        [sp.pi/2, a2, d3, 0],
                        [-sp.pi/2, 0, 0, th4],
                        [0, a4, 0, th5]])
        vv = [1, 1, 0, 1, 1]
        pv = {a1: 0.3, a2: 0.2, a4: 0.25}
        axes = lambda frozen: [t['axes'] for t in chain_triples(dh, pv, vv, 5, frozen)]
        self.assertEqual(axes(()), [], fs + ' (a moving prismatic joint joins no triple)')
        self.assertEqual(axes((3,)), [(1, 2, 4), (2, 4, 5)],
                         fs + ' (d_3 fixed: 1,2,4 and 2,4,5 parallel)')
        self.assertEqual(axes((2,)), [], fs + ' (moving d_3 still lies between 1 and 4)')
        #  make joint 3 revolute:  freezing it no longer keeps axis 4 parallel
        dh2 = dh.copy()
        dh2[2, 3] = sp.Symbol('th_3')
        self.assertFalse(axes_parallel(dh2, pv, 2, 4),
                         fs + ' (a revolute joint between them turns axis 4)')


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver019)
    unittest.TextTestRunner(verbosity=2).run(suite)


##   Self Tests
if __name__ == "__main__":
    run_test()
