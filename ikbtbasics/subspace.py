#!/usr/bin/python
#
#   subspace.py --  the generic rank m of an arm's Jacobian, from the DH table
#
#   n joints, but the end effector moves in only m independent directions:
#   m is the rank of the Jacobian at a generic joint-pose, the dimension of
#   the manipulator subspace (IKdocs/manip_subspace.md §1.1).  kr = n - m is
#   the degree of redundancy.  IKdocs/redundancy_design.md §3.3, §4.1, §4.2.
#
#   NO SYMBOLIC FK.  The Jacobian is the geometric one, built from frames
#   multiplied out from the DH rows at sample joint-poses:  a revolute
#   joint's column is [z_i x (p_tool - p_i) ; z_i], a prismatic one's
#   [z_i ; 0].  So the rank is known in about a second, before the minutes the
#   symbolic FK can take, and for any number of DH rows.
#
#   EXACT ARITHMETIC, NO TOLERANCE, where the arm allows it.  A revolute joint
#   value is sampled through its half-angle t = tan(th/2), so cos and sin are
#   the rationals (1-t^2)/(1+t^2) and 2t/(1+t^2);  lengths are the rationals
#   their decimals spell;  an alpha that is a multiple of pi/2 has cos and sin
#   in {0, +-1}.  The rank of a rational matrix is then exact.  An alpha that
#   is NOT a multiple of pi/2 (Craig417's pi/4, Raven-II's al_1) has an
#   irrational cosine, and those arms are done in 60-digit floats instead,
#   where a singular value of 1e-40 against 1 is unambiguous.  A float64 SVD at
#   the same joint-poses is kept as a cross-check (float_m).
#
#   A random rational joint-pose drops the rank only on a set of measure zero
#   (Schwartz-Zippel), so the maximum over N_DRAWS of them is the generic rank.
#   A parameter with no pvals entry gets a random rational too, not 1.0:  two
#   unrelated lengths both set to 1.0 is a coincidence that could drop it.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import itertools
import unittest

import mpmath
import numpy as np
import sympy as sp

AL, A, D, TH = 0, 1, 2, 3     # Craig DH columns, as kin_cl and dh_analysis
N_DRAWS = 4                   # random joint-poses;  the rank is the maximum
SEED = 20261119               # fixed, so every run reports the same thing
DPS = 60                      # digits for an arm whose alpha is not nice
MP_RANK_TOL = mpmath.mpf('1e-40')   # relative singular-value cut, 60 digits
FLOAT_RANK_TOL = 1e-9               # relative singular-value cut, float64


def _rational(v):
    '''A number as the rational its decimal spells (0.0825 -> 33/400).'''
    if isinstance(v, (int, np.integer)):
        return sp.Integer(int(v))
    return sp.Rational(repr(float(v)))


def _random_rational(rng):
    '''A generic rational of moderate size, never 0.'''
    return sp.Rational(int(rng.integers(1, 2000)), int(rng.integers(1, 2000))) \
        * (1 if rng.random() < 0.5 else -1)


def _half_angle(t):
    '''(cos, sin) of 2*atan(t), as exact rationals.'''
    return (1 - t**2) / (1 + t**2), 2 * t / (1 + t**2)


def _quarter_turns(alpha):
    '''k if alpha == k*pi/2 exactly (k mod 4), else None.'''
    q = sp.nsimplify(sp.sympify(alpha) / (sp.pi / 2))
    if q.is_Integer:
        return int(q) % 4
    v = float(sp.sympify(alpha)) / (np.pi / 2)
    if abs(v - round(v)) < 1e-12:     # '0.5*pi' and other float spellings
        return int(round(v)) % 4
    return None


def joint_rows(dh, vv, joints):
    '''[(row, column, symbol, kind)], one per joint, in chain order.

       A row is a joint when its joint cell (theta if vv is 1, d if 0) holds
       one of the joint symbols;  Wrist's 'B + pi/2' is joint B.'''
    out = []
    jset = {getattr(j, 'symbol', j) for j in joints}   # unknown objects too
    for r in range(dh.shape[0]):
        c = TH if vv[r] == 1 else D
        syms = sp.sympify(dh[r, c]).free_symbols & jset
        if len(syms) > 1:
            raise ValueError(f'DH row {r} cell {c} holds two joint variables, '
                             f'{sorted(map(str, syms))}')
        if syms:
            out.append((r, c, syms.pop(), 'rot' if c == TH else 'pris'))
    return out


class _Arm:
    '''The DH table resolved once:  every constant cell a number, the joint
       cells kept as expressions in their joint symbol.'''

    def __init__(self, dh, vv, pvals, joints, rng):
        self.dh, self.vv = dh, vv
        self.joints = joint_rows(dh, vv, joints)
        jsyms = {j[2] for j in self.joints}
        num = {sp.Symbol(str(k)) if isinstance(k, str) else k: v
               for k, v in (pvals or {}).items() if not isinstance(v, str)}
        self.defaulted = []
        self.cells = []            # per row: 4 sympy expressions
        missing = {}
        for r in range(dh.shape[0]):
            row = []
            for c in range(4):
                e = sp.sympify(dh[r, c]).subs(num)
                for s in sorted(e.free_symbols - jsyms, key=str):
                    if s not in missing:
                        if c == AL:
                            #  a random generic angle, kept exact:  through
                            #  its half-angle, as for a joint value
                            missing[s] = ('angle', _random_rational(rng))
                        else:
                            missing[s] = ('length', _random_rational(rng))
                        self.defaulted.append(str(s))
                row.append(e)
            self.cells.append(row)
        self.missing = missing
        self.n = len(self.joints)
        #  (cos, sin) of every alpha and every constant theta offset, exact
        #  where it is a multiple of pi/2 (or a missing angle, a half-angle
        #  rational), else None;  ONE None anywhere and the whole arm is done
        #  in DPS-digit floats, so that every sample is in one arithmetic.
        jrow = {j[0]: j for j in self.joints}
        self.alpha_cs, self.offset_cs = [], []
        for r in range(dh.shape[0]):
            self.alpha_cs.append(self._exact_cs(self.cells[r][AL]))
            th = self.cells[r][TH]
            if r in jrow and jrow[r][3] == 'rot':
                s_j = jrow[r][2]
                if sp.diff(th, s_j) != 1:
                    raise ValueError(f'theta cell {th}:  joint {s_j} must '
                                     f'appear as {s_j} + constant')
                th = sp.expand(th - s_j)
            self.offset_cs.append(self._exact_cs(th))
        self.exact = all(cs is not None
                         for cs in self.alpha_cs + self.offset_cs)

    def _exact_cs(self, e):
        '''(cos, sin) of a constant angle, exactly, or None.'''
        if e.free_symbols:
            if len(e.free_symbols) == 1 and e == next(iter(e.free_symbols)) \
                    and self.missing[e][0] == 'angle':
                return _half_angle(self.missing[e][1])
            return None
        k = _quarter_turns(e)
        return None if k is None else [(1, 0), (0, 1), (-1, 0), (0, -1)][k]

    def _value(self, e, subs=None):
        '''A constant cell (or a prismatic joint's), every symbol given its
           sample or random value.'''
        e = e.subs(subs or {})
        for s in e.free_symbols:
            e = e.subs(s, self.missing[s][1])
        return e if self.exact else _mp(e)

    def _cs(self, exact_cs, e):
        '''(cos, sin) of an angle cell:  the exact pair, or DPS digits.'''
        if self.exact:
            return exact_cs
        if exact_cs is not None:
            return _mp(exact_cs[0]), _mp(exact_cs[1])
        v = self._value(e)
        return mpmath.cos(v), mpmath.sin(v)

    def jacobian(self, rng):
        '''6 x n geometric Jacobian at one random joint-pose:  a sympy
           Matrix of rationals (exact) or an mpmath matrix (DPS digits), and
           the same in float64.  Call inside mpmath.workdps(DPS).'''
        q = {s: _random_rational(rng)         # t = tan(th/2), or a length
             for (r, c, s, kind) in self.joints}
        M = sp.Matrix if self.exact else mpmath.matrix
        T = sp.eye(4) if self.exact else mpmath.eye(4)
        jrow = {j[0]: j for j in self.joints}
        z_axes, origins = [], []
        for r in range(self.dh.shape[0]):
            a = self._value(self.cells[r][A])
            ca, sa = self._cs(self.alpha_cs[r], self.cells[r][AL])
            co, so = self._cs(self.offset_cs[r], self.cells[r][TH])
            if r in jrow and jrow[r][3] == 'rot':
                #  theta = joint + offset:  the joint by its half-angle
                cj, sj = _half_angle(q[jrow[r][2]])
                if not self.exact:
                    cj, sj = _mp(cj), _mp(sj)
                ct, st = cj * co - sj * so, sj * co + cj * so
                d = self._value(self.cells[r][D])
            else:
                ct, st = co, so
                d = self._value(self.cells[r][D], q)
            #  Craig's modified-DH link transform, pykinsym.Link_N
            T = T * M([[ct,      -st,      0,   a],
                       [st * ca, ct * ca, -sa, -sa * d],
                       [st * sa, ct * sa,  ca,  ca * d],
                       [0,       0,        0,   1]])
            if r in jrow:
                z_axes.append([T[i, 2] for i in range(3)])
                origins.append([T[i, 3] for i in range(3)])
        p_tool = [T[i, 3] for i in range(3)]
        cols = []
        for (r, c, s, kind), z, p in zip(self.joints, z_axes, origins):
            if kind == 'rot':
                v = [p_tool[i] - p[i] for i in range(3)]
                cols.append([z[1] * v[2] - z[2] * v[1],
                             z[2] * v[0] - z[0] * v[2],
                             z[0] * v[1] - z[1] * v[0]] + z)
            else:
                cols.append(z + [0, 0, 0])
        J = M(cols).T
        Jf = np.array((J.evalf() if self.exact else J).tolist(), dtype=float)
        return J, Jf


def _mp(x):
    '''A sympy number (or a plain one) as a DPS-digit mpmath float.'''
    if isinstance(x, mpmath.mpf):
        return x
    x = sp.sympify(x)
    if x.is_Rational:
        return mpmath.mpf(int(x.p)) / int(x.q)
    return mpmath.mpf(str(sp.N(x, DPS)))


def _rank(J, exact):
    if exact:
        return J.rank()
    s = mpmath.svd_r(J, compute_uv=False)
    smax = max(s) if len(s) else 0
    return sum(1 for v in s if smax > 0 and v > smax * MP_RANK_TOL)


def _float_rank(Jf):
    s = np.linalg.svd(Jf, compute_uv=False)
    return int(np.sum(s > s[0] * FLOAT_RANK_TOL)) if s.size and s[0] > 0 else 0


def _drop(J, keep, exact):
    if exact:
        return J[:, keep]
    out = mpmath.matrix(J.rows, len(keep))
    for i in range(J.rows):
        for jj, k in enumerate(keep):
            out[i, jj] = J[i, k]
    return out


def generic_rank(dh, vv, pvals, joints, draws=N_DRAWS, seed=SEED):
    '''Analyse an arm from its DH table alone.  Returns a dict:

           n, m, kr      joints, generic rank, degree of redundancy
           joints        joint symbol names, chain order
           kinds         'rot' / 'pris' per joint
           ranks_without {(name, ...): rank of J without those kr columns}
                         -- every kr-subset;  {} when kr == 0
           admissible    the kr-subsets whose removal keeps rank m:  a valid
                         set of free joints (redundancy_design.md §4.2)
           exact         True:  rational arithmetic;  False:  DPS-digit floats
           float_m       the same rank from a float64 SVD (a cross-check)
           defaulted     parameters with no value, given a random one
           Js            the sample Jacobians, float64 (for the cause checks)'''

    vv = list(vv)
    rng = np.random.default_rng(seed)
    arm = _Arm(dh, vv, pvals, joints, rng)
    exact = arm.exact
    with mpmath.workdps(DPS):
        Js, Jfs = zip(*[arm.jacobian(rng) for _ in range(draws)])
        return _summarise(arm, Js, Jfs, exact)


def _summarise(arm, Js, Jfs, exact):
    n = arm.n
    m = max(_rank(J, exact) for J in Js)
    float_m = max(_float_rank(Jf) for Jf in Jfs)
    kr = n - m
    names = [str(j[2]) for j in arm.joints]
    ranks_without, admissible = {}, []
    if kr > 0:
        for free in itertools.combinations(range(n), kr):
            keep = [i for i in range(n) if i not in free]
            rk = max(_rank(_drop(J, keep, exact), exact) for J in Js)
            key = tuple(names[i] for i in free)
            ranks_without[key] = rk
            if rk == m:
                admissible.append(key)
    return {'n': n, 'm': m, 'kr': kr, 'joints': names,
            'kinds': [j[3] for j in arm.joints],
            'ranks_without': ranks_without, 'admissible': admissible,
            'exact': exact, 'float_m': float_m,
            'defaulted': arm.defaulted, 'Js': Jfs}


def likely_cause(sub):
    '''The banner's middle line (redundancy_design.md §2.2):  why this arm
       is redundant, when the DH table shows it.  None for an arm that is not.'''
    n, m, names = sub['n'], sub['m'], sub['joints']
    if sub['kr'] <= 0:
        return None
    if n > 6:
        return f'it has more than 6 joints'
    Js = sub['Js']

    def unit(v):
        nv = np.linalg.norm(v)
        return v / nv if nv > 0 else v

    #  every axis parallel, all revolute:  the arm moves in a plane
    if all(k == 'rot' for k in sub['kinds']) and n >= 2:
        par = True
        for J in Js:
            z0 = unit(J[3:, 0])
            for i in range(1, n):
                if np.linalg.norm(np.cross(z0, unit(J[3:, i]))) > 1e-9:
                    par = False
        if par:
            return (f'all {n} joint axes are parallel, so the arm moves in '
                    f'a plane')
    #  two joints whose columns are dependent at every sample:  one motion
    for i in range(n):
        for j in range(i + 1, n):
            if all(np.linalg.matrix_rank(J[:, [i, j]], tol=1e-9
                                         * max(1.0, np.abs(J).max())) < 2
                   for J in Js):
                if sub['kinds'][i] == sub['kinds'][j] == 'rot':
                    return (f'joints {names[i]} and {names[j]} share one '
                            f'axis, so they make the same motion')
                return (f'joints {names[i]} and {names[j]} make the same '
                        f'motion')
    return "its joint axes leave the Jacobian rank-deficient everywhere"


def banner(name, sub, model_file=None):
    '''What the user is told before the FK starts (redundancy_design.md
       §2.2), as a list of lines.  [] for an arm with n = m = 6.'''
    n, m, kr = sub['n'], sub['m'], sub['kr']
    model_file = model_file or f'Robot_Models/{name}.json'
    if kr > 0:
        title = f'**  {name} is KINEMATICALLY REDUNDANT'
        bar = '*' * 72
        cause = likely_cause(sub)
        joint_s = 'joint' if kr == 1 else 'joints'
        return [bar, f'{title:<70}**', bar,
                f'   It has {n} joints, but its end effector can move in only '
                f'{m}',
                f'   independent directions:  {cause}.',
                '',
                '   Each reachable end-effector-pose is therefore reached by '
                'infinitely',
                f'   many joint-poses.  IKBT will treat {kr} {joint_s} as free '
                f'parameter{"s" if kr > 1 else ""}, solve',
                f'   the other {m} in closed form, and choose the free '
                f'{joint_s} for you.',
                '',
                '   If you did not intend a redundant arm, check the DH table '
                'in',
                f'   {model_file}.']
    if m < 6:
        return [f'{name} has {n} joints, so its end effector reaches a '
                f'{m}-dimensional subset of end-effector-poses.']
    return []


def arm_numeric(dh, vv, pvals, joints):
    '''(fk, jac):  float64 callables of a joint-pose q (joint order), from
       the DH table directly, for an arm that has no FK_numeric module --
       any number of rows.  fk(q) is the 4x4 tool frame;  jac(q) the 6 x n
       geometric Jacobian in the base frame, rows [v ; w].  Every parameter
       needs a pvals entry.  The test oracle's arm (nullspace.py).'''
    jr = joint_rows(dh, vv, joints)
    syms = [j[2] for j in jr]
    num = {sp.Symbol(str(k)) if isinstance(k, str) else k: v
           for k, v in (pvals or {}).items() if not isinstance(v, str)}
    rows = []
    for r in range(dh.shape[0]):
        cells = [sp.sympify(dh[r, c]).subs(num) for c in range(4)]
        extra = set().union(*(e.free_symbols for e in cells)) - set(syms)
        if extra:
            raise ValueError(f'DH row {r}:  no value for '
                             f'{", ".join(sorted(map(str, extra)))}')
        rows.append(sp.lambdify(syms, cells, 'numpy'))
    is_joint = {j[0]: k for k, j in enumerate(jr)}
    kinds = [j[3] for j in jr]

    def frames(q):
        T = np.eye(4)
        out = []
        for r, f in enumerate(rows):
            al, a, d, th = (float(x) for x in f(*q))
            ca, sa, ct, st = np.cos(al), np.sin(al), np.cos(th), np.sin(th)
            T = T @ np.array([[ct,      -st,      0,   a],
                              [st * ca, ct * ca, -sa, -sa * d],
                              [st * sa, ct * sa,  ca,  ca * d],
                              [0,       0,        0,   1]])
            if r in is_joint:
                out.append(T.copy())
        return T, out

    def fk(q):
        return frames(q)[0]

    def jac(q):
        T, fr = frames(q)
        J = np.zeros((6, len(jr)))
        for k, F in enumerate(fr):
            z, p = F[:3, 2], F[:3, 3]
            if kinds[k] == 'rot':
                J[:3, k] = np.cross(z, T[:3, 3] - p)
                J[3:, k] = z
            else:
                J[:3, k] = z
        return J

    return fk, jac


def from_model(name):
    '''generic_rank() for a robot in Robot_Models/, by name.'''
    from ikbtfunctions.ik_robots import robot_params
    dh, vv, params, pvals, unks = robot_params(name)
    return generic_rank(dh, vv, pvals, unks)


def alpha_not_nice(dh):
    '''True when some alpha is not a multiple of pi/2, in sympy's exact
       reading -- the case the symbolic FK and solve are slow on.'''
    for r in range(dh.shape[0]):
        al = sp.sympify(dh[r, AL])
        if not (sp.sin(al) == 0 or sp.cos(al) == 0):
            return True
    return False


#####################################################################
#
#   Test code
#

class TestSolver037(unittest.TestCase):
    '''Generic rank from the DH table, against arms whose rank is known.'''

    def runTest(self):
        self.test_test_arms()
        self.test_square_arms()
        self.test_cause()
        self.test_missing_pvals()
        self.test_high_precision_rank_drop()

    def test_test_arms(self):
        '''The S0 test arms have the n, m and kr their files claim.'''
        want = {'Planar4R': (4, 3, 1), 'Planar5R': (5, 3, 2),
                'RR7': (7, 6, 1), 'Panda7': (7, 6, 1),
                'RailPanda8': (8, 6, 2)}
        for name, nmk in want.items():
            s = from_model(name)
            self.assertEqual((s['n'], s['m'], s['kr']), nmk, name)
            self.assertEqual(s['float_m'], s['m'], name)
            self.assertTrue(s['exact'], name)
        #  Planar4R:  any single joint is a valid free joint
        s = from_model('Planar4R')
        self.assertEqual(sorted(s['admissible']),
                         [('th_1',), ('th_2',), ('th_3',), ('th_4',)])
        #  Planar5R:  any 2 of 5, C(5, 2) = 10 sets, all admissible
        s = from_model('Planar5R')
        self.assertEqual(len(s['ranks_without']), 10)
        self.assertEqual(len(s['admissible']), 10)

    def test_square_arms(self):
        '''m = n for a spatial arm, a planar one, a prismatic one, and the
           two whose alpha is not a multiple of pi/2.'''
        for name, n, exact in [('Puma', 6, True), ('Arm_3', 3, True),
                               ('Chair_Helper', 5, True),
                               ('Craig417', 4, False),
                               ('Raven-II', 6, False), ('Wrist', 3, True)]:
            s = from_model(name)
            self.assertEqual((s['n'], s['m'], s['kr']), (n, n, 0), name)
            self.assertEqual(s['exact'], exact, name)
            self.assertEqual(s['float_m'], s['m'], name)
            self.assertIsNone(likely_cause(s))

    def test_cause(self):
        '''Each banner cause, on an arm made to have it.'''
        self.assertIn('parallel', likely_cause(from_model('Planar4R')))
        self.assertIn('more than 6', likely_cause(from_model('RR7')))
        #  Puma with joints 3 and 4 on one axis:  a = 0, alpha = 0 between
        th = sp.symbols('th_1:8')
        dh = sp.Matrix([[0, 0, 0, th[0]],
                        [-sp.pi/2, 0, 0, th[1]],
                        [0, 1, 0, th[2]],
                        [0, 0, 0, th[3]],
                        [-sp.pi/2, 0, 1, th[4]],
                        [sp.pi/2, 0, 0, th[5]]])
        s = generic_rank(dh, [1] * 6, {}, list(th[:6]))
        self.assertEqual((s['n'], s['m']), (6, 5))
        self.assertEqual(likely_cause(s),
                         'joints th_3 and th_4 share one axis, so they make '
                         'the same motion')
        b = banner('Twin', s)
        self.assertIn('KINEMATICALLY REDUNDANT', b[1])

    def test_high_precision_rank_drop(self):
        '''A rank drop on the 60-digit path:  Planar4R with its base turned
           by alpha = pi/4.  Every axis is still parallel, so m = 3;  at
           15 digits the zero singular value would be ~1e-16 and count.'''
        from ikbtfunctions.ik_robots import robot_params
        dh, vv, params, pvals, unks = robot_params('Planar4R')
        dh = dh.copy()
        dh[0, AL] = sp.pi / 4
        s = generic_rank(dh, vv, pvals, unks)
        self.assertFalse(s['exact'])
        self.assertEqual((s['n'], s['m'], s['kr']), (4, 3, 1))
        self.assertEqual(s['float_m'], 3)

    def test_missing_pvals(self):
        '''No pvals at all:  random rational lengths, the rank unchanged.'''
        from ikbtfunctions.ik_robots import robot_params
        dh, vv, params, pvals, unks = robot_params('Puma')
        s = generic_rank(dh, vv, {}, unks)
        self.assertEqual(s['m'], 6)
        self.assertTrue(s['defaulted'])


def run_test():
    print('\n\n==========  Test generic rank from the DH table  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver037)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
