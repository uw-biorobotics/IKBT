#!/usr/bin/python
#
#   onevar_ik.py --  the one-variable branch
#
#   When IKBT cannot solve a robot in closed form, ONE of its unknowns is often
#   all that stands in the way:  declare that variable known and the rest of the
#   arm falls out symbolically.  The solution is then closed form in six
#   variables and one parameter, and a 1-D numerical search over that parameter
#   finds the poses where it is actually a solution of the TRUE arm.
#
#   Friedman, D.C.W., Kowalewski, T., Jovanovic, R., Rosen, J. and Hannaford, B.
#   "Freeing the serial mechanism designer from inverse kinematic solvability
#   constraints", Applied Bionics and Biomechanics 7(3), 2010, 209-216.
#   (IKdocs/ holds the PDF;  C-Arm in ik_robots.py is that paper's arm.)
#
#   The pieces, in the order the branch ticks them:
#
#       onevar_rank    which unknown, declared known, restocks the most
#                      one-unknown equations?  THIS leaf decides whether the
#                      branch proceeds.
#       install_known  declare the next candidate known and install the reduced
#                      problem, so the solver that follows solves 5 unknowns
#                      instead of 6
#       (the symbolic solver again, over its own leaf set)
#
#   NOTHING ABOUT THE ROBOT CHANGES.  The DH table, the FK and the equations are
#   the true arm's throughout -- the only edit is to the list of unknowns, and
#   `count_unknowns()` reads that list, so a symbol missing from it is already a
#   constant everywhere downstream.  That is the whole mechanism, and it is why
#   this branch needs no derived robot and no second FK (contrast
#   hybrid_ik.install_simplified, which must build both).
#
#   WHAT COMES OUT IS A CONDITIONAL CLOSED FORM:  a one-parameter family of
#   joint vectors, exact only at those values of the assumed variable that
#   really do reach the goal pose.  It must never be written out under the
#   name of an unconditional solution -- the same rule the hybrid branch
#   follows when it names its files.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import contextlib
import io

import sympy as sp

import b3 as b3          # behavior trees

from ikbtbasics.ik_classes   import kinematics_pickle
from ikbtfunctions.ik_robots import robot_params
from ikbtfunctions.helperfunctions import count_unknowns


def fresh_problem(name):
    '''A pristine (Robot, unknowns) for `name`, straight from the FK cache.
         restore robot to pre-solution state.'''

    dh, vv, params, pvals, unks = robot_params(name)
    M, R, unks = kinematics_pickle(name, dh, params, pvals, vv, unks)
    R.name   = name
    R.params = params
    return R, unks


def rank_by_restock(counts, min_new=1, limit=None, by_three=False):
    '''Rank the unknowns on which one to *assume* is known.

       Rank variables by:  most new 1-unknown equations, then most 2-unknown, then the
       SIMPLEST of those equations (count_ops), then chain position.

       by_three (redundant arms only):  a free set whose remaining arm keeps a
       Pieper triple (`triple`) comes first, even if another set gives more
       1-unknown equations:  a 7-joint arm with prismatic joint 3 and
       axes 1, 2, 4 parallel has a closed form only with d_3 free, but th_2 free
       gives one more 1-unknown equation.  When NO candidate gives a
       1-unknown equation, the equation counts say little (RailPanda8:  the three sets
       with the most 3-unknown equations all free th_3 and solve nothing),
       so rank by the shape of the arm that is left, then by 3-unknown
       equations:
         1. it keeps a Pieper triple (three consecutive axes that meet at a
            point or are parallel, all three still unknown:  `triple`);
         2. its joints are one unbroken stretch of the chain, i.e. the free
            joints sit at the ends (`ends`), so what is left is an ordinary
            shorter arm between two fixed transforms;
         3. most 3-unknown equations.
       Panda7 picks th_7 (left:  the 6-joint Panda, shoulder triple (1,2,3)).
       RailPanda8 tries th_7,th_8 and then d_1,th_8 (left:  Panda again).'''

    if by_three and any(c['n1'] >= min_new for c in counts):
        usable = [c for c in counts if c['n1'] >= min_new or c.get('triple')]
        usable.sort(key=lambda c: (-c.get('triple', False), -c['n1'], -c['n2'],
                                   c['ops'], c['index']))
    else:
        usable = [c for c in counts if c['n1'] >= min_new]
        usable.sort(key=lambda c: (-c['n1'], -c['n2'], c['ops'], c['index']))
    if not usable and by_three:
        usable = [c for c in counts if c.get('n3', 0) > 0]
        usable.sort(key=lambda c: (-c.get('triple', False), -c.get('ends', False),
                                   -c['n3'], c['index']))
    return usable if limit is None else usable[:limit]


class onevar_rank(b3.Action):
    '''Rank the unknowns by what declaring each one known would restock, and
       put the ranked list on the blackboard. ('restock' == generates fresh
       equations in L1/L2/L3).

           SUCCESS  at least one candidate worth attempting.  Blackboard carries
                    `onevar_candidates` (ranked, best first) and `onevar_cursor`.
           FAILURE  no robot to reload, or no candidate restocks anything.

       For C-Arm, which has no 1-unknown equation at all and so cannot even
       start: ('freeze' means select as the 'known' variable.)

           freeze th_6    L1/L2/L3p = 4/33/77        <- ranked first
           freeze th_2                4/32/78
           freeze th_34               4/31/80
           freeze th_5                3/32/79
           freeze th_3                2/10/103
           freeze d_1                 1/9/104
           freeze th_4                0/12/103       <- dropped

       SUM-OF-ANGLES VARIABLES ARE NOT CANDIDATES (th_34 above is skipped).
       The generated search scans one JOINT over its range and puts the value
       into the joint-solution-vector;  a sum such as th_3 + th_4 is not a
       joint, so a solve that assumed it known could not be written out.

       Ranked on a FRESH reload, not on the blackboard's Robot:  the attempt
       that follows starts from a reload too (install_known), so this measures
       the problem the solver will actually be handed, and it leaves the live
       Robot untouched -- scan_for_equations() writes R.l1/l2/l3p in place.'''

    def __init__(self):
        super(onevar_rank, self).__init__()
        self.Name = 'One Variable Rank'
        self.BHdebug = False

        #  How many candidates the branch may attempt.  The ranking predicts
        #  solvability, it does not guarantee it, so there is a fallback -- but
        #  each attempt is a full symbolic solve, and an arm with seven unknowns
        #  would otherwise cost seven of them.
        self.max_candidates = 3
        self.min_new_eqns = 1

        #  free=True:  the REDUNDANT arm's version.
        #  The candidates are the sets of kr joints whose removal keeps the
        #  Jacobian's rank (`subspace['admissible']`, from the rank gate),
        #  declared FREE rather than assumed:  every value of them is a
        #  solution.  Sum-of-angles variables are not candidates here.
        self.free = False

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')

        bb.set('onevar_candidates', [])
        bb.set('onevar_cursor', 0)

        name = getattr(R, 'name', None)
        if not name:
            print(self.Name, ': the blackboard Robot has no name, so there is'
                  ' nothing to reload.')
            return b3.FAILURE

        try:
            #  SystemExit too:  robot_params() calls quit() on a name that is
            #  not in ROBOT_LIST, and that must not take the whole run down.
            R0, unks = fresh_problem(name)
        except (Exception, SystemExit) as e:
            print(self.Name, f': could not reload {name} -- '
                  f'{type(e).__name__}: {e}')
            return b3.FAILURE

        if self.free:
            sub = bb.get('subspace') or {}
            sets = [tuple(s) for s in sub.get('admissible', [])]
            #  for each free set, does the arm left keep a Pieper triple?
            #  (rank_by_restock).  Freezing the prismatic joint can create one.
            from ikbtbasics.dh_analysis import chain_triples
            with contextlib.redirect_stdout(io.StringIO()):
                dh, vv, _, pvals, joints = robot_params(name)
            joints = [str(u.symbol) for u in joints]   # the joints, in chain order
            def keeps_triple(names):
                frozen = [joints.index(nm) + 1 for nm in names if nm in joints]
                return bool(chain_triples(dh, pvals, vv, len(joints), frozen))
        else:
            #  joints only:  see "SUM-OF-ANGLES VARIABLES" above
            with contextlib.redirect_stdout(io.StringIO()):
                joints = [str(u.symbol) for u in robot_params(name)[4]]
            sets = [(str(u.symbol),) for u in unks if str(u.symbol) in joints]
        index = {str(u.symbol): u.n for u in unks}

        counts = []
        for names in sets:
            reduced = [v for v in unks if str(v.symbol) not in names]
            L1, L2, L3p = R0.scan_for_equations(reduced)
            #  positions of the joints left unknown (free=True only)
            left = [i for i, j in enumerate(joints) if j not in names] if self.free else []
            counts.append({
                'triple': self.free and keeps_triple(names),
                'ends':   bool(left) and left[-1] - left[0] + 1 == len(left),
                'robot':  name,
                'symbol': ','.join(names),
                'symbols': list(names),
                'index':  min(index.get(nm, 99) for nm in names),
                'n1':  len(L1),
                'n2':  len(L2),
                'n3p': len(L3p),
                'n3':  sum(1 for e in L3p
                           if count_unknowns(reduced, e.LHS)
                              + count_unknowns(reduced, e.RHS) == 3),
                'ops': sum(int(sp.count_ops(e.LHS)) + int(sp.count_ops(e.RHS))
                           for e in L1),
            })

        ranked = rank_by_restock(counts, min_new=self.min_new_eqns,
                                 limit=self.max_candidates, by_three=self.free)
        bb.set('onevar_candidates', ranked)

        if not ranked:
            print(self.Name, f': {name} -- declaring any one unknown known'
                  ' restocks no solvable equation.')
            return b3.FAILURE

        print('\n', self.Name, f': {name} -- best of {len(counts)} candidates'
              f" is {ranked[0]['symbol']} ({ranked[0]['n1']} new 1-unknown"
              f" equations, {ranked[0]['n2']} with two, {ranked[0]['n3']} with three"
              f"{', keeps a Pieper triple' if ranked[0]['triple'] else ''}"
              f"{', free joints at the chain ends' if self.free and ranked[0]['ends'] else ''})")

        if self.BHdebug:
            print('   %-8s %5s %5s %6s %6s' % ('known', 'L1', 'L2', 'L3p', 'ops'))
            for c in ranked:
                print('   %-8s %5d %5d %6d %6d'
                      % (c['symbol'], c['n1'], c['n2'], c['n3p'], c['ops']))

        return b3.SUCCESS


class install_known(b3.Action):
    '''Declare the next ranked candidate known and install the reduced problem,
       so the solver that follows solves one unknown fewer.

           SUCCESS  blackboard carries a freshly reloaded Robot, an unknown list
                    with the candidate REMOVED, freshly scanned equation lists,
                    and `onevar_source` describing what was assumed
           FAILURE  no candidates, or the ranked list is exhausted

       `onevar_source` is left on the blackboard for report_gen, and it is what
       stops a conditional solution being written out as an unconditional one.'''

    def __init__(self):
        super(install_known, self).__init__()
        self.Name = 'Install Known Variable'
        self.BHdebug = False
        self.free = False     # True:  redundant arm, writes redundant_source

    def tick(self, tick):
        bb = tick.blackboard
        cands = bb.get('onevar_candidates') or []
        cursor = bb.get('onevar_cursor') or 0

        if cursor >= len(cands):
            if cands:
                print(self.Name, f': all {len(cands)} candidates have been'
                      ' tried.')
            else:
                print(self.Name, ': no candidates on the blackboard.')
            return b3.FAILURE

        c = cands[cursor]
        bb.set('onevar_cursor', cursor + 1)

        try:
            R, unks = fresh_problem(c['robot'])
        except (Exception, SystemExit) as e:
            print(self.Name, f": could not reload {c['robot']} -- "
                  f'{type(e).__name__}: {e}')
            return b3.FAILURE

        names = c.get('symbols') or [c['symbol']]
        keep = [u for u in unks if str(u.symbol) not in names]
        if len(keep) != len(unks) - len(names):
            print(self.Name, f": {c['symbol']} is not an unknown of"
                  f" {c['robot']} -- the ranking is stale.")
            return b3.FAILURE

        L1, L2, L3p = R.scan_for_equations(keep)

        bb.set('Robot', R)
        bb.set('unknowns', keep)
        bb.set('eqns_1u',  L1)
        bb.set('eqns_2u',  L2)
        bb.set('eqns_3pu', L3p)

        counts = {k: c[k] for k in ('n1', 'n2', 'n3p', 'ops')}
        if self.free:
            #  A REDUNDANT arm:  the joints are free, not assumed.  A key of
            #  its own, so nothing that reads onevar_source (the 1-D root
            #  search, its code generation) mistakes it for a one-variable
            #  solve.
            bb.set('redundant_source', {
                'robot':   c['robot'],
                'free':    list(names),
                'attempt': cursor + 1,
                'of':      len(cands),
                'counts':  counts,
            })
            print('\n\n        REDUNDANT Solution started:  free joint(s)',
                  ', '.join(names), f"  (attempt {cursor + 1} of {len(cands)})\n")
        else:
            bb.set('onevar_source', {
                'robot':   c['robot'],
                'known':   c['symbol'],      # sp.Symbol(known) reconstructs it
                'attempt': cursor + 1,
                'of':      len(cands),
                'counts':  counts,
            })
            print('\n\n        ONE VARIABLE Solution started:  assuming',
                  c['symbol'], f"is known  (attempt {cursor + 1} of {len(cands)})\n")

        if self.BHdebug:
            print('   eqns 1u/2u/3pu = %d/%d/%d   unknowns = %d'
                  % (len(L1), len(L2), len(L3p), len(keep)))

        return b3.SUCCESS


#####################################################################
#
#   Test code
#

import unittest


class TestSolver028(unittest.TestCase):
    '''The one-variable branch:  the ranking, and the leaf that installs it.'''

    def setUp(self):
        print('\n\n===========  Test one-variable branch  ===================')
        return

    def runTest(self):
        self.test_ovA_ranking_prefers_the_biggest_restock()
        self.test_ovB_ranking_drops_a_candidate_that_restocks_nothing()
        self.test_ovC_rank_leaf_measures_a_real_robot()
        self.test_ovD_install_known_removes_one_unknown()
        self.test_ovE_install_known_walks_the_list_then_fails()
        self.test_ovF_each_attempt_starts_from_fresh_unknowns()
        self.test_ovG_free_rank_uses_the_admissible_sets()
        self.test_ovH_install_free_joints()

    #  Wrist throughout:  a real robot (the ranking needs real equations) and
    #  the cheapest one there is.  Its unknowns are A, B, C.
    ROBOT = 'Wrist'

    def synthetic(self, *rows):
        '''Candidate dicts from (symbol, n1, n2, ops, index) tuples.'''
        return [{'robot': 'Fake', 'symbol': s, 'n1': n1, 'n2': n2,
                 'n3p': 0, 'ops': ops, 'index': i} for s, n1, n2, ops, i in rows]

    def tick(self, node, bb):
        t = b3.BehaviorTree()
        t.root = node
        return t.tick('testing the one-variable branch', bb)

    def loaded_bb(self, name=None):
        '''A blackboard carrying a real Robot, as init_blackboard() leaves it.'''
        R, unks = fresh_problem(name or self.ROBOT)
        bb = b3.Blackboard()
        L1, L2, L3p = R.scan_for_equations(unks)
        bb.set('Robot', R)
        bb.set('unknowns', unks)
        bb.set('eqns_1u', L1)
        bb.set('eqns_2u', L2)
        bb.set('eqns_3pu', L3p)
        return bb

    def test_ovA_ranking_prefers_the_biggest_restock(self):
        '''n1 first, then n2, then simplicity, then chain order.'''
        fs = ' onevar ranking FAIL'

        ranked = rank_by_restock(self.synthetic(
            ('th_1', 2, 30, 10, 1),      # most 2-unknown, but fewer 1-unknown
            ('th_2', 4,  9, 50, 2),
            ('th_3', 4, 25, 50, 3),      # same n1 as th_2, more n2 -> ahead
            ('th_4', 4, 25, 20, 4),      # same n1 and n2, simpler -> ahead of both
        ))
        self.assertEqual([c['symbol'] for c in ranked],
                         ['th_4', 'th_3', 'th_2', 'th_1'], fs)

        #  a complete tie falls back to chain position, so reruns agree
        tied = rank_by_restock(self.synthetic(('th_5', 3, 3, 3, 5),
                                              ('th_2', 3, 3, 3, 2)))
        self.assertEqual([c['symbol'] for c in tied], ['th_2', 'th_5'],
                         fs + ' (tie is not broken by chain position)')

    def test_ovB_ranking_drops_a_candidate_that_restocks_nothing(self):
        '''n1 == 0 leaves L1 exactly as it was:  a solver leaf has nothing new
           to start from, so the attempt is a certain waste of a full solve.'''
        fs = ' onevar min_new FAIL'

        ranked = rank_by_restock(self.synthetic(('th_4', 0, 10, 0, 4),
                                                ('th_2', 1,  9, 5, 2)))
        self.assertEqual([c['symbol'] for c in ranked], ['th_2'], fs)

        self.assertEqual(rank_by_restock(self.synthetic(('th_4', 0, 10, 0, 4))),
                         [], fs + ' (a branch with nothing to try must close)')

        #  and the cap is honoured
        self.assertEqual(len(rank_by_restock(self.synthetic(
            ('th_1', 5, 1, 1, 1), ('th_2', 4, 1, 1, 2), ('th_3', 3, 1, 1, 3)),
            limit=2)), 2, fs + ' (limit ignored)')

        #  a redundant arm with no 1-unknown equation for any candidate
        #  (Panda7):  ranked by 3-unknown equations, but only when asked
        c = self.synthetic(('th_4', 0, 0, 0, 4), ('th_7', 0, 0, 0, 7),
                           ('th_5', 0, 0, 0, 5))
        for d, n3 in zip(c, (8, 10, 0)):
            d['n3'] = n3
        self.assertEqual(rank_by_restock(c), [], fs + ' (square arm unchanged)')
        self.assertEqual([d['symbol'] for d in rank_by_restock(c, by_three=True)],
                         ['th_7', 'th_4'], fs + ' (by_three)')

        #  RailPanda8's case:  the most 3-unknown equations come from a set
        #  that breaks the arm's only Pieper triple;  a set that keeps it,
        #  with the free joints at the ends of the chain, goes first.
        c = self.synthetic(('th_3,th_6', 0, 0, 0, 3), ('d_1,th_8', 0, 0, 0, 1),
                           ('th_5,th_6', 0, 0, 0, 5), ('th_7,th_8', 0, 0, 0, 7))
        for d, n3, tri, ends in zip(c, (21, 11, 18, 18), (False, True, True, True),
                                    (False, True, False, True)):
            d.update(n3=n3, triple=tri, ends=ends)
        self.assertEqual([d['symbol'] for d in rank_by_restock(c, by_three=True)],
                         ['th_7,th_8', 'd_1,th_8', 'th_5,th_6', 'th_3,th_6'],
                         fs + ' (Pieper triple, then chain ends, then n3)')

        #  A 7-joint arm with prismatic joint 3:  th_2 free gives a 1-unknown equation, but only d_3
        #  free leaves a Pieper triple (axes 1, 2, 4 parallel), so d_3 goes
        #  first, and is kept although it gives no 1-unknown equation
        c = self.synthetic(('th_2', 1, 6, 5, 2), ('th_4', 0, 4, 0, 4),
                           ('d_3', 0, 3, 0, 3))
        for d, tri in zip(c, (False, False, True)):
            d['triple'] = tri
        self.assertEqual([d['symbol'] for d in rank_by_restock(c, by_three=True)],
                         ['d_3', 'th_2'], fs + ' (a set keeping a triple goes first)')
        self.assertEqual([d['symbol'] for d in rank_by_restock(c)], ['th_2'],
                         fs + ' (square arm: triple not consulted)')

    def test_ovC_rank_leaf_measures_a_real_robot(self):
        '''End to end on Wrist:  every unknown measured, best first, and the
           blackboard Robot left exactly as it was found.'''
        fs = ' onevar rank leaf FAIL'

        bb = self.loaded_bb()
        R = bb.get('Robot')
        before = (len(R.l1), len(R.l2), len(R.l3p))

        node = onevar_rank()
        node.max_candidates = 9
        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)

        ranked = bb.get('onevar_candidates')
        #  Measured on the 21-split FK pickle (2026-10-09).  C and A tie on
        #  L1, so the L2 count decides;  on the old 8 splits it was B 14, A 12,
        #  C 8, and the order was B, A, C.
        self.assertEqual([c['symbol'] for c in ranked], ['B', 'C', 'A'],
                         fs + ' (measured restock L1/L2: B 20/28, C 18/30, A 18/28)')
        self.assertEqual(bb.get('onevar_cursor'), 0, fs + ' (cursor not reset)')
        for c in ranked:
            self.assertEqual(c['robot'], self.ROBOT, fs)

        self.assertIs(bb.get('Robot'), R, fs + ' (the leaf swapped the Robot)')
        self.assertEqual((len(R.l1), len(R.l2), len(R.l3p)), before,
                         fs + ' (ranking rescanned the LIVE Robot, so its'
                         ' equation lists now describe one candidate)')

    def test_ovD_install_known_removes_one_unknown(self):
        '''The installed problem is the true arm minus one unknown.'''
        fs = ' onevar install FAIL'

        bb = self.loaded_bb()
        R_before = bb.get('Robot')
        n_before = len(bb.get('unknowns'))

        self.assertEqual(self.tick(onevar_rank(), bb), b3.SUCCESS, fs)
        self.assertEqual(self.tick(install_known(), bb), b3.SUCCESS, fs)

        unks = bb.get('unknowns')
        self.assertEqual(len(unks), n_before - 1, fs)
        self.assertNotIn('B', [str(u.symbol) for u in unks],
                         fs + ' (the assumed-known variable is still unknown)')

        src = bb.get('onevar_source')
        self.assertEqual(src['known'], 'B', fs)
        self.assertEqual((src['robot'], src['attempt'], src['of']),
                         (self.ROBOT, 1, 3), fs)

        #  same arm, reloaded:  a DIFFERENT object (a solve mutates it) over the
        #  SAME DH table (nothing about the robot is approximated here)
        R = bb.get('Robot')
        self.assertIsNot(R, R_before, fs + ' (installed the live Robot)')
        self.assertEqual(R.name, self.ROBOT, fs + ' (the arm was renamed)')
        self.assertEqual(R.Mech.DH, R_before.Mech.DH,
                         fs + ' (the DH table changed -- this branch must not'
                         ' modify the robot)')
        self.assertTrue(bb.get('eqns_1u'), fs + ' (no 1-unknown equations)')

    def test_ovE_install_known_walks_the_list_then_fails(self):
        '''One candidate per tick, in rank order, then FAILURE -- which is what
           ends the retry loop.'''
        fs = ' onevar cursor FAIL'

        bb = self.loaded_bb()
        self.assertEqual(self.tick(onevar_rank(), bb), b3.SUCCESS, fs)

        node = install_known()
        got = []
        for _ in range(3):
            self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)
            got.append(bb.get('onevar_source')['known'])
        self.assertEqual(got, ['B', 'C', 'A'], fs + ' (not in rank order)')

        self.assertEqual(self.tick(node, bb), b3.FAILURE,
                         fs + ' (an exhausted list must close the branch)')

        #  with nothing ranked at all it fails on the first tick
        self.assertEqual(self.tick(install_known(), b3.Blackboard()), b3.FAILURE,
                         fs + ' (no candidates)')

    def test_ovF_each_attempt_starts_from_fresh_unknowns(self):
        '''A failed attempt leaves `solved` flags and solution lists on the
           unknowns and a solve counter on the Robot.  Reusing either would make
           the second attempt start mid-solve, so each one reloads.'''
        fs = ' onevar fresh state FAIL'

        bb = self.loaded_bb()
        self.assertEqual(self.tick(onevar_rank(), bb), b3.SUCCESS, fs)

        node = install_known()
        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)

        #  dirty the first attempt's state, the way a partial solve would
        u = bb.get('unknowns')[0]
        u.solved = True
        u.solutions = ['junk']
        bb.get('Robot').solveN = 7

        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)
        for u in bb.get('unknowns'):
            self.assertFalse(u.solved, fs + ' (carried a solved flag over)')
            self.assertEqual(u.solutions, [], fs + ' (carried solutions over)')
        self.assertEqual(bb.get('Robot').solveN, 0,
                         fs + ' (carried the solve counter over)')


    #  The redundant arm's version (free=True), on Planar4R:  n = 4, rank 3,
    #  one free joint.  Its FK is computed once (about 50 s) and cached.
    def planar4r_bb(self):
        from ikbtleaves.redundancy import subspace_rank
        bb = self.loaded_bb('Planar4R')
        self.assertEqual(self.tick(subspace_rank(), bb), b3.SUCCESS)
        return bb

    def test_ovG_free_rank_uses_the_admissible_sets(self):
        '''The candidates are the rank gate's admissible sets of kr joints,
           never a sum-of-angles variable;  a set of two is ranked as one
           candidate.'''
        fs = ' free-joint ranking FAIL'
        bb = self.planar4r_bb()
        node = onevar_rank()
        node.free = True
        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)
        cands = bb.get('onevar_candidates')
        admissible = {tuple(a) for a in bb.get('subspace')['admissible']}
        self.assertEqual(len(cands), 3, fs + ' (capped at max_candidates)')
        for c in cands:
            self.assertIn(tuple(c['symbols']), admissible, fs)
        self.assertEqual(cands[0]['symbols'], ['th_4'], fs + ' (best restock)')
        #  a set of two free joints (as Planar5R would have):  removed together
        sub = dict(bb.get('subspace'))
        sub['admissible'] = [('th_1', 'th_2'), ('th_3', 'th_4')]
        bb.set('subspace', sub)
        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)
        self.assertEqual([c['symbols'] for c in bb.get('onevar_candidates')
                          if c['symbols'] == ['th_1', 'th_2']], [['th_1', 'th_2']], fs)

    def test_ovH_install_free_joints(self):
        '''install_known(free=True) removes the whole set and records
           redundant_source, NOT onevar_source:  nothing that writes the 1-D
           root search may mistake a redundant solve for one.'''
        fs = ' install free joints FAIL'
        bb = self.planar4r_bb()
        bb.set('onevar_candidates', [{'robot': 'Planar4R', 'symbol': 'th_1,th_2',
                                      'symbols': ['th_1', 'th_2'], 'n1': 1,
                                      'n2': 0, 'n3p': 0, 'ops': 0, 'index': 1}])
        bb.set('onevar_cursor', 0)
        node = install_known()
        node.free = True
        self.assertEqual(self.tick(node, bb), b3.SUCCESS, fs)
        left = {str(u.symbol) for u in bb.get('unknowns')}
        self.assertFalse({'th_1', 'th_2'} & left, fs)
        self.assertTrue({'th_3', 'th_4'} <= left, fs)
        self.assertEqual(bb.get('redundant_source')['free'], ['th_1', 'th_2'], fs)
        self.assertIsNone(bb.get('onevar_source'), fs)


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver028)
    unittest.TextTestRunner(verbosity=2).run(suite)


##   Self Tests
if __name__ == "__main__":
    run_test()
