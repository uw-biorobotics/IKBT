#!/usr/bin/python
#
#   redundancy.py --  the leaves at the top of the tree that look at the arm
#                     before anything is solved
#
#       subspace_rank    n, m, kr from the DH table alone, and the banner
#       load_kinematics  the symbolic FK (kinematics_pickle), in the tree
#       is_square        Condition:  kr == 0 (n = m), today's three branches
#       is_redundant     Condition:  kr > 0
#       numeric_only     the fallback for a redundant arm:  a stub that says
#                        why nothing is written, until the redundant solver
#
#   IKdocs/redundancy_design.md §3.2-3.4.  THE GATE GOES FIRST so the banner
#   comes before the minutes of FK, which is when a user who typed a wrong
#   DH table wants to hear about it, and it reads any number of DH rows.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import time
import unittest

import b3 as b3          # behavior trees

import ikbtbasics.subspace as subspace


class subspace_rank(b3.Action):
    '''The generic rank of the arm's Jacobian, from the DH table alone.

           SUCCESS  `subspace` is on the blackboard:  n, m, kr, joints,
                    admissible free-joint sets, cause, banner
           FAILURE  the DH table could not be read as an arm

       The robot comes from the blackboard's `Robot` when a caller brought
       one (run_solver(R, unknowns, ...)), else from `robot_name`.  An
       invalid model file raises RobotModelError, as robot_params() does,
       for the caller to print.  The banner is printed here;  the report
       repeats the rank in its introduction.'''

    def __init__(self):
        super(subspace_rank, self).__init__()
        self.Name = 'Subspace Rank'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')
        if R is not None:
            name = R.name
            dh, vv, pvals = R.Mech.DH, R.Mech.vv, R.Mech.pvals
            joints = [u.symbol for u in bb.get('unknowns')]
        else:
            from ikbtfunctions.ik_robots import robot_params
            name = bb.get('robot_name')
            dh, vv, params, pvals, joints = robot_params(name)

        t0 = time.time()
        try:
            sub = subspace.generic_rank(dh, vv, pvals, joints)
        except Exception as e:
            print(f'{self.Name}:  cannot read the DH table of {name} as an '
                  f'arm:  {type(e).__name__}: {e}')
            return b3.FAILURE
        sub['cause'] = subspace.likely_cause(sub)
        sub['banner'] = subspace.banner(name, sub)
        sub['name'] = name
        del sub['Js']                 # float samples, needed only for cause

        bb.set('subspace', sub)
        print(f'{self.Name}:  {name} has n = {sub["n"]} joints, generic rank '
              f'm = {sub["m"]}, kr = {sub["kr"]}  ({time.time() - t0:.2f} s)')
        if sub['banner']:
            print('')
            for line in sub['banner']:
                print('  ' + line)
            print('')
        if sub['defaulted']:
            print(f'{self.Name}:  no value for {", ".join(sub["defaulted"])}; '
                  'a random one was used for the rank')
        if subspace.alpha_not_nice(dh):
            print(f'\n\n{self.Name}:  {name} has one or more alpha DH parameters '
                  'which are NOT a multiple of pi/2.\n'
                  '                Expect significantly slower solution time '
                  '(up to hours).\n\n')
        return b3.SUCCESS


class load_kinematics(b3.Action):
    '''The symbolic FK, equations and unknowns, onto the blackboard:
       ik_driver.load_robot() and init_blackboard(), as a leaf.

           SUCCESS  Robot, unknowns and eqns_1u/2u/3pu are on the blackboard
                    -- or a caller brought its own Robot, which is kept;
                    or the arm is redundant, which nothing loads (below)
           FAILURE  the kinematics cannot be built (more than 6 DH rows),
                    with `no_progress` set

       A redundant arm with more than 6 joints is not loaded:  the
       kinematics are built for at most 6 DH rows until roadmap S6, so it
       goes straight to numeric_only and its message.'''

    def __init__(self):
        super(load_kinematics, self).__init__()
        self.Name = 'Load Kinematics'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        if bb.get('Robot') is not None:
            return b3.SUCCESS
        sub = bb.get('subspace')
        if sub is not None and sub['kr'] > 0 and sub['n'] > 6:
            print(f'{self.Name}:  {sub["name"]} has {sub["n"]} joints;  '
                  'kinematics for more than 6 are not built yet (roadmap S6)')
            return b3.SUCCESS
        from ikbtfunctions.ik_driver import load_robot, init_blackboard
        from ikbtfunctions.ik_robots import RobotModelError
        name = bb.get('robot_name')
        try:
            M, R, unknowns = load_robot(name)
        except RobotModelError as e:
            print(f'{self.Name}:  {e}')
            bb.set('no_progress', True)
            return b3.FAILURE
        init_blackboard(R, unknowns, bb)
        return b3.SUCCESS


class is_square(b3.Condition):
    '''SUCCESS when the arm has as many joints as its Jacobian has rank
       (kr == 0), so the symbolic, one-variable and hybrid branches apply.
       Also SUCCESS with no `subspace` on the blackboard, a tree with no gate.'''

    def __init__(self, tag=''):
        super(is_square, self).__init__()
        self.Name = 'Is Square' + tag
        self.BHdebug = False

    def tick(self, tick):
        sub = tick.blackboard.get('subspace')
        return b3.SUCCESS if sub is None or sub['kr'] == 0 else b3.FAILURE


class is_redundant(b3.Condition):
    '''SUCCESS when the arm has more joints than its Jacobian has rank.'''

    def __init__(self):
        super(is_redundant, self).__init__()
        self.Name = 'Is Redundant'
        self.BHdebug = False

    def tick(self, tick):
        sub = tick.blackboard.get('subspace')
        return b3.SUCCESS if sub is not None and sub['kr'] > 0 else b3.FAILURE


class numeric_only(b3.Action):
    '''The last resort for a redundant arm:  FK, Jacobian, the null space and
       a damped-least-squares solve, with no closed form
       (redundancy_design.md §3.4).

       NOT BUILT YET:  says so, sets `no_progress` so the caller reports no
       solution, and FAILs.  Nothing is written.'''

    def __init__(self):
        super(numeric_only, self).__init__()
        self.Name = 'Numeric Only'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        sub = bb.get('subspace') or {}
        print(f'\n{self.Name}:  IKBT cannot solve a redundant arm yet '
              f'({sub.get("name", "this arm")}:  {sub.get("n")} joints, '
              f'rank {sub.get("m")}).\n'
              '              The redundant solver is planned for IKBT 4.0 '
              '(IKdocs/IKBT4_status_and_roadmap.md).\n'
              '              Nothing is written.\n')
        bb.set('no_progress', True)
        return b3.FAILURE


#####################################################################
#
#   Test code
#

class TestSolver038(unittest.TestCase):
    '''The rank gate and the leaves around it.'''

    def runTest(self):
        self.test_rgA_gate_on_a_name()
        self.test_rgB_gate_on_a_callers_robot()
        self.test_rgC_conditions()
        self.test_rgD_redundant_arm_stops_before_the_fk()
        self.test_rgE_load_kinematics()
        self.test_rgF_planar4r_solves_with_a_free_joint()

    def tick(self, node, bb):
        t = b3.BehaviorTree()
        t.root = node
        return t.tick('testing the rank gate', bb)

    def test_rgA_gate_on_a_name(self):
        bb = b3.Blackboard()
        bb.set('robot_name', 'Planar4R')
        self.assertEqual(self.tick(subspace_rank(), bb), b3.SUCCESS)
        sub = bb.get('subspace')
        self.assertEqual((sub['n'], sub['m'], sub['kr']), (4, 3, 1))
        self.assertIn('KINEMATICALLY REDUNDANT', sub['banner'][1])
        self.assertIn('parallel', sub['cause'])
        bb = b3.Blackboard()
        bb.set('robot_name', 'Puma')
        self.tick(subspace_rank(), bb)
        self.assertEqual(bb.get('subspace')['banner'], [])

    def test_rgB_gate_on_a_callers_robot(self):
        '''A caller that brings its own Robot gets the gate from R.Mech.'''
        from ikbtfunctions.ik_driver import load_robot, init_blackboard
        M, R, unks = load_robot('Wrist')
        bb = init_blackboard(R, unks)
        self.assertEqual(self.tick(subspace_rank(), bb), b3.SUCCESS)
        sub = bb.get('subspace')
        self.assertEqual((sub['n'], sub['m'], sub['kr']), (3, 3, 0))
        self.assertEqual(sub['banner'][0][:5], 'Wrist')     # m < 6:  one line

    def test_rgC_conditions(self):
        bb = b3.Blackboard()
        self.assertEqual(self.tick(is_square(), bb), b3.SUCCESS)   # no gate
        self.assertEqual(self.tick(is_redundant(), bb), b3.FAILURE)
        bb.set('subspace', {'kr': 2})
        self.assertEqual(self.tick(is_square(), bb), b3.FAILURE)
        self.assertEqual(self.tick(is_redundant(), bb), b3.SUCCESS)
        bb.set('subspace', {'kr': 0})
        self.assertEqual(self.tick(is_square(), bb), b3.SUCCESS)
        self.assertEqual(self.tick(is_redundant(), bb), b3.FAILURE)

    def test_rgD_redundant_arm_stops_before_the_fk(self):
        '''The whole default tree on each redundant test arm with more than
           6 joints:  the gate, no FK, numeric_only, no solution -- in
           seconds, where RR7 used to crash in the kinematics.  (The planar
           arms, n <= 6, go on to the free-joint branch:  test_rgF.)'''
        import os
        from ikbtfunctions.ik_driver import run_solver, solved_anything
        from ikbtfunctions.bt_assembly import build_default_bt
        from ikbtfunctions.ik_robots import REDUNDANT_ROBOTS
        for name in [r for r in REDUNDANT_ROBOTS if r not in ('Planar4R', 'Planar5R')]:
            pickle = f'fk_eqns/{name}_pickle.p'
            had = os.path.isfile(pickle)
            t0 = time.time()
            R, unks, bb = run_solver(name, None, build_default_bt(quiet=True))
            self.assertIsNone(R, name)
            self.assertFalse(solved_anything(bb), name)
            self.assertGreater(bb.get('subspace')['kr'], 0, name)
            self.assertLess(time.time() - t0, 10, name)
            self.assertEqual(os.path.isfile(pickle), had, name)

    def test_rgE_load_kinematics(self):
        bb = b3.Blackboard()
        bb.set('robot_name', 'Wrist')
        self.assertEqual(self.tick(load_kinematics(), bb), b3.SUCCESS)
        R = bb.get('Robot')
        self.assertEqual(R.name, 'Wrist')
        self.assertTrue(bb.get('eqns_1u') is not None)
        #  a Robot already there is kept
        self.assertEqual(self.tick(load_kinematics(), bb), b3.SUCCESS)
        self.assertIs(bb.get('Robot'), R)


    def test_rgF_planar4r_solves_with_a_free_joint(self):
        '''The whole default tree on Planar4R (n = 4, m = 3):  the redundant
           branch declares one joint free and the symbolic solver finds every
           other unknown in terms of it.  No one-variable solve, and nothing
           written (codegen is off).  About 30 s with Planar4R's FK cached.'''
        from ikbtfunctions.ik_driver import run_solver, solved_anything
        from ikbtfunctions.bt_assembly import build_default_bt
        R, unks, bb = run_solver('Planar4R', None, build_default_bt(quiet=True))
        self.assertTrue(solved_anything(bb))
        src = bb.get('redundant_source')
        self.assertEqual(len(src['free']), 1)
        self.assertIsNone(bb.get('onevar_source'))
        names = {str(u.symbol) for u in unks}
        self.assertFalse(set(src['free']) & names)       # free:  not an unknown
        self.assertTrue(all(u.solved for u in unks))
        self.assertTrue({'th_1', 'th_2', 'th_3', 'th_4'} - set(src['free']) <= names)


def run_test():
    print('\n\n==========  Test the rank gate  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver038)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
