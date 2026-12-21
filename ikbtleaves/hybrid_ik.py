#!/usr/bin/python
#
#   hybrid_ik.py --  the hybrid symbolic-numeric branch
#
#   When IKBT cannot solve a robot in closed form:  simplify its DH parameters
#   until it can, solve the SIMPLIFIED robot symbolically, and correct the
#   result numerically using the symbolic Jacobian.  11 of the 32 robots in
#   ROBOT_LIST have no Pieper triple of any kind, and where that is what blocks
#   the solve a single DH parameter is usually responsible -- KinovaLite with
#   d_5 -> 0 goes from 0 of 7 variables solved to all 7.
#
#   The pieces, in the order the branch ticks them:
#
#       pieper_geom_report  does this robot have a Pieper triple?  REPORTING
#                         ONLY -- always SUCCESS;  the branch does not depend
#                         on the answer.  See its docstring.
#       simplified_arm    which single DH parameter costs the least task-space
#                         displacement to zero or snap?  THIS leaf decides
#                         whether the branch proceeds.
#       install_simplified build the derived robot and swap it in
#       (the symbolic solver again, over its own leaf set)
#       then report_gen -- ikbtfunctions/output_hybrid_python.py -- emits the
#       closed form for the derived arm and the damped-least-squares correction
#       against the true one.  Every artifact is named for the arm it describes;
#       emitting the derived arm's closed form as though it were the real robot
#       is the one thing this method must never do.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import sympy as sp
import b3 as b3          # behavior trees

import ikbtbasics.dh_analysis as da
import ikbtbasics.kin_cl as kc
from ikbtbasics.ik_classes  import kinematics_pickle
from ikbtfunctions.ik_robots import robot_params


class pieper_geom_report(b3.Action):
    """Analyse the arm's joint-axis geometry and publish it.  ALWAYS SUCCESS.

       PIEPER'S CONDITION:  three consecutive joint axes that either intersect
       at a point or are parallel are SUFFICIENT for a closed-form solution --
       not necessary.  This leaf finds every such triple by pure DH-table
       arithmetic:  no FK, no pickle, milliseconds.  It DECIDES NOTHING, which
       is why it always SUCCEEDs:  having a triple does not mean IKBT can solve
       the arm, and having none does not mean it cannot, so the hybrid branch
       is gated by simplified_arm finding a usable candidate, never by this.

       Publishes:

           pieper_triples   the triples of consecutive joint axes that
                            intersect or are parallel;  [] when the arm has
                            none, and None when the DH table could not be read.
                            "No triple" is an ANSWER and "could not read the
                            table" is not -- None is what separates them, and
                            it is the only reason this value is not just a list.
           pieper_latex     the report's geometry statement, for the TRUE robot
   """


    def __init__(self):
        super(pieper_geom_report, self).__init__()
        self.Name = 'Pieper Geometry Report'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')

        #  None means "not analysed".  Overwritten the moment the analysis
        #  succeeds -- including with [], which is a real answer.
        bb.set('pieper_triples', None)

        try:
            M = R.Mech
            #  M.ndof, never a count of the unknown list:  the one-variable
            #  branch removes an entry from that list, which would drop a
            #  6-joint arm to 5 and hide the triple at axes (4,5,6).
            triples = da.pieper_triples(M.DH, M.pvals, M.ndof)
            bb.set('pieper_triples', triples)

            #  Snapshot the report section for the TRUE robot, before anything
            #  downstream swaps the Robot for a derived one.
            bb.set('pieper_latex',
                   da.pieper_latex(M.DH, M.pvals, M.ndof, getattr(R, 'name', None)))

            if self.BHdebug:
                print('\n', self.Name, ':', getattr(R, 'name', '?'), '->',
                      [(t['axes'], t['kind']) for t in triples] or 'no triples')

        except Exception as e:
            #  Reported, never raised, and STILL SUCCESS:  this leaf reports, it
            #  does not decide.  pieper_triples is left None, which is what
            #  stops simplified_arm deriving a robot from a table nobody read.
            print(self.Name, ': could not analyse the DH table --',
                  '%s: %s' % (type(e).__name__, e))

        #  Unconditional.  Having a triple does not mean IKBT can solve the arm,
        #  so nothing here is grounds for refusing the hybrid branch.
        return b3.SUCCESS


def middle_intersect(c, ndof):
    '''True for a candidate whose triple meets at a point and includes
       neither the first axis nor the last:  see simplified_arm.'''
    axes = tuple(c['axes'])
    return c['kind'] == 'intersect' and axes[0] != 1 and axes[-1] != ndof


class simplified_arm(b3.Action):
    """Rank the DH changes that would give this arm a Pieper triple, cheapest
       first, and put the ranked list on the blackboard.

           SUCCESS  at least one usable candidate.  Blackboard carries
                    `simplification_candidates` (ranked, cheapest first) and
                    `simplification_choice` (the winner), each candidate holding
                    its edits, their numeric magnitudes, the derived DH table and
                    its measured task-space cost.
           FAILURE  no usable candidate, or the Pieper analysis was unreliable.

       THIS LEAF IS THE HYBRID BRANCH'S GATE (BH, 2026-08-31).
       pieper_geom_report ahead of it reports and never FAILs,

       Ranking is by task-space displacement (see dh_analysis.rank_candidates),
       which is what puts zeroing a length and snapping an angle in comparable
       units, with one exception:  a triple of axes meeting at a point in the
       MIDDLE of the chain goes after every other candidate.  Pieper's analysis
       leaves a degree-4 equation for such an arm, and IKBT has no quartic
       solver, so its simplified arm does not solve;  a triple at either end
       (axes 1, 2, 3 or the last three) does.  `seed` is fixed so the choice is
       reproducible for testing.

       The winner must also be CLOSE to the true arm:  its largest end-effector
       position error over the sampled joint-poses (the same joint values fed
       to both arms) must be at most max_seed_error * L_reach.  Phase I's
       answers are seeds for damped least squares on the true arm, and from
       seeds much further off it stalls in the wrong place.  Raven-II's
       simplification is 0.05 L_reach and KinovaLite's 0.164 (the limit,
       0.175, admits both);  on the generated test arms with tapered lengths,
       0.055 and up."""

    def __init__(self):
        super(simplified_arm, self).__init__()
        self.Name = 'Simplified Arm'
        self.BHdebug = False

        #  Sampling for the displacement metric.  200 samples over ~28
        #  candidates is a couple of seconds -- affordable, because this leaf
        #  ticks at most once per solve and only for an arm that already failed.
        self.n_samples = 200
        self.seed = 0
        self.w_rot = None          # None -> dh_analysis uses L_reach
        self.max_seed_error = 0.175  # x L_reach:  the largest position error allowed

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')

        bb.set('simplification_candidates', [])
        bb.set('simplification_choice', None)

        #  `is None`, never a bare truth test:  an empty list tests as False
        #  and is a perfectly good answer ("this arm has no triple").
        if bb.get('pieper_triples') is None:
            print(self.Name, ': the Pieper analysis did not run, so "no triple"'
                  ' is not established -- refusing to simplify.')
            return b3.FAILURE

        try:
            M = R.Mech
            ranked = da.rank_candidates(M.DH, M.pvals, M.vv, M.ndof,
                                        n=self.n_samples, seed=self.seed,
                                        w_rot=self.w_rot)
        except Exception as e:
            print(self.Name, ': could not rank simplifications --',
                  '%s: %s' % (type(e).__name__, e))
            return b3.FAILURE

        #  Blocked routes (a prismatic joint variable in the way) and
        #  entries that would change nothing are kept by rank_candidates for
        #  reporting;  they are not something we can act on.
        usable = [c for c in ranked if c.get('dh_simp') is not None and c['edits']]
        usable.sort(key=lambda c: middle_intersect(c, M.ndof))   # stable:  cost order kept
        bb.set('simplification_candidates', usable)

        if not usable:
            print(self.Name, ':', getattr(R, 'name', '?'),
                  '-- no DH change would produce a Pieper triple.')
            return b3.FAILURE

        choice = usable[0]
        print('\n', self.Name, ':', getattr(R, 'name', '?'), '-- best of',
              len(usable), 'candidates is', da.describe_edits(choice),
              '(axes %s, cost %.3f)' % (choice['axes'], choice['cost']))

        L = da.L_reach(M.DH, M.pvals)
        worst = choice['metric']['max_dp']
        if worst > self.max_seed_error * L:
            print(f'{self.Name} : its end-effector is up to {worst / L:.3f} L_reach '
                  f'from the true arm\'s (limit {self.max_seed_error} L_reach, '
                  f'L_reach = {L:.3f}):  too far for seeds -- no hybrid solution.')
            return b3.FAILURE
        bb.set('simplification_choice', choice)

        if self.BHdebug:
            print('   %-9s %-13s %-30s %10s' % ('axes', 'route', 'edits', 'cost'))
            for c in usable[:8]:
                print('   %-9s %-13s %-30s %10.3f'
                      % (str(c['axes']), c['route'],
                         da.describe_edits(c)[:30], c['cost']))

        return b3.SUCCESS


class scaled_arm(b3.Action):
    """FOR TESTING THE HYBRID METHOD ONLY:  stand in for simplified_arm with a
       derived arm whose every constant, nonzero link length -- a_{i-1}, and
       d_i on a revolute joint -- is scaled by (1 + delta).

       An arm that solves symbolically still solves after this:  scaling a
       length leaves every zero a zero, so every intersection and parallelism
       of the joint axes, and with them any Pieper triple, survives.  So the
       hybrid branch runs end to end on a robot whose EXACT answer is known --
       bt_assembly.build_hybrid_test_bt(), scripts/hybrid_test.py.

           SUCCESS  simplification_choice is set (route 'scaled')
           FAILURE  no Robot, or nothing to scale"""

    def __init__(self, delta=0.05):
        super(scaled_arm, self).__init__()
        self.Name = 'Scaled Arm (hybrid test)'
        self.BHdebug = False
        self.delta = delta

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')
        bb.set('simplification_candidates', [])
        bb.set('simplification_choice', None)
        if R is None or getattr(R, 'Mech', None) is None:
            print(self.Name, ': no Robot on the blackboard.')
            return b3.FAILURE

        M = R.Mech
        k = sp.nsimplify(1 + self.delta)          # exact:  21/20, not 1.05
        dh = sp.Matrix(M.DH)
        edits = []
        for i in range(M.ndof):
            cols = [1] if M.vv[i] == 0 else [1, 2]   # prismatic: d_i is the joint
            for c in cols:
                v = dh[i, c]
                if v != 0:
                    dh[i, c] = k*v
                    edits.append({'symbol': v, 'from': v, 'to': dh[i, c],
                                  'delta': float(self.delta), 'kind': 'scale'})
        if not edits:
            print(self.Name, ': no nonzero link length to scale.')
            return b3.FAILURE

        pct = int(round(100*(1 + self.delta)))
        choice = {'dh_simp': dh, 'edits': edits, 'axes': None, 'kind': 'scaled',
                  'route': 'scaled', 'cost': None, 'suffix': 'len%d' % pct}
        bb.set('simplification_candidates', [choice])
        bb.set('simplification_choice', choice)
        print('\n', self.Name, ':', getattr(R, 'name', '?'), '-- every link'
              ' length x %s (%d edits)' % (k, len(edits)))
        return b3.SUCCESS


class install_simplified(b3.Action):
    """Build the derived robot from simplification_choice and install it on the
       blackboard, so the solver that follows solves the SIMPLIFIED arm.

           SUCCESS  blackboard now carries the derived Robot, a fresh unknown
                    list, freshly scanned equation lists, and `hybrid_source`
                    describing what was changed
           FAILURE  no choice on the blackboard, or the derived FK could not be
                    built

       TBD: rename "hybrid_source"  ?? to hybrid_simplified_arm ?? or hybrid_report??  unclear

       `hybrid_source` is left on the blackboard for report_gen and for
       scripts/robot_tests.py:  a solve of a derived arm must not be recorded,
       or reported, as though it solved the real one."""

    def __init__(self):
        super(install_simplified, self).__init__()
        self.Name = 'Install Simplified Arm'
        self.BHdebug = False

    def suffix(self, choice):
        """A pickle-name suffix naming what changed:  'd_5_0', 'al_4_snap'.
           A choice may name itself instead (scaled_arm:  'len105')."""
        if choice.get('suffix'):
            return choice['suffix']
        bits = []
        for e in choice['edits']:
            nm = str(e['symbol'])
            bits.append(nm + ('_0' if e['kind'] == 'zero' else '_snap'))
        return '_'.join(bits) or 'simplified'

    def tick(self, tick):
        bb = tick.blackboard
        choice = bb.get('simplification_choice')
        R_true = bb.get('Robot')

        if not choice or choice.get('dh_simp') is None:
            print(self.Name, ': no simplification chosen -- nothing to install.')
            return b3.FAILURE

        print('\n\n        HYBRID Solution Started:  now solving simplified arm\n\n')

        true_name = getattr(R_true, 'name', None)
        if not true_name:
            print(self.Name, ': the blackboard Robot has no name;  cannot derive'
                  ' a pickle name from it.')
            return b3.FAILURE

        dname = '%s_%s' % (true_name, self.suffix(choice))

        try:
            #  Fresh unknown objects -- see the class docstring.  robot_params()
            #  numbers them via number_unknowns() on the way out.
            dh, vv, params, pvals, unks = robot_params(true_name)
            dh = choice['dh_simp']

            M2, R2, unks = kinematics_pickle(dname, dh, params, pvals, vv, unks)
            R2.name = dname
            R2.params = params

            L1, L2, L3p = R2.scan_for_equations(unks)
        except Exception as e:
            print(self.Name, ': could not build the derived robot --',
                  '%s: %s' % (type(e).__name__, e))
            return b3.FAILURE

        bb.set('Robot', R2)
        bb.set('unknowns', unks)
        #  The one-variable branch ran before this one and failed;  its last
        #  attempt's record (which joint it assumed known) would otherwise make
        #  report_gen write a one-variable search for the simplified arm.
        bb.set('onevar_source', None)
        bb.set('eqns_1u', L1)
        bb.set('eqns_2u', L2)
        bb.set('eqns_3pu', L3p)

        #  What the report needs in order to say which arm the equations
        #  describe.
        bb.set('hybrid_source', {
            'true_robot': true_name,
            'derived_robot': dname,
            'axes': choice['axes'],
            'kind': choice['kind'],
            'route': choice['route'],
            'edits': [{'symbol': str(e['symbol']),
                       'from': str(e['from']),
                       'to': str(e['to']),
                       'delta': e['delta']} for e in choice['edits']],
            'cost': choice.get('cost'),
        })

        print('\n', self.Name, ': solving', dname, 'instead --',
              da.describe_edits(choice))

        if self.BHdebug:
            print('   eqns 1u/2u/3pu = %d/%d/%d   unknowns = %d'
                  % (len(L1), len(L2), len(L3p), len(unks)))

        return b3.SUCCESS


#####################################################################
#
#   Test code
#

import unittest


class TestSolver018(unittest.TestCase):
    '''The hybrid branch:  geometry reporting, and the gate that admits it.'''

    def setUp(self):
        print('\n\n===============  Test hybrid branch  =====================')
        return

    def runTest(self):
        self.test_hybC_pieper_geom_report_succeeds_when_it_cannot_tell()
        self.test_hybD_pieper_geom_report_names_the_wrist()
        self.test_hybE_dof_count_ignores_the_unknown_list_entirely()
        self.test_hybF_pieper_geom_report_with_no_triple()
        self.test_hybG_simplified_arm_refuses_when_pieper_unreliable()
        self.test_hybH_simplified_arm_ranks_cheapest_first()
        self.test_hybI_simplified_arm_fails_with_nothing_to_simplify()
        self.test_hybJ_every_triple_qualifies_closes_the_branch()
        self.test_hybK_end_triples_before_middle_ones()
        self.test_hybL_too_far_from_the_true_arm_fails()

    #  ------------------------------------------------  pieper_geom_report

    #  REAL mechanisms, not stand-ins:  mechanism.__init__ does no FK, so one
    #  costs no more than a fake would, and it carries .ndof, which is what
    #  the leaves read.  Still needs no FK pickle.
    @staticmethod
    def mech(dh, pvals, vv=None):
        M = kc.mechanism(dh, [], vv or [1]*6)     # all rotary unless told
        M.pvals = pvals
        return M

    class robot(object):
        def __init__(self, dh, pvals, name='Fake', vv=None):
            self.Mech = TestSolver018.mech(dh, pvals, vv)
            self.name = name

    class unk(object):
        def __init__(self, n): self.n = n

    def puma_like(self):
        """A 6R table with a spherical wrist at axes (4,5,6):  a_4 = a_5 = 0 and
           d_5 = 0, with non-zero offsets everywhere else so nothing else
           qualifies."""
        import sympy as sp
        rows = [[0,         sp.Integer(0), sp.Integer(0),  sp.Symbol('th_1')],
                [sp.pi/2,   sp.Integer(3), sp.Integer(4),  sp.Symbol('th_2')],
                [0,         sp.Integer(3), sp.Integer(4),  sp.Symbol('th_3')],
                [sp.pi/2,   sp.Integer(3), sp.Integer(4),  sp.Symbol('th_4')],
                [-sp.pi/2,  sp.Integer(0), sp.Integer(0),  sp.Symbol('th_5')],
                [sp.pi/2,   sp.Integer(0), sp.Integer(0),  sp.Symbol('th_6')]]
        return sp.Matrix(rows)

    def tick_pieper(self, bb):
        node = pieper_geom_report()
        t = b3.BehaviorTree()
        t.root = node
        return t.tick('testing pieper_geom_report', bb)

    def no_triple_table(self):
        """A 6R table where no triple qualifies:  every a and d non-zero and no
           sin(alpha) zero."""
        import sympy as sp
        return sp.Matrix([[sp.pi/2, sp.Integer(3), sp.Integer(4),
                           sp.Symbol('th_%d' % (r+1))] for r in range(6)])

    def every_triple_table(self):
        """A 6R table where EVERY triple qualifies:  all a and all d zero, so
           every set of three consecutive axes is concurrent.

           Such an arm needs no simplification at all, and it is the case
           that shows simplified_arm closes the hybrid branch on its own."""
        import sympy as sp
        return sp.Matrix([[sp.pi/2, sp.Integer(0), sp.Integer(0),
                           sp.Symbol('th_%d' % (r+1))] for r in range(6)])

    def test_hybC_pieper_geom_report_succeeds_when_it_cannot_tell(self):
        """A blackboard with no Robot:  STILL SUCCESS, and triples stays None.

           The leaf reports, it does not decide, so an unreadable table is not
           grounds for aborting the branch"""
        fs = ' pieper_geom_report FAIL'
        bb = b3.Blackboard()
        self.assertEqual(self.tick_pieper(bb), b3.SUCCESS,
                         fs + ' (a reporting leaf must never FAIL)')
        self.assertIsNone(bb.get('pieper_triples'),
                          fs + ' (None is how "could not run" is reported)')

    def test_hybD_pieper_geom_report_names_the_wrist(self):
        """A spherical wrist HAS a triple:  found, named, and STILL SUCCESS."""
        fs = ' pieper_geom_report wrist FAIL'
        R = TestSolver018.robot(self.puma_like(), {}, 'Wristy')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])

        self.assertEqual(self.tick_pieper(bb), b3.SUCCESS,
                         fs + ' (a triple must not make this leaf FAIL -- that'
                         ' was the gate)')
        got = [(t['axes'], t['kind']) for t in bb.get('pieper_triples')]
        self.assertIn(((4, 5, 6), 'intersect'), got, fs + ' (missed the wrist)')

    def test_hybE_dof_count_ignores_the_unknown_list_entirely(self):
        """THE JOINT COUNT COMES FROM THE DH TABLE, NOT FROM THE UNKNOWNS.

           M.ndof is set once in mechanism.__init__ from the DH table, so
           the unknown list cannot influence it however it is mangled.  Two
           ways a count taken from the unknowns instead would go wrong:

             - kinematics_pickle() EXTENDS the list with sum-of-angle variables
               (th_23 has n = 23), which would inflate the count past 6 and
               invent triples over the mandatory zero-padded rows;
             - onevar_ik.install_known() REMOVES an entry, which dropped the
               count to 5 and hid the triple at axes (4,5,6).

           So the assertion is an INVARIANCE:  the same arm, three different
           unknown lists, one answer.  (Replaces a test that only checked no
           axis above 6 -- the first failure mode, not the second.)"""
        fs = ' pieper_geom_report DOF-count FAIL'
        table = self.puma_like()

        plain = [TestSolver018.unk(i) for i in range(1, 7)]
        lists = {
            'plain 6':          plain,
            'extended by SOA':  plain + [TestSolver018.unk(23),
                                         TestSolver018.unk(234)],
            'reduced by onevar': [u for u in plain if u.n != 2],
            'empty':            [],
        }

        answers = {}
        for label, unks in lists.items():
            R = TestSolver018.robot(table, {}, 'Soa')
            bb = b3.Blackboard()
            bb.set('Robot', R)
            bb.set('unknowns', unks)
            self.assertEqual(self.tick_pieper(bb), b3.SUCCESS, fs)
            self.assertEqual(R.Mech.ndof, 6,
                             fs + ' (%s changed M.ndof)' % label)
            answers[label] = sorted(t['axes'] for t in bb.get('pieper_triples'))

        distinct = {tuple(v) for v in answers.values()}
        self.assertEqual(len(distinct), 1,
                         fs + ' (the unknown list changed the triples: %s)'
                         % answers)

        #  and the answer is the real one:  a wrist, named within 6 axes
        axes = answers['plain 6']
        self.assertIn((4, 5, 6), axes, fs + ' (missed the wrist)')
        self.assertTrue(all(a[2] <= 6 for a in axes),
                        fs + ' (a triple names an axis above 6: %s)' % axes)

    def test_hybF_pieper_geom_report_with_no_triple(self):
        """No triple:  SUCCESS and an EMPTY LIST -- [] is the answer.

           Contrast hybC, where the same SUCCESS comes with None because the
           analysis could not run.  [] vs None is the whole distinction between
           "this arm has no triple" and "nobody could read the table"."""
        fs = ' pieper_geom_report no-triple FAIL'
        R = TestSolver018.robot(self.no_triple_table(), {}, 'Plain')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])

        self.assertEqual(self.tick_pieper(bb), b3.SUCCESS, fs)
        self.assertEqual(bb.get('pieper_triples'), [],
                         fs + ' ("no triple" is an ANSWER, not a failure to run)')


    #  ------------------------------------------------  simplified_arm

    def tick_simplify(self, bb, n=20, max_seed_error=float('inf')):
        node = simplified_arm()
        node.n_samples = n                 # small: these tests check logic, not
        node.seed = 1                      # statistics
        node.max_seed_error = max_seed_error   # off unless a test is about it
        t = b3.BehaviorTree()
        t.root = node
        return t.tick('testing simplified_arm', bb)

    def test_hybG_simplified_arm_refuses_when_pieper_unreliable(self):
        """triples None -> FAILURE, even though candidates could be found.

           pieper_geom_report cannot FAIL on "could not read the DH table"
           any more, so this refusal is the only thing standing between a
           parse failure and a derived robot that describes nothing."""
        fs = ' simplified_arm unreliable-analysis FAIL'
        R = TestSolver018.robot(self.no_triple_table(), {}, 'Plain')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])
        bb.set('pieper_triples', None)      # analysis did not run

        self.assertEqual(self.tick_simplify(bb), b3.FAILURE,
                         fs + ' (must not simplify on an unreliable analysis)')
        self.assertIsNone(bb.get('simplification_choice'), fs)
        self.assertEqual(bb.get('simplification_candidates'), [], fs)

    def test_hybH_simplified_arm_ranks_cheapest_first(self):
        """A no-triple arm gets a ranked candidate list, cheapest first
           (within each group:  see hybK)."""
        fs = ' simplified_arm FAIL'
        R = TestSolver018.robot(self.no_triple_table(), {}, 'Plain')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])
        bb.set('pieper_triples', [])

        self.assertEqual(self.tick_simplify(bb), b3.SUCCESS, fs)
        cands = bb.get('simplification_candidates')
        self.assertTrue(cands, fs + ' (no candidates on the blackboard)')

        for grp in (False, True):
            costs = [c['cost'] for c in cands if middle_intersect(c, 6) == grp]
            self.assertEqual(costs, sorted(costs), fs + ' (not sorted by cost)')

        choice = bb.get('simplification_choice')
        self.assertIs(choice, cands[0], fs + ' (choice is not the cheapest)')
        #  every usable candidate must carry what install_simplified consumes
        for c in cands:
            self.assertTrue(c['edits'], fs + ' (a candidate with no edits)')
            self.assertIsNotNone(c['dh_simp'], fs + ' (no derived DH table)')
            self.assertIsNotNone(c['metric'], fs + ' (unscored candidate)')

    def test_hybI_simplified_arm_fails_with_nothing_to_simplify(self):
        """An arm that already satisfies Pieper everywhere has no candidates, so
           the leaf FAILs rather than returning an empty choice.

           THIS IS THE HYBRID BRANCH'S GATE, as of 2026-08-31.  TODO:  this logic indicates this is a junk test as of 27-Sept.
           pieper_geom_report does not decide admission -- it cannot FAIL --
           so every arm that failed symbolically reaches this leaf, including
           arms that do have a qualifying triple.
           candidate_simplifications() skips triples that already qualify, so an
           arm satisfying the condition on every triple yields nothing usable
           and the branch closes here, which is what makes dropping the Pieper
           gate safe.  Returning SUCCESS with nothing selected would hand
           install_simplified a None choice."""
        fs = ' simplified_arm nothing-to-buy FAIL'
        R = TestSolver018.robot(self.puma_like(), {}, 'Wristy')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])
        bb.set('pieper_triples', [{'axes': (4, 5, 6), 'kind': 'intersect'}])

        st = self.tick_simplify(bb)
        if bb.get('simplification_candidates'):
            #  puma_like has non-zero offsets on the other triples, so some
            #  candidates may exist;  then SUCCESS with a real choice is correct
            self.assertEqual(st, b3.SUCCESS, fs)
            self.assertIsNotNone(bb.get('simplification_choice'), fs)
        else:
            self.assertEqual(st, b3.FAILURE,
                             fs + ' (no candidates must mean FAILURE)')
            self.assertIsNone(bb.get('simplification_choice'), fs)

    def test_hybJ_every_triple_qualifies_closes_the_branch(self):
        """THE PROPERTY THAT MAKES DROPPING THE PIEPER GATE SAFE.   TODO:  this logic indicates this is a junk test as of 27-Sept.

           An arm whose every triple already satisfies Pieper's condition is
           exactly the kind that has nothing to gain from the hybrid branch.
           Nothing at the head of the branch turns such an arm away, so the
           branch must close on it by itself -- and it does, one node later,
           because candidate_simplifications() skips triples that already
           qualify, leaving nothing to buy.  Unconditional, unlike hybI: this
           table has NO triple with a candidate, so FAILURE is the only correct
           answer and the test does not have to hedge."""
        fs = ' simplified_arm every-triple FAIL'
        R = TestSolver018.robot(self.every_triple_table(), {}, 'AllWrist')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])

        #  the arm HAS triples, and the leaf reports them without refusing
        #  anything
        self.assertEqual(self.tick_pieper(bb), b3.SUCCESS, fs)
        self.assertTrue(bb.get('pieper_triples'),
                        fs + ' (test set-up reports no triple at all)')

        self.assertEqual(self.tick_simplify(bb), b3.FAILURE,
                         fs + ' (nothing to simplify must close the branch)')
        self.assertEqual(bb.get('simplification_candidates'), [], fs)
        self.assertIsNone(bb.get('simplification_choice'), fs)

    def test_hybK_end_triples_before_middle_ones(self):
        """Every candidate whose axes meet at a point in the middle of the
           chain (2, 3, 4 or 3, 4, 5 on a 6-joint arm) comes after all the
           others, even when it is cheaper."""
        fs = ' simplified_arm end-triple FAIL'
        R = TestSolver018.robot(self.no_triple_table(), {}, 'Plain')
        bb = b3.Blackboard()
        bb.set('Robot', R)
        bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])
        bb.set('pieper_triples', [])
        self.assertEqual(self.tick_simplify(bb), b3.SUCCESS, fs)
        flags = [middle_intersect(c, 6) for c in bb.get('simplification_candidates')]
        self.assertIn(True, flags, fs + ' (test arm has no middle triple)')
        self.assertEqual(flags, sorted(flags), fs + ' (a middle triple ranks early)')
        self.assertFalse(middle_intersect(bb.get('simplification_choice'), 6), fs)

    def test_hybL_too_far_from_the_true_arm_fails(self):
        """The best candidate is used only if the simplified arm's end
           effector stays within max_seed_error * L_reach of the true arm's."""
        fs = ' simplified_arm seed-error limit FAIL'
        R = TestSolver018.robot(self.no_triple_table(), {}, 'Plain')
        for limit, want in ((1e-6, b3.FAILURE), (10.0, b3.SUCCESS)):
            bb = b3.Blackboard()
            bb.set('Robot', R)
            bb.set('unknowns', [TestSolver018.unk(i) for i in range(1, 7)])
            bb.set('pieper_triples', [])
            self.assertEqual(self.tick_simplify(bb, max_seed_error=limit), want,
                             fs + ' (limit %g)' % limit)
            self.assertEqual(bb.get('simplification_choice') is None,
                             want == b3.FAILURE, fs)


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver018)
    unittest.TextTestRunner(verbosity=2).run(suite)


##   Self Tests
if __name__ == "__main__":
    run_test()
