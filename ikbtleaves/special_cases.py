#!/usr/bin/python
#
#   special_cases.py --  solve the arm again where its formula breaks
#
#   A degenerate condition is a place where the generated formula breaks
#   while the arm itself is fine there ("formula only").  Where a simple
#   substitution describes it -- a CLEAN condition -- the arm is solved again
#   with the substitution in place, and the result kept as a SPECIAL CASE:  a
#   second closed form that holds on the condition (IKFast's approach).
#   Design:  IKdocs/redundancy_design.md §4.7 (stage S4b).
#
#   The leaves, in tree order (bt_assembly.build_special_cases()):
#
#       degenerate_catalog   the formula-only conditions of the main solution
#       clean_test           which are clean -> a queue of candidates
#       install_condition    one candidate:  reload, substitute, solve-ready
#       (the special solver, a fourth instance of the symbolic branch)
#       validate_special     keep it only if it is right on the condition
#       record_special       keep it
#       queue_done           ends the loop when the queue is empty
#       restore_main         the main solution back, always
#
#   A SPECIAL CASE NEVER REPLACES THE MAIN SOLUTION.  install_condition sets
#   the whole unscoped blackboard aside the first time it runs, and
#   restore_main puts it back exactly, with the special cases added under
#   'special_cases'.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import copy
import shutil
import tempfile

import numpy as np
import sympy as sp

import b3 as b3
import ikbtbasics.numeric_ik as nik

#  At most this many special solves per robot, each a full symbolic solve
#  (20-50 s measured;  DEV_NOTES).
MAX_SPECIAL = 6
#  Random joint-poses on the condition a special case must reproduce.
VALIDATE_SAMPLES = 8
#  A joint vector reproduces T when FK of it is this close, elementwise.
VALIDATE_TOL = 1e-7

#  The blackboard keys this file owns.  clear_state.KEEP lists them too, so
#  the special solver's own clear_state does not wipe the queue it runs in.
KEYS = ('special_queue', 'special_main', 'special_current', 'special_cases',
        'special_report', 'special_mod')


def _base(bb):
    '''The unscoped blackboard store (see clear_state for why it is reached
       directly:  Blackboard exposes no way to list or restore its keys).'''
    return bb._base_memory


def _robot_name(R):
    return R.name.replace('test: ', '')


#####################################################################
#
#   The catalog:  the main solution's formula-only conditions
#

def catalog(R):
    '''(entries, mod):  the degenerate conditions of R's closed form whose
       zero is formula only (the arm regular there), each with its watch
       indices ks, and the checked module they were measured on.

       Measured exactly as the report measures them
       (degenerate_conditions.analyze()), on a DEEP COPY of R written to a
       temporary directory:  create_solution_set() appends, so it may run
       once on the main Robot, and report_gen owns that call.'''
    from ikbtfunctions import degenerate_conditions as dc
    from ikbtfunctions.output_checked_python import write_checked_module
    from ikbtfunctions.output_numeric_common import write_fk_module
    from ikbtfunctions.output_python import py_identifier

    Rc = copy.deepcopy(R)
    Rc.create_solution_set()
    Rc.make_LHS_versions()
    name = _robot_name(Rc)
    d = tempfile.mkdtemp(prefix='ikbt_special_')
    try:
        write_fk_module(Rc.Mech, name, jacobian=True, dirname=d)
        write_checked_module(Rc, dirname=d)
        entries, _, _ = dc.analyze(name, dirname=d)
        mod = dc._load(name, d)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    return [e for e in entries if e['kind'] == 'formula only'], mod, py_identifier(name)


class degenerate_catalog(b3.Action):
    '''The main solution's formula-only degenerate conditions.

           SUCCESS  at least one;  'special_catalog' on the blackboard
           FAILURE  none, or not the symbolic path, or they could not be
                    measured -- no special cases for this robot'''

    def __init__(self):
        super(degenerate_catalog, self).__init__()
        self.Name = 'Degenerate Catalog'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        R = bb.get('Robot')
        #  The symbolic path only, for now (redundancy_design.md §4.7 adds
        #  the one-variable path next).
        if R is None or bb.get('onevar_source') or bb.get('hybrid_source') \
                or bb.get('no_progress'):
            return b3.FAILURE
        try:
            entries, mod, ident = catalog(R)
        except Exception as e:
            print(self.Name, f': not measured -- {type(e).__name__}: {e}')
            return b3.FAILURE
        print(self.Name, f': {len(entries)} formula-only condition(s)')
        if not entries:
            return b3.FAILURE
        bb.set('special_catalog', entries)
        bb.set('special_mod', (mod, ident))
        return b3.SUCCESS


#####################################################################
#
#   The clean test
#

class clean_test(b3.Action):
    '''Which formula-only conditions are clean:  a queue of candidates, each
       {'subs': {joint: value}, 'conditions': [...]}, at most MAX_SPECIAL.
       Conditions that are not clean go to 'special_report', for the report.

           SUCCESS  the queue is not empty
           FAILURE  nothing clean'''

    def __init__(self):
        super(clean_test, self).__init__()
        self.Name = 'Clean Test'
        self.BHdebug = False

    def tick(self, tick):
        from ikbtfunctions import degenerate_conditions as dc
        bb = tick.blackboard
        mod, ident = bb.get('special_mod')
        queue, report = [], []
        for e in bb.get('special_catalog') or []:
            what = f"{e['variable']} {e['form']}: {e['condition']}"
            pairs = dc.clean_joint_values(mod, ident, e['ks'])
            if not pairs:
                report.append({'condition': what, 'outcome': 'not clean'})
            for joint, value in pairs:
                subs = {joint: value}
                for c in queue:
                    if c['subs'] == subs:
                        c['conditions'].append(what)
                        break
                else:
                    queue.append({'subs': subs, 'conditions': [what]})
        for c in queue[MAX_SPECIAL:]:
            report.append({'condition': '; '.join(c['conditions']),
                           'subs': c['subs'], 'outcome': 'over the cap'})
        queue = queue[:MAX_SPECIAL]
        bb.set('special_queue', queue)
        bb.set('special_report', report)
        bb.set('special_cases', [])
        bb.set('special_mod', None)          # its job is done;  not pickled
        for c in queue:
            print(self.Name, ': clean --', _subs_text(c['subs']), ' for ',
                  '; '.join(c['conditions']))
        return b3.SUCCESS if queue else b3.FAILURE


def _subs_text(subs):
    return ', '.join(f'{k} = {sp.nsimplify(v, [sp.pi])}' for k, v in subs.items())


#####################################################################
#
#   One candidate:  install it, check what the solver made of it, keep it
#

def substituted_problem(name, subs):
    '''(R, unknowns):  robot `name` reloaded from the FK cache with subs
       ({symbol name: value}) substituted into every matrix equation and
       sum-of-angles definition, and each substituted joint taken out of the
       unknowns:  it is a constant now, not something to solve for.'''
    from ikbtleaves.onevar_ik import fresh_problem
    R, unks = fresh_problem(name)
    S = {sp.Symbol(k): sp.nsimplify(v, [sp.pi]) for k, v in subs.items()}
    for Meq in R.mequation_list:
        Meq.Td = Meq.Td.subs(S)
        Meq.Ts = Meq.Ts.subs(S)
        for e in Meq.auxeqns:
            e.LHS, e.RHS = e.LHS.subs(S), e.RHS.subs(S)
    for e in R.kequation_aux_list:
        e.LHS, e.RHS = e.LHS.subs(S), e.RHS.subs(S)
    keep = [u for u in unks if str(u.symbol) not in subs]
    return R, keep


class install_condition(b3.Action):
    '''Take the next candidate off the queue and install its problem.  The
       first time, the whole unscoped blackboard -- the main solution -- is
       set aside for restore_main.

           SUCCESS  the special problem is on the blackboard
           FAILURE  the queue is empty, or the robot would not reload'''

    def __init__(self):
        super(install_condition, self).__init__()
        self.Name = 'Install Condition'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        queue = bb.get('special_queue') or []
        if not queue:
            return b3.FAILURE
        if bb.get('special_main') is None:
            main = {k: v for k, v in _base(bb).items() if k not in KEYS}
            bb.set('special_main', main)
        c = queue.pop(0)
        bb.set('special_queue', queue)
        bb.set('special_current', c)
        name = _robot_name(bb.get('special_main')['Robot'])
        try:
            R, keep = substituted_problem(name, c['subs'])
        except (Exception, SystemExit) as e:
            print(self.Name, f': could not reload {name} -- {type(e).__name__}: {e}')
            return b3.FAILURE
        L1, L2, L3p = R.scan_for_equations(keep)
        bb.set('Robot', R)
        bb.set('unknowns', keep)
        bb.set('eqns_1u', L1)
        bb.set('eqns_2u', L2)
        bb.set('eqns_3pu', L3p)
        print('\n\n        SPECIAL CASE solve started:  ', _subs_text(c['subs']), '\n')
        return b3.SUCCESS


def _rows_at(R, subs, jsyms, pv, T):
    '''Every row of R's solution set evaluated at T, as joint vectors in
       jsyms order (the substituted joints at their values);  None for a row
       that does not evaluate to a real vector.  As
       scripts/check_solution_sets.check_pose() evaluates an ordinary solve.'''
    pose = dict(pv)
    for i in range(3):
        for j in range(3):
            pose[sp.Symbol(f'r_{i + 1}{j + 1}')] = T[i, j]
    for k, nm in enumerate(('Px', 'Py', 'Pz')):
        pose[sp.Symbol(nm)] = T[k, 3]
    for k, v in subs.items():
        pose[sp.Symbol(k)] = v
    order = [n.unknown.name for n in R.solution_nodes]
    out = []
    for row in range(len(R.FinalEqnMatrix)):
        vals = dict(pose)
        try:
            for eq in R.FinalEqnMatrix[row]:
                v = complex(sp.N(eq.RHS.subs(vals)))
                if abs(v.imag) > 1e-9 or not np.isfinite(v.real):
                    raise ValueError
                vals[sp.Symbol(str(eq.LHS))] = v.real
            out.append([float(subs[j]) if j in subs else
                        float(vals[sp.Symbol(R.solListMatrix[row][order.index(j)])])
                        for j in jsyms])
        except (ValueError, TypeError, KeyError):
            out.append(None)
    return out


def check(R, unks, subs, M, samples=VALIDATE_SAMPLES, seed=0):
    '''Why the special case R is NOT right on the condition, or '' if it is.

       The solver does not know what the condition implies, so it can solve
       a joint from an equation that says nothing there:  ArmRobo at
       r_23 = 0 gave d_6 = 0/0, and atan2(0, 0), which sympy makes nan
       (DEV_NOTES).  So:  every unknown solved, no solution holding nan or an
       infinity, and at `samples` random joint-poses ON the condition (the
       substituted joints at their values) the joint-pose itself among the
       rows.  R's solution set is built here, once.'''
    if not all(u.solved for u in unks):
        return 'not every unknown solved'
    bad = [str(u.symbol) for u in unks
           if any(sp.sympify(s).has(sp.nan, sp.zoo, sp.oo) for s in u.solutions)]
    if bad:
        return 'nan or infinity in ' + ', '.join(bad)
    R.create_solution_set()
    R.make_LHS_versions()
    jsyms = [str(s) for s in nik.joint_symbols(M)]
    rev = [bool(M.vv[i]) for i in range(len(jsyms))]
    fk = nik.fk_callable(M)
    pv = nik.pvals_numeric(M)
    L = nik.L_reach(M)
    rng = np.random.default_rng(seed)
    for _ in range(samples):
        q = np.where(rev, rng.uniform(-np.pi, np.pi, len(jsyms)),
                     rng.uniform(-1, 1, len(jsyms)) * L)
        for j, v in subs.items():
            q[jsyms.index(j)] = v
        T = np.asarray(fk(q), dtype=float)
        hit = False
        for r in _rows_at(R, subs, jsyms, pv, T):
            if r is None:
                continue
            d = np.asarray(r) - q
            d = np.where(rev, (d + np.pi) % (2 * np.pi) - np.pi, d)
            if np.max(np.abs(d)) < 1e-6:
                hit = True
                break
        if not hit:
            return f'misses the joint-pose {np.round(q, 4).tolist()}'
    return ''


class validate_special(b3.Action):
    '''Keep the special case only if it is right on the condition (check()).

           SUCCESS  it is
           FAILURE  it is not;  the reason goes to 'special_report' '''

    def __init__(self):
        super(validate_special, self).__init__()
        self.Name = 'Validate Special Case'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        c = bb.get('special_current')
        R, unks = bb.get('Robot'), bb.get('unknowns')
        try:
            why = check(R, unks, c['subs'], bb.get('special_main')['Robot'].Mech)
        except Exception as e:
            why = f'could not be checked -- {type(e).__name__}: {e}'
        if why:
            report = bb.get('special_report') or []
            report.append({'condition': '; '.join(c['conditions']),
                           'subs': c['subs'], 'outcome': why})
            bb.set('special_report', report)
            print(self.Name, ':', _subs_text(c['subs']), '-- dropped:', why)
            return b3.FAILURE
        print(self.Name, ':', _subs_text(c['subs']), '-- right on the condition')
        return b3.SUCCESS


class record_special(b3.Action):
    '''Keep the checked special case under 'special_cases'.  Always SUCCESS.'''

    def __init__(self):
        super(record_special, self).__init__()
        self.Name = 'Record Special Case'
        self.BHdebug = False

    def tick(self, tick):
        bb = tick.blackboard
        c = bb.get('special_current')
        cases = bb.get('special_cases') or []
        cases.append({'subs': c['subs'], 'conditions': c['conditions'],
                      'Robot': bb.get('Robot'), 'unknowns': bb.get('unknowns')})
        bb.set('special_cases', cases)
        report = bb.get('special_report') or []
        report.append({'condition': '; '.join(c['conditions']),
                       'subs': c['subs'], 'outcome': 'special case'})
        bb.set('special_report', report)
        return b3.SUCCESS


class queue_done(b3.Action):
    '''FAILURE while candidates remain, so the loop goes round again;
       SUCCESS when the queue is empty, which ends it.'''

    def __init__(self):
        super(queue_done, self).__init__()
        self.Name = 'Special Queue Done'

    def tick(self, tick):
        return b3.FAILURE if tick.blackboard.get('special_queue') else b3.SUCCESS


class restore_main(b3.Action):
    '''The main solution back on the blackboard, exactly as it was, with the
       special cases and the report of every condition added.  Runs whatever
       happened before it;  nothing to do if nothing was set aside.  Always
       SUCCESS.'''

    def __init__(self):
        super(restore_main, self).__init__()
        self.Name = 'Restore Main Solution'

    def tick(self, tick):
        bb = tick.blackboard
        main = bb.get('special_main')
        if main is None:
            return b3.SUCCESS
        keep = {k: bb.get(k) for k in ('special_cases', 'special_report')}
        base = _base(bb)
        base.clear()
        base.update(main)
        for k, v in keep.items():
            bb.set(k, v)
        n = len(keep['special_cases'] or [])
        print(self.Name, f': {n} special case(s) kept')
        return b3.SUCCESS


#####################################################################
#
#   Test code.  Fast:  no solve.  The whole loop on Stanford, a solve
#   and four special solves (165 s), is measured by hand
#   (redundancy_design.md §4.7, DEV_NOTES).
#

import unittest


class TestSolver040(unittest.TestCase):
    '''The special-cases leaves that need no solve.'''

    def runTest(self):
        self.test_spA_substitution()
        self.test_spB_queue_done()
        self.test_spC_set_aside_and_restore()

    def test_spA_substitution(self):
        '''substituted_problem():  the joint is a constant everywhere, and
           no longer an unknown.'''
        R, keep = substituted_problem('Stanford', {'th_1': np.pi / 2})
        names = [str(u.symbol) for u in keep]
        self.assertNotIn('th_1', names)
        self.assertEqual(len(names), 5)
        th_1 = sp.Symbol('th_1')
        for Meq in R.mequation_list:
            self.assertFalse(Meq.Ts.has(th_1) or Meq.Td.has(th_1))

    def test_spB_queue_done(self):
        '''FAIL while candidates remain, SUCCESS when the queue is empty.'''
        bb = b3.Blackboard()
        tick = type('T', (), {'blackboard': bb})()
        bb.set('special_queue', [{'subs': {'th_1': 0.0}}])
        self.assertEqual(queue_done().tick(tick), b3.FAILURE)
        bb.set('special_queue', [])
        self.assertEqual(queue_done().tick(tick), b3.SUCCESS)

    def test_spC_set_aside_and_restore(self):
        '''install_condition sets the main blackboard aside;  restore_main
           puts back exactly that, plus the special cases and the report.'''
        bb = b3.Blackboard()
        tick = type('T', (), {'blackboard': bb})()
        R, unks = substituted_problem('Stanford', {})
        bb.set('Robot', R)
        bb.set('unknowns', unks)
        bb.set('pieper_latex', 'main')
        bb.set('special_queue', [{'subs': {'th_1': np.pi / 2},
                                  'conditions': ['th_2 denominator: cos(th_1) = 0']}])
        bb.set('special_cases', [])
        self.assertEqual(install_condition().tick(tick), b3.SUCCESS)
        self.assertIsNot(bb.get('Robot'), R)
        self.assertEqual(len(bb.get('unknowns')), 5)
        bb.set('no_progress', True)            # what a failed special solve leaves
        bb.set('special_cases', ['a case'])
        self.assertEqual(restore_main().tick(tick), b3.SUCCESS)
        self.assertIs(bb.get('Robot'), R)
        self.assertIs(bb.get('unknowns'), unks)
        self.assertEqual(bb.get('pieper_latex'), 'main')
        self.assertIsNone(bb.get('no_progress'))
        self.assertEqual(bb.get('special_cases'), ['a case'])


def run_test():
    print('\n\n==========  Test the special-cases leaves  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver040)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    import ikbtfunctions.ik_robots, ikbtfunctions.ik_driver   # noqa: E401  (import order:  DEV_NOTES)
    run_test()
