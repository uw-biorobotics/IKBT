#!/usr/bin/python
#
#   Structural tests for ikbtfunctions/bt_assembly.py
#
#   The BT is meant to be an EXPERIMENTAL SURFACE:  a user should be able to
#   re-order worktools, wrap a subtree differently, drop a solver, or add a new
#   solution strategy without a test suite telling them they are wrong.  So this
#   file does not compare the tree to a stored shape.  Instead it validates any
#   candidate tree against invariants that hold for EVERY working IKBT tree:
#
#       * there is a root, and it is a real b3 node
#       * no childless Priority / Sequence / OrNode  (a childless Priority always
#         FAILs, a childless Sequence always SUCCEEDs -- both do nothing, silently)
#       * no decorator with an empty .child  (b3 returns b3.ERROR)
#       * every child slot holds a node INSTANCE, not a class  (the b3.Sequence(
#         [tan_id, tan_solve]) missing-parens mistake)
#       * no node instance appears twice, and no cycles
#       * every solver we ship is present SOMEWHERE in the tree
#       * every ID leaf is sequenced ahead of its solver leaf
#       * loop decorators have a finite, non-zero budget
#       * the custom leaves all carry a Name (they appear in the tick log)
#
#   bt_problems() below is the whole test:  it is a reusable linter, so a user
#   experimenting with a new strategy can call it on their own tree --
#
#       from tests.bt_assembly_test import bt_problems
#       print(bt_problems(my_tree))     #  [] means structurally sound
#
#   No solving happens here, so it is fast enough for the main suite.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington


#
#   AI Statement by BH Aug 2026:   This is the second version of a
#   test suite developed by Claude.
#   It tests the Behavior Tree assembled in ikSolver. The test includes
#   a BT "linter" written by Claude which syntacticly checks any BT.  Then
#   it checks for some invalid cases such as a Priority or Sequence node with
#   no children etc.   Finally, it assumes that all id/solver nodes that we now
#   employ must be present in any BT used for robot arm IK.  This MIGHT cause
#   a test failure for some experimental code.
#

import importlib
import pkgutil
import unittest

import sympy as sp

import b3 as b3

import ikbtleaves
from ikbtfunctions.bt_assembly import build_worktools, build_default_bt, find

#  Solver / support leaves referred to by class below.  Imported as classes (not
#  instances) on purpose:  the checks ask "is this ALGORITHM in the tree", never
#  "is it in this position".
from ikbtleaves.assigner_leaf    import assigner
from ikbtleaves.rank_leaf        import rank
from ikbtleaves.algebra_solver   import algebra_id, algebra_solve
from ikbtleaves.tan_solver       import tan_id, tan_solve
from ikbtleaves.sincos_solver    import sincos_id, sincos_solve
from ikbtleaves.sinANDcos_solver import sinandcos_id, sinandcos_solve
from ikbtleaves.two_eqn_m7       import simu_id, simu_solver
from ikbtleaves.invariant_gen    import invariant_gen
from ikbtleaves.x2y2_transform   import x2z2_transform
from ikbtleaves.parallel_triple  import parallel_triple_transform
from ikbtleaves.sub_transform    import sub_transform
from ikbtleaves.sum_id           import sum_id, sum_solve
from ikbtleaves.updateL          import updateL
from ikbtleaves.comp_detect      import comp_det
from ikbtleaves.symbolic_loop    import symbolic_loop
from ikbtleaves.output_gen       import report_gen
from ikbtleaves.hybrid_ik        import (pieper_geom_report,
                                         simplified_arm, install_simplified)
from ikbtleaves.onevar_ik       import onevar_rank, install_known
from ikbtleaves.redundancy      import (subspace_rank, load_kinematics,
                                        is_square, is_redundant, numeric_only)
from ikbtleaves.clear_state      import clear_state


###############################################################################
#
#    What a tree has to contain (NOT where it has to be)
#

#  Drop one of these and IKBT loses a solution method outright:  robots that
#  solve today stop solving.  This is the "does the tree contain all our valid
#  solvers" list.
REQUIRED_SOLVERS = [algebra_id, algebra_solve,
                    tan_id, tan_solve,
                    sincos_id, sincos_solve,
                    sinandcos_id, sinandcos_solve,
                    simu_id, simu_solver]

#  x2z2_transform is deliberately NOT required:  invariant_gen subsumes it,
#  and it never fires.  See IKdocs/DEV_NOTES.md.

#  Not solvers, but nothing solves without them:  assigner advances curr_unk,
#  rank is what actually calls set_solved() for tan/sincos, sum_id makes the
#  sum-of-angles equations visible to the algebra leaf, sub_transform and
#  updateL maintain the equation lists, comp_det terminates the tree.
REQUIRED_SUPPORT = [assigner, rank, sum_id, sub_transform, updateL, comp_det]

#  Legal in a tree, not required in one.  invariant_gen is a documented,
#  off-by-default extension point;  sum_solve is superseded by the algebra leaf.
#
#  The three top-of-tree leaves are OPTIONAL on purpose, and it is worth saying
#  why, because they are all in the shipped tree.  This file lints ANY candidate
#  tree, and none of the three is needed to solve a robot:  the outer loop can be
#  a plain b3.RepeatUntilSuccess (it was, until Aug 2026), codegen can stay with
#  the caller (it did), and a candidate tree need not have a hybrid branch at all
#  (the shipped one did not, until Sep 2026).  Requiring them would tell somebody
#  experimenting with a simpler tree that they are wrong.
#  What the shipped tree actually guarantees is asserted directly instead -- see
#  test_btaR / test_btaS below.
OPTIONAL_LEAVES = [x2z2_transform, parallel_triple_transform,
                   invariant_gen, sum_solve,
                   symbolic_loop, report_gen,
                   pieper_geom_report, simplified_arm, install_simplified,
                   onevar_rank, install_known,
                   subspace_rank, load_kinematics, is_square, is_redundant,
                   numeric_only,
                   clear_state]

#  An ID leaf stashes state on the blackboard that its solver leaf then consumes,
#  so the ID must be sequenced AHEAD of the solver.  sum_id is deliberately
#  absent:  its partner solving is done by the algebra leaf, not sum_solve.
ID_SOLVER_PAIRS = [(algebra_id, algebra_solve),
                   (tan_id, tan_solve),
                   (sincos_id, sincos_solve),
                   (sinandcos_id, sinandcos_solve),
                   (simu_id, simu_solver)]

#  tan_solve and sincos_solve deliberately do NOT call set_solved() -- see the
#  comment at tan_solver.py:350.  rank does it for both.  A tree with either
#  solver and no rank leaf discards every solution they find.
NEEDS_RANK = [tan_solve, sincos_solve]

#  b3 stock helper actions have no meaningful Name and need none.
STOCK_ACTIONS = (b3.Succeeder, b3.Failer, b3.Runner, b3.Wait, b3.Error)


def is_placeholder_name(name):
    '''True for a Name nobody chose:  BaseNode's '--unnamed--' default and the
       '*Priority*' / '*Sequence*' / '*OrNode*' defaults the stock composites
       set on themselves.  Naming a plumbing composite is good practice but not
       required, so placeholders are not counted as duplicates.'''
    return (not name) or name == '--unnamed--' or (name.startswith('*')
                                                   and name.endswith('*'))

def _geom_bb(dh):
    """A minimal blackboard for ticking pieper_geom_report in isolation:  it
       reads only Robot.Mech.{DH,pvals,vv} and the unknown list."""
    class mech(object):
        DH, pvals, vv = dh, {}, [1]*6
    class robot(object):
        Mech, name = mech(), 'GateCheck'
    class unk(object):
        def __init__(self, n): self.n = n
    bb = b3.Blackboard()
    bb.set('Robot', robot())
    bb.set('unknowns', [unk(i) for i in range(1, 7)])
    return bb


def _wristy_bb():
    """A 6R table WITH a Pieper triple:  a spherical wrist at axes (4,5,6)."""
    return _geom_bb(sp.Matrix(
        [[0,        sp.Integer(0), sp.Integer(0), sp.Symbol('th_1')],
         [sp.pi/2,  sp.Integer(3), sp.Integer(4), sp.Symbol('th_2')],
         [0,        sp.Integer(3), sp.Integer(4), sp.Symbol('th_3')],
         [sp.pi/2,  sp.Integer(3), sp.Integer(4), sp.Symbol('th_4')],
         [-sp.pi/2, sp.Integer(0), sp.Integer(0), sp.Symbol('th_5')],
         [sp.pi/2,  sp.Integer(0), sp.Integer(0), sp.Symbol('th_6')]]))


def _no_triple_bb():
    """A 6R table where NO triple qualifies:  every a and d non-zero, no
       sin(alpha) zero."""
    return _geom_bb(sp.Matrix([[sp.pi/2, sp.Integer(3), sp.Integer(4),
                                sp.Symbol('th_%d' % (r+1))] for r in range(6)]))


#  Sequence-like composites:  children run in order, so "ID before solver" is
#  only meaningful under one of these.
SEQUENCE_TYPES = (b3.Sequence, b3.MemSequence)


###############################################################################
#
#    Tree walking
#

def child_slots(node):
    '''Every child slot of a b3 node, INCLUDING junk.

       Deliberately tolerant:  it must not raise on the malformed trees this
       suite is here to detect, so it returns whatever is in the slot rather
       than assuming a BaseNode.  b3.Decorator initializes .child to [] when it
       is given none, hence the list case.'''
    if isinstance(node, b3.Composite):
        return list(getattr(node, 'children', None) or [])
    if isinstance(node, b3.Decorator):
        kid = getattr(node, 'child', None)
        if isinstance(kid, (list, tuple)):
            return list(kid)              # empty .child default
        return [] if kid is None else [kid]
    return []                             # actions and conditions are leaves


def walk_bt(root):
    '''Yield (node, path) for every node reachable from root, depth first.

       path is the tuple of ancestors.  Cycle safe:  a node that is its own
       ancestor is yielded but not descended into a second time.  Non-node junk
       in a child slot is skipped (bt_problems reports it separately).'''
    if not isinstance(root, b3.BaseNode):
        return
    stack = [(root, ())]
    while stack:
        node, path = stack.pop()
        yield node, path
        if any(kid is node for kid in path):
            continue                      # cycle -- do not go around again
        for kid in child_slots(node):
            if isinstance(kid, b3.BaseNode):
                stack.append((kid, path + (node,)))


def bt_nodes(bt_or_root):
    '''Every distinct node instance in a tree (or subtree), in walk order.'''
    root = bt_or_root.root if isinstance(bt_or_root, b3.BehaviorTree) else bt_or_root
    out = []
    for node, _ in walk_bt(root):
        if not any(n is node for n in out):
            out.append(node)
    return out


def _subtree_classes(node, memo):
    '''Set of node classes appearing at or below node.'''
    key = id(node)
    if key in memo:
        return memo[key]
    memo[key] = set()                     # guard against cycles
    found = {node.__class__}
    for kid in child_slots(node):
        if isinstance(kid, b3.BaseNode):
            found |= _subtree_classes(kid, memo)
    memo[key] = found
    return found


###############################################################################
#
#    The tree checker
#

def bt_problems(bt, required_solvers=None, required_support=None):
    '''Return a list of human readable structural problems with a tree.

       [] means the tree is sound.  Accepts a b3.BehaviorTree or a bare root
       node.  Pass required_solvers=[] / required_support=[] to check a
       partial tree -- one under development, say -- without demanding that
       every solver be present.

       Nothing here depends on the tree's SHAPE -- only on properties that any
       tree must have in order to solve anything at all.'''

    if required_solvers is None:
        required_solvers = REQUIRED_SOLVERS
    if required_support is None:
        required_support = REQUIRED_SUPPORT

    p = []

    #  ---- root
    if isinstance(bt, b3.BehaviorTree):
        root = bt.root
        if root is None:
            return ['no root:  BehaviorTree.root is None (nothing will tick)']
    else:
        root = bt
    if not isinstance(root, b3.BaseNode):
        return ['no root:  root is %r, not a b3 node' % (root,)]

    #  ---- one pass over the tree
    seen = []                             # distinct instances, walk order
    for node, path in walk_bt(root):
        nm = getattr(node, 'Name', '')
        where = node.__class__.__name__ if is_placeholder_name(nm) else nm

        if any(n is node for n in seen):
            if any(a is node for a in path):
                p.append('cycle:  %s is its own ancestor (tick would recurse '
                         'forever)' % where)
            else:
                p.append('shared node:  %s appears at more than one place in the '
                         'tree -- b3 keeps per-node state on the blackboard keyed '
                         'by node id, so the two positions would collide'
                         % where)
            continue
        seen.append(node)

        slots = child_slots(node)

        #  a composite with no children does nothing, silently;  b3 does not
        #  report it
        if isinstance(node, b3.Composite) and not slots:
            verdict = ('always SUCCEEDs' if isinstance(node, SEQUENCE_TYPES)
                       else 'always FAILs')
            p.append('empty %s:  %s has no children (%s, silently)'
                     % (node.__class__.__name__, where, verdict))

        if isinstance(node, b3.Decorator) and not slots:
            p.append('empty %s:  %s has no child (b3 returns ERROR when ticked)'
                     % (node.__class__.__name__, where))

        #  a class instead of an instance:  b3.Sequence([tan_id, tan_solve])
        for kid in slots:
            if not isinstance(kid, b3.BaseNode):
                extra = ''
                if isinstance(kid, type) and issubclass(kid, b3.BaseNode):
                    extra = ' -- looks like a missing () (class, not instance)'
                p.append('bad child of %s:  %r is not a b3 node%s'
                         % (where, kid, extra))

        #  loop budgets
        if hasattr(node, 'max_loop'):
            if node.max_loop == 0:
                p.append('loop budget:  %s has max_loop == 0, its child never '
                         'runs' % where)
            elif node.max_loop < 0:
                p.append('loop budget:  %s has max_loop %d (unbounded) -- a '
                         'solver that stops making progress would hang'
                         % (where, node.max_loop))

        #  Names show up in the BT tick log and in logs/*.  Stock b3 helpers are
        #  exempt;  our own leaves are not.  (A stock composite carrying its own
        #  '*Sequence*' default is untidy but legible, so it is left alone.)
        if not isinstance(node, STOCK_ACTIONS):
            if not nm or nm == '--unnamed--':
                p.append('unnamed node:  %s has no Name, so the tick log will '
                         'show a bare class' % node.__class__.__name__)

    #  ---- duplicate Names (distinct leaves logging under one label)
    names = {}
    for node in seen:
        if isinstance(node, STOCK_ACTIONS):
            continue
        nm = getattr(node, 'Name', '')
        if not is_placeholder_name(nm):
            names.setdefault(nm, []).append(node)
    for nm, group in sorted(names.items()):
        if len(group) > 1:
            p.append('duplicate Name:  %d nodes are all called "%s" (%s) -- the '
                     'tick log cannot tell them apart'
                     % (len(group), nm,
                        ', '.join(sorted(n.__class__.__name__ for n in group))))

    #  ---- capability coverage:  is every algorithm we ship in here somewhere?
    present = set(node.__class__ for node in seen)
    for cls in required_solvers:
        if cls not in present:
            p.append('missing solver:  %s is not in the tree, so IKBT loses that '
                     'solution method' % cls.__name__)
    for cls in required_support:
        if cls not in present:
            p.append('missing support leaf:  %s is not in the tree' % cls.__name__)

    #  ---- ID leaf must be sequenced ahead of its solver leaf
    memo = {}
    for id_cls, solve_cls in ID_SOLVER_PAIRS:
        if id_cls in present and solve_cls not in present:
            p.append('unpaired leaf:  %s is in the tree but %s is not, so the '
                     'equations it identifies are never solved'
                     % (id_cls.__name__, solve_cls.__name__))
        if solve_cls in present and id_cls not in present:
            p.append('unpaired leaf:  %s is in the tree but %s is not, so it '
                     'runs with no equations identified for it'
                     % (solve_cls.__name__, id_cls.__name__))
        if id_cls not in present or solve_cls not in present:
            continue
        ordered = False
        for node in seen:
            if not isinstance(node, SEQUENCE_TYPES):
                continue
            kids = [k for k in child_slots(node) if isinstance(k, b3.BaseNode)]
            sets = [_subtree_classes(k, memo) for k in kids]
            for i, si in enumerate(sets):
                if id_cls in si and any(solve_cls in sj for sj in sets[i + 1:]):
                    ordered = True
        if not ordered:
            p.append('ordering:  no Sequence puts %s ahead of %s (the solver '
                     'would run before its ID leaf sets up the blackboard)'
                     % (id_cls.__name__, solve_cls.__name__))

    #  ---- rank has to be there for the leaves that rely on it
    #  (skipped when the caller has waived rank, e.g. linting a fragment)
    if rank in required_support and rank not in present:
        for cls in NEEDS_RANK:
            if cls in present:
                p.append('missing rank:  %s does not call set_solved() itself, so '
                         'without a rank leaf its solutions are thrown away'
                         % cls.__name__)

    return p


def discovered_leaf_classes():
    '''Every b3 node class defined in ikbtleaves/, by import scan.

       Used by the inventory advisory below, so that a NEW leaf file shows up in
       the test output instead of going unnoticed.'''
    skip = ('testData', 'TEMPLATE')
    found = {}
    for m in pkgutil.iter_modules(ikbtleaves.__path__):
        if m.name.startswith(skip):
            continue
        mod = importlib.import_module('ikbtleaves.' + m.name)
        for nm, obj in vars(mod).items():
            if (isinstance(obj, type) and issubclass(obj, b3.BaseNode)
                    and obj.__module__ == mod.__name__
                    and not nm.startswith('test_')):
                found[obj] = m.name
    return found


###############################################################################
#
#    Tests
#

def leaf(node, name):
    '''The node named `name` at or below `node`.

       The tests reach a leaf the same way production does -- by Name,
       through bt_assembly.find() -- so there is no inventory of leaves to
       keep in step with the tree.'''
    n = find(node, name)
    assert n is not None, 'bt_assembly_test set-up: no node named %r' % name
    return n


def alt_tree(worktools):
    '''A tree with a DIFFERENT shape from build_default_bt():  one loop level
       instead of two, the Priority that hides a failure moved inside the
       loop, different loop budgets.  It is here to show that the checker
       accepts shapes other than the current tree's.

       It builds its OWN support leaves rather than borrowing another tree's.
       The point is an independent assembly, and sharing instances between two
       trees is the very thing bt_problems() reports as a shared node.'''
    asgn = assigner();      asgn.Name = 'alt: Assigner'
    soa  = sum_id();        soa.Name  = 'alt: Sum of Angles ID'
    subt = sub_transform(); subt.Name = 'alt: Substitution Transform'
    upd  = updateL();       upd.Name  = 'alt: updateL Transform'
    comp = comp_det();      comp.Name = 'alt: Completion Detect'

    body = b3.Sequence([asgn, soa, worktools])
    body.Name = 'alt: assign + SOA + solve'

    loop = b3.RepeatUntilSuccess(b3.Priority([body, b3.Succeeder()]), 25)
    loop.Name = 'alt: solve loop'

    onepass = b3.Sequence([b3.Priority([subt, b3.Succeeder()]),
                           loop, upd, comp])
    onepass.Name = 'alt: one pass'

    top = b3.RepeatUntilSuccess(onepass, 4)
    top.Name = 'alt: top'

    bt = b3.BehaviorTree()
    bt.root = top
    return bt


class TestSolver013(unittest.TestCase):
    '''bt_assembly:  structural soundness of a BT, whatever its shape.'''

    def setUp(self):
        print('\n\n===============  Test bt_assembly  =====================')
        return

    def runTest(self):
        self.test_btaA_default_tree_is_sound()
        self.test_btaB_three_solver_instances_not_three_positions()
        self.test_btaC_reordered_worktools_is_sound()
        self.test_btaD_alternative_shape_is_sound()
        self.test_btaE_no_root_detected()
        self.test_btaF_empty_composite_detected()
        self.test_btaG_empty_decorator_detected()
        self.test_btaH_class_instead_of_instance_detected()
        self.test_btaI_missing_solver_detected()
        self.test_btaJ_unpaired_and_misordered_leaves_detected()
        self.test_btaK_missing_rank_detected()
        self.test_btaL_bad_loop_budget_detected()
        self.test_btaM_shared_node_and_cycle_detected()
        self.test_btaN_unnamed_and_duplicate_names_detected()
        self.test_btaO_debug_flags_reach_the_leaves()
        self.test_btaP_find_reaches_the_instance_in_the_tree()
        self.test_btaQ_leaf_inventory_advisory()
        self.test_btaR_codegen_is_off_unless_asked()
        self.test_btaS_hybrid_branch_can_succeed()
        self.test_btaT_pieper_geom_report_gates_nothing()
        self.test_btaU_report_gen_is_last_and_shared()
        self.test_btaV_simplified_arm_is_the_gate()
        self.test_btaW_rank_gate_heads_the_tree()

    #  ------------------------------------------------  the shipped tree

    def test_btaA_default_tree_is_sound(self):
        '''The tree ikSolver.py runs must pass every check.  This is the only
           test that looks at the default tree as a whole, and it asserts
           soundness, not shape -- re-ordering worktools keeps it passing.'''
        fs = ' bt_assembly FAIL: default tree has structural problems:\n   '
        bt = build_default_bt()
        probs = bt_problems(bt)
        self.assertEqual(probs, [], fs + '\n   '.join(probs))

    def test_btaB_three_solver_instances_not_three_positions(self):
        '''THREE INSTANCES, ONE PER BRANCH -- the claim the file header makes.

           b3 keys per-node state on the blackboard by node id, and ids are per
           instance, so one solver instance in three tree POSITIONS would have
           its is_open flag and loop counters fought over by the three branches.
           Each branch therefore builds its own, tagged so the tick log can tell
           them apart.

           (This replaces a test that every leaf in the make_leaves() dict was
           reachable from the root.  That failure mode -- building a leaf and
           forgetting to wire it -- cannot happen now that every leaf is
           constructed by the builder that wires it.)'''
        fs = ' bt_assembly instance FAIL'
        bt = build_default_bt()

        branches = [leaf(bt.root, 'Symbolic Branch'),
                    leaf(bt.root, 'Symbolic Branch (onevar)'),
                    leaf(bt.root, 'Symbolic Branch (hybrid)')]

        sets = [{id(n) for n in bt_nodes(b)} for b in branches]
        for i in range(len(sets)):
            for j in range(i + 1, len(sets)):
                self.assertEqual(sets[i] & sets[j], set(),
                                 fs + ' (branches %d and %d share a node '
                                 'INSTANCE -- b3 would collide on its id)'
                                 % (i, j))

    def test_btaC_reordered_worktools_is_sound(self):
        '''worktools order IS the solver preference policy, and changing it is a
           legitimate experiment (see build_worktools.__doc__ on promoting
           invariantGen).  A re-ordered worktools must still pass the
           checker.'''
        fs = ' bt_assembly FAIL: reordered worktools rejected:\n   '
        wt = build_worktools()
        self.assertTrue(isinstance(wt, b3.Composite),
                        ' bt_assembly FAIL (worktools is not a composite)')

        reversed_wt = b3.Priority(list(reversed(wt.children)))
        reversed_wt.Name = 'Work Tools (reversed)'
        probs = bt_problems(alt_tree(reversed_wt))
        self.assertEqual(probs, [], fs + '\n   '.join(probs))

    def test_btaD_alternative_shape_is_sound(self):
        '''Same leaves, different topology:  the checker must accept both.'''
        fs = ' bt_assembly FAIL: alternative tree shape rejected:\n   '
        wt = build_worktools()
        probs = bt_problems(alt_tree(wt))
        self.assertEqual(probs, [], fs + '\n   '.join(probs))

    #  ------------------------------------------------  the error cases
    #
    #  Each of these breaks a tree one way and asserts the checker says so.  A
    #  broken tree usually trips several checks at once, so they assert that the
    #  RELEVANT complaint is present, not that it is the only one.

    def has(self, probs, *needles):
        for needle in needles:
            self.assertTrue(any(needle in x for x in probs),
                            ' bt_assembly FAIL: expected a problem mentioning '
                            '"%s", got:\n   %s' % (needle, '\n   '.join(probs)))

    def test_btaE_no_root_detected(self):
        '''A BehaviorTree with no root ticks nothing at all.'''
        bt = b3.BehaviorTree()
        self.has(bt_problems(bt), 'no root')

    def test_btaF_empty_composite_detected(self):
        '''A childless Priority always FAILs and a childless Sequence always
           SUCCEEDs -- both without a word of complaint from b3, which is the
           worst way for a mis-assembled tree to behave.'''
        empty_pri = b3.Priority([])
        empty_pri.Name = 'empty worktools'
        self.has(bt_problems(alt_tree(empty_pri)),
                 'empty Priority', 'always FAILs')

        empty_seq = b3.Sequence([])
        empty_seq.Name = 'empty sequence'
        wt = b3.Priority(build_worktools().children + [empty_seq])
        wt.Name = 'Work Tools'
        self.has(bt_problems(alt_tree(wt)),
                 'empty Sequence', 'always SUCCEEDs')

        #  and an empty OrNode, which is the same bug in the tan/sincos slot
        empty_or = b3.OrNode()
        empty_or.Name = 'empty ornode'
        wt = b3.Priority(build_worktools().children + [empty_or])
        wt.Name = 'Work Tools'
        self.has(bt_problems(alt_tree(wt)), 'empty OrNode')

    def test_btaG_empty_decorator_detected(self):
        '''b3.Decorator defaults .child to [] and RepeatUntilSuccess returns
           b3.ERROR on a missing child -- ERROR is not FAILURE, so the parent
           composite treats it as success and the pass looks fine.'''
        bt = alt_tree(build_worktools())

        orphan = b3.RepeatUntilSuccess(None, 3)
        orphan.Name = 'loop with no child'
        bt.root = b3.Sequence([orphan, bt.root])
        bt.root.Name = 'root sequence'
        self.has(bt_problems(bt), 'empty RepeatUntilSuccess', 'no child')

    def test_btaH_class_instead_of_instance_detected(self):
        '''b3.Sequence([tan_id, tan_solve]) -- forgetting the parens -- builds a
           tree that only blows up later, deep in a tick, with an unhelpful
           AttributeError.'''
        bad = b3.Sequence([tan_id, tan_solve])       # classes, not instances!
        bad.Name = 'tan (mis-wired)'
        wt = b3.Priority(build_worktools().children + [bad])
        wt.Name = 'Work Tools'
        self.has(bt_problems(alt_tree(wt)),
                 'bad child', 'class, not instance')

        #  and outright junk in a child slot
        junk = b3.Sequence(['solve it please'])
        junk.Name = 'junk'
        wt = b3.Priority(build_worktools().children + [junk])
        wt.Name = 'Work Tools'
        self.has(bt_problems(alt_tree(wt)), 'is not a b3 node')

    def test_btaI_missing_solver_detected(self):
        '''Dropping a solver silently costs IKBT whole robots.  Every entry in
           REQUIRED_SOLVERS / REQUIRED_SUPPORT is checked this way.'''
        for cls in REQUIRED_SOLVERS + REQUIRED_SUPPORT:
            bt = alt_tree(build_worktools())

            #  prune every node of this class out of the tree
            for node in bt_nodes(bt):
                if isinstance(node, b3.Composite):
                    node.children = [k for k in node.children
                                     if not isinstance(k, cls)]
            probs = bt_problems(bt, required_support=REQUIRED_SUPPORT)
            self.assertTrue(any(cls.__name__ in x and 'missing' in x
                                for x in probs),
                            ' bt_assembly FAIL: removing %s was not reported as '
                            'missing.  Got:\n   %s'
                            % (cls.__name__, '\n   '.join(probs)))

    def test_btaJ_unpaired_and_misordered_leaves_detected(self):
        '''An ID leaf stashes blackboard state that its solver consumes, so a
           solver without its ID, or ahead of its ID, is a real defect.'''
        #  solver present, ID gone
        wt = build_worktools()
        bt = alt_tree(wt)
        leaf(wt, 'Algebra ID and Solve').children = [
            leaf(wt, 'Algebra Solver')]                      # ID dropped
        self.has(bt_problems(bt), 'unpaired leaf', 'algebra_id')

        #  ID present, solver gone
        wt = build_worktools()
        bt = alt_tree(wt)
        leaf(wt, 'Simultaneous Eqn ID+Solve').children = [
            leaf(wt, 'Simultaneous Eqn ID')]
        self.has(bt_problems(bt), 'unpaired leaf', 'simu_solver')

        #  both present, wrong order
        wt = build_worktools()
        bt = alt_tree(wt)
        leaf(wt, 'TanID+Solv').children = [leaf(wt, 'Tangent Solver'),
                                           leaf(wt, 'Tangent ID')]
        self.has(bt_problems(bt), 'ordering', 'tan_id', 'tan_solve')

        #  both present but never sequenced together (siblings under a Priority,
        #  so the solver can be reached on a tick where the ID did not run)
        src = build_worktools()
        wt = b3.Priority([leaf(src, 'Tangent ID'), leaf(src, 'Tangent Solver'),
                          leaf(src, 'Algebra ID and Solve'),
                          leaf(src, 'Tan/SinCos + Rank'),
                          leaf(src, 'Simultaneous Eqn ID+Solve'),
                          leaf(src, 'Sin AND Cos ID+Solve'),
                          leaf(src, 'Invariant Generator')])
        wt.Name = 'Work Tools'
        leaf(src, 'TanID+Solv').children = []   # move them out of the Sequence
        self.has(bt_problems(alt_tree(wt)), 'ordering')

    def test_btaK_missing_rank_detected(self):
        '''tan_solve and sincos_solve leave set_solved() to the rank leaf
           (tan_solver.py:350).  Without rank they solve and discard.'''
        wt = build_worktools()
        bt = alt_tree(wt)
        sc_tan = leaf(wt, 'Tan/SinCos + Rank')
        sc_tan.children = [sc_tan.children[0]]                     # rank dropped
        self.has(bt_problems(bt), 'missing rank', 'set_solved')

    def test_btaL_bad_loop_budget_detected(self):
        '''max_loop == 0 never runs the child;  max_loop < 0 is unbounded, which
           turns "no progress" into a hang instead of a report.'''
        bt = alt_tree(build_worktools())
        bt.root.max_loop = 0
        self.has(bt_problems(bt), 'max_loop == 0')

        bt.root.max_loop = -1
        self.has(bt_problems(bt), 'unbounded')

    def test_btaM_shared_node_and_cycle_detected(self):
        '''b3 keeps per-node state on the blackboard keyed by node id, so the
           same INSTANCE in two places is not two nodes -- it is one node whose
           open/close state the two positions fight over.  A cycle is the same
           mistake taken further:  the tick recurses forever.'''
        src = build_worktools()
        wt = b3.Priority(list(src.children)
                         + [leaf(src, 'Algebra ID and Solve')])
        wt.Name = 'Work Tools'                     # algSol wired in twice
        self.has(bt_problems(alt_tree(wt)), 'shared node')

        wt = build_worktools()
        bt = alt_tree(wt)
        wt.children = list(wt.children) + [bt.root]      # root under itself
        self.has(bt_problems(bt), 'cycle')

    def test_btaN_unnamed_and_duplicate_names_detected(self):
        '''Name is what the tick log and logs/* show.  An unnamed leaf prints as
           a bare class, and two leaves sharing a Name are indistinguishable in
           a 60-tick trace -- which is exactly when you are reading the trace.'''
        wt = build_worktools()
        bt = alt_tree(wt)
        tanID = leaf(wt, 'Tangent ID')
        tanID.Name = ''
        self.has(bt_problems(bt), 'unnamed node', 'tan_id')
        tanID.Name = 'Tangent ID'

        leaf(wt, 'Sin Cos ID').Name = 'dup'
        leaf(wt, 'Sin AND Cos ID').Name = 'dup'
        self.has(bt_problems(bt), 'duplicate Name')

    #  --------------------------------------------  what the builder must do

    def test_btaO_debug_flags_reach_the_leaves(self):
        '''build_default_bt(leaf_debug=, solver_debug=) replaced ~200 lines of
           commented-out debug blocks in ikSolver.py.  If the arguments stop
           arriving, debugging quietly does nothing.'''
        fs = ' bt_assembly debug flag FAIL'
        bt = build_default_bt(leaf_debug=True, solver_debug=False)
        self.assertTrue(leaf(bt.root, 'Tangent ID').BHdebug,
                        fs + ' (leaf_debug ignored)')

        bt = build_default_bt(leaf_debug=False, solver_debug=True)
        self.assertTrue(leaf(bt.root, 'Tangent Solver').BHdebug,
                        fs + ' (solver_debug ignored)')

        #  and it must reach the TAGGED copies too, not just the first branch
        bt = build_default_bt(leaf_debug=True, solver_debug=False)
        for tag in ('', ' (onevar)', ' (hybrid)'):
            self.assertTrue(leaf(bt.root, 'Tangent ID' + tag).BHdebug,
                            fs + ' (leaf_debug did not reach "%s")' % tag)

    def test_btaP_find_reaches_the_instance_in_the_tree(self):
        '''find() is how a caller configures a leaf now that there is no node
           dict, so it must return the instance the tree really holds.  If it
           ever returned a copy, every BHdebug / enabled flag set through it
           would silently do nothing -- so check by IDENTITY, not by shape.'''
        fs = ' bt_assembly find() FAIL'
        bt = build_default_bt()
        in_tree = bt_nodes(bt)

        target = leaf(bt.root, 'Tangent ID')
        found = [n for n in in_tree if n is target]
        self.assertEqual(len(found), 1,
                         fs + ' (find() did not return the tree\'s instance)')

        target.BHdebug = True
        self.assertTrue(found[0].BHdebug,
                        fs + ' (a flag set through find() did not reach the tree)')
        target.BHdebug = False

        #  the documented way to switch invariant_gen off
        gen = leaf(bt.root, 'Invariant Generator')
        self.assertTrue(gen.enabled, fs + ' (invariant_gen should ship ON)')
        gen.enabled = False
        self.assertFalse([n for n in in_tree if n is gen][0].enabled, fs)

        #  a name that is not there returns None rather than raising
        self.assertIsNone(find(bt.root, 'No Such Leaf'),
                          fs + ' (find() must return None, not raise)')

    def test_btaQ_leaf_inventory_advisory(self):
        '''ADVISORY, does not fail:  list any b3 node class in ikbtleaves/ that
           this file does not classify as required or optional.  A new leaf
           showing up here is the prompt to decide whether the default tree
           should require it -- not a reason to break the suite for someone
           mid-experiment.'''
        known = set(REQUIRED_SOLVERS) | set(REQUIRED_SUPPORT) | set(OPTIONAL_LEAVES)
        unclassified = {cls: mod for cls, mod in discovered_leaf_classes().items()
                        if cls not in known}
        if unclassified:
            print('\n  bt_assembly ADVISORY: leaf classes not classified in '
                  'tests/bt_assembly_test.py:')
            def by_class_name(item):
                '''(class, module) pairs, ordered by the class's name.'''
                return item[0].__name__

            for cls, mod in sorted(unclassified.items(), key=by_class_name):
                print('     %-22s (ikbtleaves/%s.py)' % (cls.__name__, mod))
            print('  Add each to REQUIRED_SOLVERS, REQUIRED_SUPPORT, or '
                  'OPTIONAL_LEAVES.')
        else:
            print('  bt_assembly: all ikbtleaves node classes are classified.')

    #  ------------------------------------  what the shipped tree promises

    def test_btaR_codegen_is_off_unless_asked(self):
        '''Building a tree must write NO files unless the caller asks.

           tests/test_chair_helper.py runs a complete solve and documents that
           it leaves LaTex/ and CodeGen/ alone;  so does every structural test
           in this file.  A codegen leaf that fired by default would silently
           overwrite the repo's generated artifacts from inside the unit
           suite.'''
        fs = ' bt_assembly codegen FAIL'

        bt = build_default_bt()
        gens = [n for n in bt_nodes(bt) if isinstance(n, report_gen)]
        self.assertEqual(len(gens), 1, fs + ' (expected exactly one codegen leaf)')
        self.assertFalse(gens[0].enabled,
                         fs + ' (codegen is ON by default -- it must not be)')

        bt = build_default_bt(codegen=True)
        gens = [n for n in bt_nodes(bt) if isinstance(n, report_gen)]
        self.assertTrue(gens[0].enabled, fs + ' (codegen=True did not enable it)')

    def test_btaS_hybrid_branch_can_succeed(self):
        '''The hybrid branch must be able to SUCCEED, and must end on the solver.

           An always-FAIL leaf anywhere in the branch kills it:  the
           enclosing Priority falls through as though the branch were not
           there, so a robot the hybrid method had actually solved still gets
           nothing -- and the branch still LOOKS complete.  So what is
           asserted is that its last child is the second solver, and that no
           child of it is a leaf that cannot succeed.

           report_gen reads hybrid_source and names every artifact for the
           arm it describes, which is what makes it honest for this branch to
           report at all.'''
        fs = ' bt_assembly hybrid FAIL'

        bt = build_default_bt()
        hb = leaf(bt.root, 'Hybrid Branch')

        self.assertIs(hb.children[-1], leaf(bt.root, 'Symbolic Branch (hybrid)'),
                      fs + ' (the branch must END on the second solver -- a'
                      ' trailing leaf after it can only withhold the result)')

        kids = [type(c).__name__ for c in hb.children]
        self.assertNotIn('hybrid_stub', kids,
                         fs + ' (hybrid_stub is back in the branch)')

        #  ONE SOLVE LOOP PER BRANCH, over separate leaf sets.  The fallback
        #  branches re-solve (a simplified arm;  the same arm with one unknown
        #  declared known) with their own solver rather than hiding a second
        #  solve inside a leaf, so the tree shows it.  Counted against the
        #  Analysis selector rather than hard-coded, so adding a fourth strategy
        #  does not make this a false alarm -- what is asserted is the
        #  correspondence, and below it that no two branches share an instance.
        sel = [n for n in bt_nodes(bt)
               if isinstance(n, b3.Priority) and n.Name == 'Square Arm Methods'][0]
        #  One per square-arm method, plus one for the redundant branch:  its
        #  free-joint branch solves, and numeric_only beside it adds no loop.
        branches = [k for k in child_slots(sel) if isinstance(k, b3.BaseNode)]
        branches.append('redundant')
        loops = [n for n in bt_nodes(bt) if isinstance(n, symbolic_loop)]
        self.assertEqual(len(loops), len(branches),
                         fs + ' (expected one solve loop per branch, got %d for'
                         ' %d branches)' % (len(loops), len(branches)))
        for L in loops:
            self.assertTrue(L.max_loop > 0,
                            fs + ' ("%s" has no usable budget)' % L.Name)
            #  ON, per BH 2026-08-23:  a closed form for some of the joints
            #  is not inverse kinematics, so the solver must not report SUCCESS
            #  for it and let a report be written.  Nothing is discarded -- the
            #  solved unknowns keep their solutions and still appear in the
            #  checked-in record;  only the tree's verdict changes.  Issue4's
            #  derived arm (1 of 7) is the case that made this a live choice.
            self.assertTrue(L.require_complete,
                            fs + ' ("%s" would report a PARTIAL solve as a '
                            'success' % L.Name)
        #  distinct instances, or their blackboard state would collide
        self.assertEqual(len({id(L) for L in loops}), len(loops),
                         fs + ' (two branches share one loop INSTANCE)')

        #  every solver must start by clearing the previous solve's state
        clears = [n for n in bt_nodes(bt) if isinstance(n, clear_state)]
        self.assertEqual(len(clears), len(loops),
                         fs + ' (expected one clear_state per solver, got %d '
                         'for %d solvers)' % (len(clears), len(loops)))


    def test_btaT_pieper_geom_report_gates_nothing(self):
        '''Pieper's condition must not gate EITHER branch.

           It is sufficient for a closed form to exist and is not known to be
           necessary, so neither half of the biconditional holds:

             - its ABSENCE cannot gate the symbolic branch.  9 of the 32 robots
               have no triple and solve completely (Axtman13, Brad, DZhang,
               ICP5p5_A21, Mackler13, MiniDD, Olson13, Sims11, Wachtveitl);
               measured, gating the primary path on it takes Brad and Sims11
               from solving completely to solving nothing.
             - its PRESENCE cannot gate the hybrid branch.  ArmRobo, Panda and
               Raven-II all have qualifying triples and all solve 0 of their
               unknowns, so a hybrid branch gated on "has no triple" would
               turn away three arms whose only other answer is "unsolved"
               (BH, 2026-08-31).

           So the leaf ALWAYS RETURNS SUCCESS and ticks only for what it
           stores -- pieper_triples and the pieper_latex snapshot of
           the TRUE robot.  A leaf that cannot FAIL cannot gate anything, in
           either branch, however it is wired;  that is why it needs no
           Priority[.., Succeeder] wrapper.  What gates the hybrid branch is
           simplified_arm finding a usable candidate;  see
           TestSolver018.test_hybJ for the arm that closes it.

           AND THERE MUST BE NO INVERTER.  This was Inverter(pieper_id) -- the
           only Inverter in the tree.  The node's polarity was swapped into the
           node instead, so it answers a question rather than the negation of a
           differently-named one.  Asserting the Inverter is gone keeps it from
           creeping back.'''
        fs = ' bt_assembly pieper_geom_report gating FAIL'

        bt = build_default_bt()
        memo = {}

        sel = [n for n in bt_nodes(bt)
               if isinstance(n, b3.Priority) and n.Name == 'Square Arm Methods']
        self.assertEqual(len(sel), 1, fs + ' (no Square Arm Methods selector)')
        kids = [k for k in child_slots(sel[0]) if isinstance(k, b3.BaseNode)]
        self.assertGreaterEqual(len(kids), 2, fs + ' (a square arm needs 2 methods)')

        first = _subtree_classes(kids[0], memo)
        self.assertIn(symbolic_loop, first,
                      fs + ' (the first branch tried is not a symbolic solver)')
        self.assertNotIn(pieper_geom_report, first,
                         fs + ' (Pieper is on the PRIMARY symbolic path -- '
                         'that assumes Pieper is necessary, and it is not)')

        #  exactly one instance, NOT inverted, and inside a later branch
        found = [n for n in bt_nodes(bt) if isinstance(n, pieper_geom_report)]
        self.assertEqual(len(found), 1,
                         fs + ' (expected exactly one pieper_geom_report)')
        self.assertTrue(any(pieper_geom_report in _subtree_classes(k, memo)
                            for k in kids[1:]),
                        fs + ' (pieper_geom_report is not in a fallback branch)')

        #  AND IT MUST NOT BE ABLE TO GATE ANYTHING.  It sits bare in a
        #  b3.Sequence, which aborts on its first FAILURE, so "does not gate" is
        #  a property of the LEAF, not of the wiring:  it has to return SUCCESS
        #  for an arm that HAS a triple, for an arm that has none, and for a
        #  table it could not read at all.
        for label, bb in (('a table it cannot read', b3.Blackboard()),
                          ('an arm WITH a triple', _wristy_bb()),
                          ('an arm with NO triple', _no_triple_bb())):
            t = b3.BehaviorTree()
            t.root = found[0]
            self.assertEqual(t.tick('gating check', bb), b3.SUCCESS,
                             fs + ' (FAILURE on %s -- it sits bare in a '
                             'Sequence, so any FAILURE gates the hybrid branch, '
                             'and having a triple does not mean IKBT can solve '
                             'the arm)' % label)

        inverters = [n for n in bt_nodes(bt) if isinstance(n, b3.Inverter)]
        self.assertEqual(inverters, [],
                         fs + ' (the tree should contain no Inverter at all -- '
                         'swap a node\'s polarity instead of negating it here)')

    def test_btaU_report_gen_is_last_and_shared(self):
        '''One report generator, ticked after whichever branch solved.

           b3.Sequence aborts on FAILURE, so a solve that got nowhere never
           reaches it and no empty report is written.'''
        fs = ' bt_assembly report_gen FAIL'
        bt = build_default_bt()

        gens = [n for n in bt_nodes(bt) if isinstance(n, report_gen)]
        self.assertEqual(len(gens), 1,
                         fs + ' (expected exactly ONE report generator, not one '
                         'per branch)')

        root = bt.root
        self.assertTrue(isinstance(root, SEQUENCE_TYPES),
                        fs + ' (root must be Sequence[..., analysis, report_gen])')
        kids = [k for k in child_slots(root) if isinstance(k, b3.BaseNode)]
        self.assertIs(kids[-1], gens[0],
                      fs + ' (report_gen must be the LAST child of the root)')

        #  it must be reachable from BOTH branches, i.e. outside the Priority
        memo = {}
        for node, path in walk_bt(root):
            if isinstance(node, b3.Priority) and node.Name == 'Analysis':
                self.assertNotIn(report_gen, _subtree_classes(node, memo),
                                 fs + ' (report_gen is inside a branch)')


    def test_btaW_rank_gate_heads_the_tree(self):
        '''subspace_rank, then load_kinematics, head the root, and every
           branch of Analysis is admitted by is_square or is_redundant.

           The gate needs only the DH table, so it goes before the FK, which
           is when a user who typed a redundant DH table by mistake wants to
           hear about it (redundancy_design.md §3.3).  A branch with no
           condition would hand a redundant arm to a solver that misreads it.'''
        fs = ' bt_assembly rank gate FAIL'
        bt = build_default_bt()
        kids = [k for k in child_slots(bt.root) if isinstance(k, b3.BaseNode)]
        self.assertIsInstance(kids[0], subspace_rank,
                              fs + ' (subspace_rank is not the first child)')
        self.assertIsInstance(kids[1], load_kinematics,
                              fs + ' (load_kinematics does not follow it)')
        sel = [n for n in bt_nodes(bt)
               if isinstance(n, b3.Priority) and n.Name == 'Analysis'][0]
        branches = [k for k in child_slots(sel) if isinstance(k, b3.BaseNode)]
        for b in branches:
            first = child_slots(b)[0] if isinstance(b, SEQUENCE_TYPES) else None
            self.assertIsInstance(first, (is_square, is_redundant),
                                  fs + ' (branch "%s" is not admitted by '
                                  'is_square or is_redundant)' % b.Name)
        firsts = sorted(type(child_slots(b)[0]).__name__ for b in branches)
        self.assertEqual(firsts, ['is_redundant', 'is_square'],
                         fs + ' (expected one redundant and one square branch,'
                         ' each checked once)')

    def test_btaV_simplified_arm_is_the_gate(self):
        '''simplified_arm must sit inside the hybrid branch, sequenced AFTER
           pieper_geom_report, and must not be reachable from the symbolic branch.

           It IS the hybrid branch's gate now (pieper_geom_report cannot FAIL),
           and it must still run second, because it reads pieper_triples and
           refuses on None, meaning the DH analysis did not run -- the only thing left between an
           unparseable table and a derived robot describing nothing.

           Ranking simplifications costs a couple of seconds of joint-space
           sampling per arm.  On the symbolic path that is pure waste, and worse,
           a simplification chosen for an arm that solved exactly would be a
           standing invitation to use it.'''
        fs = ' bt_assembly simplified_arm placement FAIL'

        bt = build_default_bt()
        memo = {}

        arms = [n for n in bt_nodes(bt) if isinstance(n, simplified_arm)]
        self.assertEqual(len(arms), 1, fs + ' (expected exactly one)')

        #  it must not be on the PRIMARY symbolic path (see the docstring)
        sel = [n for n in bt_nodes(bt)
               if isinstance(n, b3.Priority) and n.Name == 'Square Arm Methods'][0]
        kids = [k for k in child_slots(sel) if isinstance(k, b3.BaseNode)]
        self.assertNotIn(simplified_arm, _subtree_classes(kids[0], memo),
                         fs + ' (simplified_arm is on the primary symbolic path)')

        #  it must share a Sequence with the Pieper gate, and come after it
        placed = False
        for node, path in walk_bt(bt.root):
            if not isinstance(node, SEQUENCE_TYPES):
                continue
            kids = [k for k in child_slots(node) if isinstance(k, b3.BaseNode)]
            sets = [_subtree_classes(k, memo) for k in kids]
            gi = next((i for i, st in enumerate(sets)
                       if pieper_geom_report in st), None)
            ai = next((i for i, st in enumerate(sets) if simplified_arm in st), None)
            #  gi == ai means both are inside the SAME child subtree, so this
            #  Sequence is not the node that orders them -- only the Sequence
            #  that holds them in separate slots decides who ticks first.
            if gi is not None and ai is not None and gi != ai:
                self.assertLess(gi, ai,
                                fs + ' (simplified_arm runs BEFORE '
                                'pieper_geom_report in "%s", so pieper_triples '
                                'is not set yet)' % node.Name)
                placed = True
        self.assertTrue(placed,
                        fs + ' (simplified_arm does not share a Sequence with '
                        'pieper_geom_report -- pieper_triples would never be set)')


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver013)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == "__main__":
    run_test()
