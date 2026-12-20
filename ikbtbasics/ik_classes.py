#!/usr/bin/python
#
#     Inverse Kinematics Classes
#

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
# IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import sympy as sp
import shutil as sh
import os as os
import copy
#import numpy as np
import ikbtbasics.pykinsym as pks
import re
import ikbtbasics.solutionGraphV3 as sg
import sys as sys
import b3 as b3          # behavior trees
import pickle
from ikbtfunctions.helperfunctions import *
import ikbtfunctions.graph2latex as gl
import ikbtbasics.kin_cl as kc

# generic variables for any manipulator
((th_1, th_2, th_3, th_4, th_5, th_6)) = sp.symbols(('th_1', 'th_2', 'th_3', 'th_4', 'th_5', 'th_6'))
((d_1, d_2, d_3, d_4, d_5, d_6)) = sp.symbols(('d_1', 'd_2', 'd_3', 'd_4', 'd_5', 'd_6'))
((h,l_0, l_1, l_2, l_3, l_4, l_5, l_6)) = sp.symbols(('h','l_0', 'l_1', 'l_2', 'l_3', 'l_4', 'l_5', 'l_6'))
((a_2, a_3)) = sp.symbols(('a_2', 'a_3'))
sp.var('l_5 l_6')
sp.var('th_12, th_23, th_34, th_45, th_56')
sp.var('th_123,th_234,th_345,th_456')
sp.var('c_12 s_12 c_23 s_23 c_34 s_34 c_45 s_45 c_56 s_56 c_13 s_13')
sp.var('x')  # super generic place holder
soa_vars = [th_12, th_23, th_34, th_45, th_56]  # a list of the sum-of-angles variables

soa_expansions= {}
soa_expansions[th_12] = th_1 + th_2
soa_expansions[th_23] = th_2 + th_3
soa_expansions[th_34] = th_3 + th_4
soa_expansions[th_45] = th_4 + th_5
soa_expansions[th_56] = th_5 + th_6
soa_expansions[th_123] = th_1 + th_2 + th_3
soa_expansions[th_234] = th_2 + th_3 + th_4
soa_expansions[th_345] = th_3 + th_4 + th_5
soa_expansions[th_456] = th_4 + th_5 + th_6

pprotocol = 2
#
#   retrieve forward kinematics from a pickle file if it exists.
#      if it doesn't, compute the FK and store it in a pickle file.
def kinematics_pickle(rname, dh, constants, pvals, vv, unks,
                      pickle_dir='fk_eqns/'):
    """The mechanism, Robot and (extended) unknown list for `rname`, from the
       FK cache when there is a usable one and from scratch when there is not.

       pickle_dir -- where the cache lives.  A PARAMETER so that the COLD path
       can be exercised without touching the repo's fk_eqns/:  point it at a
       tempfile.TemporaryDirectory() and the first call computes, the second
       loads.  That path -- forward_kinematics() and the sum-of-angles scan --
       is otherwise never run by the unit suite, because the suite always finds
       a warm cache, and a bug that only a cold cache reaches went unnoticed for
       exactly that reason (2026-09-27).  See TestSolver030.
    """

    if not os.path.isdir(pickle_dir):  # if this doesn't exist, create it.
        print('Creating a new pickle directory: ./'+pickle_dir)
        os.mkdir(pickle_dir)

    name = pickle_dir + rname + '_pickle.p'

    print('kinematics pickle: trying to open ', name,' in ', os.getcwd())

    #
    #  A pickle is USED only if it loads and its DH table still matches;
    #  otherwise we recompute and overwrite.
    m = R = unknowns = None

    if os.path.isfile(name):
        try:
            with open(name, 'rb') as pick:
                print('Trying to read pre-computed forward kinematics from '+name)
                [m, R, unknowns] = pickle.load(pick)
                print('Successfully read pre-computed forward kinematics')
                print('pickle contained ', len(unknowns), ' unknowns')
        except Exception as e:
            #  truncated, written by another sympy version, half-written by an
            #  interrupted run ... all the same answer: recompute.
            print('   Could not read '+name+' ('+type(e).__name__+': '+str(e)+')')
            m = R = unknowns = None

        if m is not None and not dh_tables_match(getattr(m, 'DH', None), dh):
            print('   Cached DH table differs from the current one -- recomputing.')
            m = R = unknowns = None

        #  The same DH table with a different vv (a joint changed between
        #  rotary and prismatic) is a different arm:  its joint variables differ.
        if m is not None and list(getattr(m, 'vv', [])) != list(vv):
            print('   Cached vv (rotary/prismatic joints) differs from the current one -- recomputing.')
            m = R = unknowns = None

        #  A pickle written before mechanism.ndof existed carries no joint
        #  count, and unpickling does not call __init__, so it never would.
        #  Every consumer reads M.ndof, so treat its absence as staleness --
        #  the DH check above self-heals the same way, and it means nobody
        #  has to be told to delete their fk_eqns/ by hand.
        if m is not None and getattr(m, 'ndof', None) is None:
            print('   Cached mechanism predates M.ndof -- recomputing.')
            m = R = unknowns = None

        #  A pickle written before S6 has no row count N or split table.  Every
        #  such pickle is a 6-row arm, and its equations were built the same
        #  way, so fill them in rather than recompute.
        if m is not None and getattr(m, 'N', None) is None:
            m.N = m.DH.shape[0]
            m.splits = kc.meqn_splits(m.N)

        #  invariant_gen's sp.simplify work, done once and kept in the
        #  pickle.  An older pickle without it is fine otherwise, so it is
        #  completed here and rewritten -- R is still pristine at this point --
        #  rather than discarded and recomputed from scratch.
        if m is not None and not simplify_cache_current(R):
            print('   Cached Robot has no current simplify_cache -- adding it (once).')
            attach_simplify_cache(R, unknowns)
            with open(name, 'wb') as pf:
                pickle.dump([m, R, unknowns], pf, protocol=pprotocol)

        if m is not None:
            #  pvals never enter the symbolic FK (the subs() branch in
            #  forward_kinematics() is dead code), so a pvals-only edit does not
            #  justify a recompute -- but the cached mechanism must not go on
            #  serving stale numbers either.  update(), NOT assignment:
            #  forward_kinematics() adds ca_i/sa_i entries of its own for robots
            #  whose alpha is not a multiple of pi/2, and those must survive.
            if getattr(m, 'pvals', None) is None:
                m.pvals = dict(pvals)
            else:
                m.pvals.update(pvals)

    if m is None:
        # set up mechanism object instance
        m = kc.mechanism(dh, constants, vv)
        m.pvals = pvals  # store numerical values of parameters
        print('No usable stored pickle file: ', name)
        print("Starting Forward Kinematics")
        m.forward_kinematics()
        print("Completed Forward Kinematics")
        print('Starting Sum of Angles scan (slow!)')

        # set up Robot Object instance
        R = Robot(m, rname)              # set up IK structs etc
        R.scan_for_equations(unks)       # generate equation lists

        R.sum_of_angles_transform(unks)  # find sum of angles
        #  The DH table says where sums must be (parallel axes), so check what
        #  sp.simplify found against it.  A warning only:  a solve may still
        #  succeed without a sum, and reporting must never break the load.
        try:
            from ikbtbasics.dh_analysis import parallel_runs, angle_sum_check
            runs = parallel_runs(dh, pvals, vv, m.ndof)
            found = {str(v.n) for v in unks if v.n > 9}
            for line in angle_sum_check(runs, found):
                print('   WARNING (sums of angles): ' + line, flush=True)
        except Exception as e:
            print(f'   sums of angles not checked -- {type(e).__name__}: {e}', flush=True)

        #  Store once BEFORE the invariant simplification, which on a 7-joint
        #  arm takes hours:  a run stopped there keeps its FK and sum-of-angles
        #  scan, and the next load completes the simplification (above).
        print(' Storing kinematics pickle (before simplifying) for ' + rname, flush=True)
        with open(name, 'wb') as pf:
            pickle.dump([m, R, unks], pf, protocol=pprotocol)
        attach_simplify_cache(R, unks)

        print(' Storing kinematics pickle for '+rname + '('+name+')')
        with open(name,'wb') as pf:
            pickle.dump( [m, R, unks], pf, protocol=pprotocol)
        unknowns = unks    # be sure to return updated unknown list (including SOAs)

    #  Seed the in-process cache, so invariant_gen finds its work done.
    from ikbtleaves import invariant_gen as ig
    if simplify_cache_current(R):
        ig._SIMPLIFIED.update(R.simplify_cache)

    return [m,R,unknowns]


def attach_simplify_cache(R, unknowns):
    '''Store invariant_gen's simplifications on R (so they are pickled with
       it) and seed the in-process cache from them.'''
    from ikbtleaves import invariant_gen as ig    # here:  ig imports this module
    print('Simplifying kinematic invariants (once per robot, slow) ...')
    R.simplify_cache = ig.precompute_simplifications(R, unknowns)
    R.simplify_cache_version = ig.SIMPLIFY_VERSION


def simplify_cache_current(R):
    '''True if R carries a simplify_cache computed the way simplify_cached()
       computes today.'''
    from ikbtleaves import invariant_gen as ig
    return (getattr(R, 'simplify_cache', None) is not None and
            getattr(R, 'simplify_cache_version', None) == ig.SIMPLIFY_VERSION)


def dh_tables_match(dh1, dh2):
    '''True when two DH tables are structurally identical.

       Structural (sympy `!=`) comparison, not sp.simplify: it is called on
       every load, and two tables that differ only by an unsimplified form are
       cheap to recompute and vanishingly rare in a hand-written table.'''

    if dh1 is None or dh2 is None:
        return False
    if dh1.shape[0] != dh2.shape[0]:
        return False
    for r in range(0, dh1.shape[0]):
        for c in [0, 1, 2, 3]:
            if dh1[r, c] != dh2[r, c]:
                return False
    return True


def check_the_pickle(dh1, dh2):
    '''Warn if two DH tables differ.  Returns True when they match.

       Advisory only:  kinematics_pickle() recomputes a mismatched pickle by
       itself, so this should never fire from the normal load path.'''

    if dh_tables_match(dh1, dh2):
        return True

    print('''\n\n -----------------------------------------------------
                    DH parameters Differ
             (kinematics_pickle() recomputes.
  -----------------------------------------------------
  ''')
    return False

##############################################################################33
#
#     Robot Class

#  Class to contain all robot info
class EqnRecord:
    '''One equation in a Robot's equation registry (see Robot.eqn_id).'''
    def __init__(self, eid, eqn):
        self.eid = eid        # 'E7':  its label in the long report
        self.eqn = eqn        # kequation, in the form it was first met
        self.origins = []     # (k, i, j):  element (i, j) of matrix equation k
        self.how = None       # how a DERIVED equation was obtained
        self.meqn = None      # the matrix equation it was derived from, if one
        self.parents = []     # eids of the equations it was derived from


class Robot:
    def __init__(self, Mech=None, name="*Unnamed*"):
        self.name = name
        # the following data pertain to the solution tree for this Robot
        self.solveN = 0   # index of current solution in solving sequence
        self.params = []  # constant dh params such as l_4 etc.
        self.FinalEqnMatrix = []   # will contain a kequation for each unk and each version
        self.nversions = 0   # will have the number of rows in FinalEqnMatrix


        #
        #   "notations" means specifically labeled solution variables such as
        #          th_1s2  (theta-1, solution 2)
        #
        #   "notations" are deprecated in V3 solution set solver method
        #   TODO: ablation test some of these outdated class members

        self.notation_graph_edges = set() #solution edges between nodes notation graph
        self.solution_nodes = []  #   by solve order
        self.notation_collections = [] #solution notations divided into subgroups
        self.min_index = 0
        self.max_index = 0

        # Forward Kinematics Results
        # mequation_list:        all the 4x4 Matrix FK equations
        self.mequation_list = []
        # kequation_aux_list:    sum of angle eqns such as eg th_23 = th_2+th_3
        self.kequation_aux_list = []
        # To add a kequation, use R.kequation_aux_list.append(neweqn)

        if(Mech != None):    # in testing situations we only need a "Robot" to keep track of solutions above
            self.Mech = Mech

            self.min_index = 0  # start DOF of the current chain
                                #  min_index starts at 0 for ALL manips.
            #  max index == index of highest unsolved link variable
            #  define indices for DH table
            d = 2      # joint offset DH param index
            th = 3     # joint angle DH param index
            self.max_index = -99
            assert (self.Mech.DH[0,d]!=0 or self.Mech.DH[0,th] != 0), "You do not have a variable in first DH row!"
            for i in range(Mech.DH.shape[0]-1, 0, -1):   # last row first
                if(self.Mech.DH[i,d]!=0 or self.Mech.DH[i,th] != 0):
                    self.max_index = i  # end DOF of the current chain
                    break
            assert (self.max_index > 0), "Couldn't find mechanism index"
            #
            #  build up the equations to solve:
            self.mequation_list = Mech.get_mequation_set()  # all the Matrix FK equations
            print('ik_classes: length Robot.mequation_list: ', len(self.mequation_list))

    #   *********  new fcn for final soln versions
    #  generate the final list of versions for this unknown
    #
    # class Robot
    def make_LHS_versions(self):
        #  Rebuild from scratch:  this appends to FinalEqnMatrix and
        #  increments nversions, so without the reset a second call would
        #  double both.
        self.FinalEqnMatrix = []
        self.nversions = 0

        nvers = len(self.solListMatrix)  # n versions
        nunks = len(self.solListMatrix[0])  # n solved unknowns (cols)
        for row in range(nvers): # go through versions
            #  Map every solved variable's BASE symbol (th_1) to the VERSION
            #  symbol this row uses (th_1v5).  A solution expression names its
            #  dependencies by base name, so this is what ties a row together
            #  into one consistent branch.  Keys are Symbols, not strings.
            subdict = {}
            for col, n in enumerate(self.solution_nodes):
                subdict[sp.Symbol(n.unknown.name)] = \
                    sp.Symbol(self.solListMatrix[row][col])

            eqns_row = []
            for col in range(nunks): # go through unks in solution order
                u = self.solution_nodes[col].unknown
                LHS = sp.var(self.solListMatrix[row][col])   # this row's version name
                #  WHICH solution of u this row uses -- recorded by
                #  create_solution_set(), not guessed from row % nsolutions.
                sidx = self.solIdxMatrix[row][col]
                thisSol = u.solutions[sidx]
                #  The atan2s that need a consistency check (symbolic path
                #  only;  ikbtfunctions/atan2_check.py, set by emit_outputs).
                chk = getattr(self, 'atan2_checks', {}).get((u.name, sidx))
                if chk:
                    thisSol = thisSol.xreplace(chk)
                RHS = thisSol.subs(subdict) # substitute versions for this row
                thiseqn = kc.kequation(LHS,RHS)
                eqns_row.append(thiseqn)
            self.FinalEqnMatrix.append(eqns_row)
            self.nversions += 1


    #
    #  generate the solution vectors for the robot
    #     first as a list of lists, convert to set of tuples for compatibilty w/ V2
    #
    #class Robot
    def create_solution_set(self):
        # go through nodes in solution order
        solListMatrix = []  # a matrix, each row is a set of versions forming a solution

        #  WHICH SOLUTION each row uses, for each unknown.  Same shape as
        #  solListMatrix.  "Solution identification matrix"
        solIdxMatrix = []

        for node in self.solution_nodes:
            u = node.unknown
            u_nsols = u.nsolutions

            #  block = the rows already in the matrix, i.e. the combinations of
            #  the unknowns added BEFORE this one.  Read once, and never re-read
            #  from len(solListMatrix):  the matrix grows below, and the loops
            #  need the count from before it grew.  (Using the growing length as
            #  a loop bound is what made the rows ragged and crashed
            #  make_LHS_versions() with an IndexError.)
            block = len(solListMatrix)

            if block == 0:
                #  First unknown:  it IS the matrix, one row per version.
                i = 0
                while i < u.nversions:
                    vname = u.name + 'v' + str(i+1)   # versions start at 1
                    u.LHSversionNames.append(vname)
                    solListMatrix.append([vname])
                    solIdxMatrix.append([i % u_nsols])
                    i += 1
                continue

            #  Every existing row has to be paired with EVERY solution of this
            #  unknown, so replicate the block once per additional solution:
            #  u_nsols blocks of `block` rows each.  (The copy is reversed only
            #  to preserve the row order this has always produced.  Both
            #  matrices are extended together, so a row and its solution-index
            #  row stay in step whatever the permutation.)
            k = 1
            while k < u_nsols:
                solListMatrix += copy.deepcopy(solListMatrix[:block])[::-1]
                solIdxMatrix  += copy.deepcopy(solIdxMatrix[:block])[::-1]
                k += 1
            assert len(solListMatrix) == block * u_nsols, \
                   'create_solution_set: row replication is wrong'

            #  Add this unknown's column over ALL rows, the replicated ones
            #  included.  Row i sits in block i // block, and that block number
            #  IS the index of the solution this row uses -- which is the whole
            #  reason `block` is held constant.
            i = 0
            while i < len(solListMatrix):
                vname = u.name + 'v' + str(i+1)
                u.LHSversionNames.append(vname)
                solListMatrix[i].append(vname)
                solIdxMatrix[i].append(i // block)
                i += 1
        print('====== SOLUTION LIST COMPLETED: ================')

        self.solListMatrix = solListMatrix  # soltions in list-of-lists form (nversions rows by nunknowns colums)
        self.solIdxMatrix = solIdxMatrix    # which solution of each unknown each row uses
        self.solutionSet = set()            # solutions as a set of tuples (v2 output compatibility)

        for row in solListMatrix:
            print(row)
        #
        #   code/Latex generaters want a set of tuples(!)
        #
            self.solutionSet.add(tuple(row))

        print('======  SOLUTION LIST IS Set of tuples: self.solutionSet ==============')

        return

    #
    #   The key that decides whether two equations in a list are the same.
    #   It collapses SIGN duplicates, and nothing else.
    #
    #   `kequation` equality compares the LHS/RHS split, so it sees
    #
    #        -Px*sin(th_1) + Py*cos(th_1) = 0
    #         Px*sin(th_1) - Py*cos(th_1) = 0        <- SAME statement, negated
    #
    #   as two different equations.  These are common, and they make a pair of
    #   equations look independent when the pair carries no extra information.
    #
    #   NOT kequation.__eq__ (asked and answered, BH 2026-09-27).  Two
    #   callers need __eq__ to stay exact STRUCTURAL equality:
    #   two_eqn_m7.simu_id screens its candidate list with
    #   `if e_flat not in eqn_list`, and the solver leaves match with
    #   sp.Wild.  Collapsing sign there would make equality mean one thing to
    #   the scan and another to the matchers.  It belongs here, at the scan,
    #   which is the only place that wants it.
    #
    #   DO NOT extend this to collapse a re-split of the same statement, i.e.
    #
    #        -Px*sin(th_1) + Py*cos(th_1)     = d_3
    #        -Px*sin(th_1) + Py*cos(th_1)-d_3 = 0
    #
    #   Those are mathematically identical but NOT interchangeable:  the
    #   solvers are sp.Wild structural matchers, and a pattern that fits one
    #   split does not fit the other.
    #
    @staticmethod
    def eqn_key(e):
        L, R = sp.expand(e.LHS), sp.expand(e.RHS)
        if L - R == 0:
            return None          # 0 == 0 states nothing;  caller should drop it
        pos = '%s|%s' % (L, R)
        neg = '%s|%s' % (sp.expand(-L), sp.expand(-R))
        return min(pos, neg)

    #
    #   THE EQUATION REGISTRY -- where each equation a solver used came from,
    #   for the long report (ikSolver.py --long).
    #
    #   KEYED BY CONTENT, not by object.  scan_for_equations() and updateL
    #   rebuild every kequation on every pass, so an attribute on the object
    #   would have to be copied by hand through each rebuild.  A key computed
    #   from the equation finds it again whatever object it arrives in, and
    #   whichever way round a solver wrote it:  expand(LHS - RHS), sign
    #   ignored.  Unlike eqn_key(), a re-split of the same statement IS the
    #   same equation here -- provenance is about what was stated, not about
    #   which sp.Wild pattern fits it.
    #
    #   LAZY.  Nothing is looked up during a solve:  set_solved() keeps the
    #   kequation objects, and an id is assigned the first time the report
    #   asks for one.  So the ids (E1, E2, ...) number the equations in the
    #   order the report shows them;  a solve without --long pays only one
    #   expand per equation a transform makes.
    #   Transforms that make a new equation say how with register(), which
    #   only notes it until it is asked for.
    #
    #   NOT PICKLED (__getstate__):  it is rebuilt on every solve, so a cached
    #   Robot can never carry a stale one.
    #
    @staticmethod
    def content_key(e):
        d = sp.expand(e.LHS - e.RHS)
        if d == 0:
            return None
        return min(str(d), str(-d))

    def __getstate__(self):
        state = self.__dict__.copy()
        for k in ('eqn_records', 'eqn_ids', 'eqn_pending', 'meqn_index'):
            state.pop(k, None)
        return state

    def _registry(self):
        if 'eqn_records' not in self.__dict__:
            self.eqn_records = {}     # eid -> EqnRecord
            self.eqn_ids = {}         # content key -> eid
            self.eqn_pending = {}     # content key -> register() arguments
            self.meqn_index = None    # content key -> [(k, i, j), ...]

    def meqn_elements(self):
        '''Every element of every matrix equation, by content key.  Rebuilt
           when a transform rewrites an element (forget_meqn_index()).'''
        self._registry()
        if self.meqn_index is None:
            idx = {}
            for k, Meq in enumerate(self.mequation_list):
                for i in range(3):
                    for j in range(4):
                        key = self.content_key(kc.kequation(Meq.Td[i, j], Meq.Ts[i, j]))
                        if key is not None:
                            idx.setdefault(key, []).append((k, i, j))
            self.meqn_index = idx
        return self.meqn_index

    def forget_meqn_index(self):
        self._registry()
        self.meqn_index = None

    def register(self, e, how=None, parents=(), meqn=None, origin=None,
                 rewrites=False):
        '''Note where e came from:  derived by `how` from the kequations
           `parents` and/or matrix equation `meqn`, or -- origin=(k, i, j) --
           element (i, j) of matrix equation k, for an element that is about
           to be rewritten.  rewrites=True:  e has REPLACED an element, so
           being an element is not its explanation.  First word wins;  nothing
           is resolved until eqn_id() asks.'''
        key = self.content_key(e)
        if key is None:
            return
        self._registry()
        if key not in self.eqn_ids and key not in self.eqn_pending:
            self.eqn_pending[key] = (e, how, list(parents), meqn, origin,
                                     rewrites)

    def eqn_record(self, e):
        '''The EqnRecord of equation e (None for 0 = 0).'''
        eid = self.eqn_id(e)
        return None if eid is None else self.eqn_records[eid]

    def eqn_id(self, e):
        '''The id of equation e, giving it one if it has none yet.  None for
           an equation that states nothing (0 = 0).'''
        key = self.content_key(e)
        if key is None:
            return None
        self._registry()
        if key in self.eqn_ids:
            return self.eqn_ids[key]

        def new_record(eqn):
            eid = 'E' + str(len(self.eqn_records) + 1)
            rec = EqnRecord(eid, eqn)
            self.eqn_records[eid] = rec
            self.eqn_ids[key] = eid
            return rec

        #  An element of a matrix equation is the best explanation there is,
        #  so it wins over anything a transform said about the same equation.
        pend = self.eqn_pending.get(key)
        hits = self.meqn_elements().get(key)
        if hits and not (pend and pend[5]):
            k, i, j = hits[0]
            Meq = self.mequation_list[k]
            rec = new_record(kc.kequation(Meq.Td[i, j], Meq.Ts[i, j]))
            rec.origins = list(hits)
            return rec.eid

        if pend:
            eqn, how, parents, meqn, origin, _ = self.eqn_pending.pop(key)
            pids = [self.eqn_id(p) for p in parents]   # parents numbered first
            rec = new_record(eqn)
            rec.how, rec.meqn = how, meqn
            rec.parents = [p for p in pids if p is not None]
            if origin is not None:
                rec.origins = [origin]
            return rec.eid

        #  Nobody registered it.  The sum-of-angles definitions are made when
        #  the FK is cached, so they are recognised by their form (th_23 =
        #  th_2 + th_3), in the shape the aux list holds them.  Anything else
        #  is left with no origin, which the report says.
        eqn = next((a for a in self.kequation_aux_list
                    if self.content_key(a) == key), e)
        rec = new_record(eqn)
        if (isinstance(eqn.LHS, sp.Symbol) and eqn.RHS.is_Add
                and not eqn.RHS.atoms(sp.Function)):
            rec.how = 'sum-of-angles definition'
        return rec.eid

    # get lists of unsolved equations having 1, 2, and 3-or-more unks
    #
    def scan_for_equations(self,variables):
        self.l1 = [] # equations with one unk nown (if any)
        self.l2 = [] # equations with two unknowns
        self.l3p = [] # 3 OR MORE unknowns
        sp.var('x')  #this will be used to generate 'algebraic zero'
        elist = self.mequation_list
        assert (len(elist) > 0), '  not enough equations '

        def keep(e, lst):
            lst.append(e)          # duplicates are removed after erank()

        for eqn in elist:
            lhs = eqn.Td   #4x4 matrix
            rhs = eqn.Ts  #4x4 matrix
            for i in [0,1,2,3]:
                for j in range(0,4):
                    lh1x1 = lhs[i,j]
                    rh1x1 = rhs[i,j]
                    n = count_unknowns(variables, lh1x1) + count_unknowns(variables, rh1x1)
                    e1 = kc.kequation(lh1x1, rh1x1)
                    if(n==1):
                        keep(e1, self.l1)
                    if(n==2):
                        keep(e1, self.l2)
                    if(n > 2):
                        keep(e1, self.l3p)
        #Process the SOA equations
        for e in self.kequation_aux_list:
            lhs = e.LHS
            rhs = e.RHS
            n = count_unknowns(variables, lhs) + count_unknowns(variables, rhs)
            if(n==1):
                keep(kc.kequation(lhs, rhs), self.l1)  # change from 0, rhs-lhs !!  ************
            if(n==2):
                keep(kc.kequation(lhs, rhs), self.l2)

        self.l1 = erank(self.l1) # sort the equations so solvers get preferred eqns first
        self.l2 = erank(self.l2)
        self.l3p = erank(self.l3p)

        #  Remove duplicates AFTER erank, not before.
        #
        #  One set of keys covers all three lists:  an equation's unknown
        #  count puts it in exactly one list, so the same key appearing
        #  anywhere else is a duplicate.
        seen = set()

        def drop_duplicates(lst):
            out = []
            for e in lst:
                k = Robot.eqn_key(e)
                if k is None or k in seen:  # vacuous, or a restatement
                    continue
                seen.add(k)
                out.append(e)
            return out

        self.l1  = drop_duplicates(self.l1)
        self.l2  = drop_duplicates(self.l2)
        self.l3p = drop_duplicates(self.l3p)

        return [self.l1, self.l2, self.l3p]
        #end of scan_for_eqns

#
#  Testing use only:
#   Get equation lists from just a matrix equation
#     (this is used when generating tests NOT from DH params)
#
    def scan_Mequation(self,Meqn,variables):
        self.l1 = []
        self.l2 = []
        self.l3p = []
        for eqn in Meqn.get_kequation_list():
            lh1x1 = eqn.LHS
            rh1x1 = eqn.RHS
            n = count_unknowns(variables, lh1x1) + count_unknowns(variables, rh1x1)
            e1 = eqn
            if(n==1):
                if e1 not in self.l1:
                    self.l1.append(e1)
            if(n==2):
                if e1 not in self.l2:
                    self.l2.append(e1)
            if(n > 2):
                if e1 not in self.l3p:
                    self.l3p.append(e1)
        self.l1 = erank(self.l1) # sort the equations so solvers get preferred eqns first
        self.l2 = erank(self.l2)
        self.l3p = erank(self.l3p)
        return [self.l1, self.l2, self.l3p]


    #
    # identify sum of angles terms and transform them to new variable
    #
    def sum_of_angles_transform(self,variables):
        print('Starting sum-of-angles scan. Please be patient')
        unkn_sums_sym = set() #keep track of joint variable symbols

        #k = equation number
        #i = row, j=col
        nits = len(self.mequation_list) * 3 * 4 # total number of equations
        barlen = nits/2
        it_number = 0
        for k in range(0,len(self.mequation_list)):  # contains duplicates
            Meq = self.mequation_list[k]  # get next matrix equation
            for i in [0,1,2]:   # only first three rows are interesting
                for j in [0,1,2,3]:  # but check all 4 columns
                    it_number += 1
                    prog_bar(it_number, nits, barlen, 'Sum of Angles')
                    # simplify with lasting effect (note: try sp.trigsimp() for faster????)
                    Meq.Ts[i,j] = sp.simplify(Meq.Ts[i,j])  # simplify should catch c1s2+s1c2 etc. (RHS)
                    Meq.Td[i,j] = sp.simplify(Meq.Td[i,j])  # simplify should catch c1s2+s1c2 etc. (LHS)

                    lhs = Meq.Td[i,j]
                    rhs = Meq.Ts[i,j]


                    # simplify LHS

                    lhs, newj, newe = sum_of_angles_sub(self, lhs, variables)

                    if newj:
                        variables.append(newj)
                    if newe:
                        self.kequation_aux_list.append(newe)

                    # simplify RHS
                    rhs, newj, newe= sum_of_angles_sub(self, rhs, variables)

                    Meq.Td[i,j] = lhs
                    Meq.Ts[i,j] = rhs

        prog_bar(-1,100,100, '')  # clear the progress bar
        print('Completed sum-of-angles scan.')

##############################   end of Robot class ###############################

##################
#
#   substitute th_23 for th_2+th_3 etc.
#

def _angle_sums(expr, variables):
    """{argument: index string} for every sin or cos in expr whose argument
       is a plain sum of two or more joint variables, e.g.
       sin(th_2 + th_3 + th_4) -> {th_2 + th_3 + th_4: '234'}.

       The index string lists the chain positions of the joints in the sum,
       in order;  a term that is itself a sum-of-angles variable contributes
       its own indices (th_1 + th_23 -> '123').  An argument with anything
       else in it (a constant offset, a coefficient, a difference) is not a
       sum of angles and is left out."""
    known = {v.symbol: v for v in variables}
    out = {}
    for f in expr.atoms(sp.sin, sp.cos):
        arg = f.args[0]
        if not arg.is_Add or not all(t in known for t in arg.args):
            continue
        digits = []
        for t in arg.args:
            n = get_variable_index(variables, t)     # raises if n is unset
            digits += list(str(n))
        out[arg] = ''.join(sorted(digits))
    return out


def sum_of_angles_sub(R, expr, variables):
    """Replace each sum of joint angles inside a sin or cos by one new
       variable:  sin(th_2 + th_3) -> sin(th_23), of any length
       (Planar4R's sin(th_1 + th_2 + th_3 + th_4) -> sin(th_1234)).

       A new sum-of-angles variable is appended to `variables` (an unknown
       whose n is its index string read as a number, 23 or 1234), and its
       definition, e.g. th_23 = th_2 + th_3, to R.kequation_aux_list.

       The longest sum is replaced first, and the sums are found again after
       each replacement.  Otherwise replacing th_3 + th_4 inside
       th_2 + th_3 + th_4 would leave th_2 + th_34 where th_234 belongs.

       Returns (expr, newjoint, neweqn):  the rewritten expression, and the
       last new unknown and definition this call created (None if none)."""
    newjoint = None
    neweqn = None
    while True:
        sums = _angle_sums(expr, variables)
        if not sums:
            return (expr, newjoint, neweqn)
        arg, ni = max(sums.items(), key=lambda kv: (len(kv[1]), kv[1]))
        th_new = None
        for v in variables:
            if v.n == int(ni):             # already defined, e.g. th_23
                th_new = v.symbol
        if th_new is None:
            th_new = sp.Symbol('th_' + ni)
            newjoint = kc.unknown(th_new)
            newjoint.n = int(ni)
            newjoint.solved = False
            variables.append(newjoint)
            neweqn = kc.kequation(th_new, arg)
            R.kequation_aux_list.append(neweqn)
            print(f"sum_of_angles_sub: new sum-of-angles variable {th_new} = {arg}")
        #  Replace the argument only where it is the whole argument of a sin
        #  or cos, not as part of a longer sum.
        expr = expr.xreplace({f: f.func(th_new) for f in expr.atoms(sp.sin, sp.cos)
                              if f.args[0] == arg})


#  Chain position of `symb` among the joint variables.
#
#  The n == 0 guard fires for real:  unknown.n defaults to 0 meaning UNSET, and
#  a caller that numbers its unknowns from 0 hands the first one that same 0.
#  x2y2_transform's self-test did exactly that, and it went unnoticed because
#  only a COLD pickle reaches the sum-of-angles scan that calls this.
#  (Diagnosed 2026-09-27.)
def get_variable_index(vars, symb):
    for v in vars:
        if v.n == 0:
            #  RAISE, do not quit().  This runs inside the sum-of-angles scan,
            #  which runs inside kinematics_pickle, which runs inside a BT leaf
            #  -- and quit() there took down the whole process, including a
            #  full test run.  check_the_pickle() was de-quit()ed for exactly
            #  this reason;  robot_tests still carries a handler for
            #  'SystemExit -- a quit() somewhere in the error handling'.  A ValueError is
            #  caught by the leaves' own handlers and reported.
            raise ValueError(
                'get_variable_index: unknown %s has n == 0, which means UNSET. '
                'Every unknown needs its 1-based chain position;  any list '
                'built outside robot_params() must go through '
                'ik_robots.number_unknowns().' % v.name)
        if v.symbol == symb:
            return v.n
    raise ValueError('get_variable_index: %s is not among the joint variables '
                     '%s' % (symb, [v.name for v in vars]))



def erank(list_L):  # rearrange list of eqns by length (count_ops), SHORTEST FIRST
                    # so the solvers reach the short equations first
                    #   (i.e. prefer shorter solutions where two exist)

    # since the sorting is from lower to higher
    # it should not be reversed when putting into the list - D.Z.
    sorted_ls = []
    list_d = {}
    for e in list_L:
        count = int(sp.count_ops(e.RHS)) + int(sp.count_ops(e.LHS))
        if count not in list_d.keys():
            list_d[count] = []
        list_d[count].append(e)

    keys = list_d.keys()
    keys = sorted(keys, reverse= False)

    for key in keys:
        sorted_ls.extend(list_d[key])
    return sorted_ls



import unittest


class TestSolver030(unittest.TestCase):
    """kinematics_pickle:  the COLD cache path, and the staleness guards.

       WHY THIS EXISTS.  Every other test in the suite runs against a warm
       fk_eqns/, so the `if m is None:` branch -- forward_kinematics() and the
       sum-of-angles scan -- was never executed by the unit suite at all.  A
       bug in the set-up code there can survive indefinitely;  one did, and
       surfaced only when fk_eqns/ was wiped by hand (2026-09-27).

       BRAD is the robot.  3 DOF, so a cold FK costs about 4 s, and it HAS a
       sum-of-angles variable (th_23), so it actually reaches the scan.  Wrist
       and Chair_Helper are cheaper and would NOT: neither has one.

       NOTHING HERE TOUCHES THE REPO'S fk_eqns/.  Every call is pointed at a
       TemporaryDirectory, which is what the pickle_dir parameter is for -- no
       moving the real cache aside, so no restore step and nothing left
       displaced if this test dies half way."""

    def setUp(self):
        print('\n\n=======  Test kinematics_pickle:  cold cache  =========')

    def runTest(self):
        self.test_pkA_cold_then_warm()
        self.test_pkB_a_pickle_without_ndof_is_stale()
        self.test_pkC_a_changed_dh_table_is_stale()
        self.test_pkD_unset_index_raises_instead_of_quitting()

    def brad(self):
        """A FRESH Brad.  Fresh every time, because the cold path EXTENDS the
           unknown list IN PLACE -- a shared list would carry th_23 into the
           next call and the second call would not be testing what it looks
           like it is testing.

           Imported here, not at module scope:  ik_robots imports ik_classes,
           so a module-level import would be circular."""
        import contextlib
        import io as _io
        from ikbtfunctions.ik_robots import robot_params
        buf = _io.StringIO()
        with contextlib.redirect_stdout(buf):
            dh, vv, params, pvals, unks = robot_params('Brad')
        return dh, vv, params, pvals, unks

    def _load(self, pdir, dh=None):
        """kinematics_pickle into `pdir`, returning (M, R, unks, stdout)."""
        import contextlib
        import io as _io
        d, vv, params, pvals, unks = self.brad()
        buf = _io.StringIO()
        with contextlib.redirect_stdout(buf):
            M, R, ext = kinematics_pickle('Brad', dh if dh is not None else d,
                                          params, pvals, vv, unks,
                                          pickle_dir=pdir)
        return M, R, ext, buf.getvalue()

    def test_pkA_cold_then_warm(self):
        """An empty cache COMPUTES;  the same cache then LOADS, with the same
           answer.  This is the path the rest of the suite never runs."""
        import tempfile
        fs = ' kinematics_pickle cold/warm FAIL'

        with tempfile.TemporaryDirectory() as d:
            pdir = d + '/'

            M1, R1, unks1, out1 = self._load(pdir)
            self.assertIn('No usable stored pickle file', out1,
                          fs + ' (an empty cache should have COMPUTED)')
            self.assertEqual(M1.ndof, 3, fs + ' (Brad is a 3-joint arm)')

            #  the sum-of-angles scan ran:  robot_params gives 3 unknowns and
            #  the scan appends th_23.  This is the code the cold path exists
            #  to cover.
            names1 = [u.name for u in unks1]
            self.assertIn('th_23', names1,
                          fs + ' (the sum-of-angles scan did not run)')
            self.assertEqual(len(names1), 4, fs + ' (unknowns: %s)' % names1)

            M2, R2, unks2, out2 = self._load(pdir)
            self.assertIn('Successfully read pre-computed', out2,
                          fs + ' (a warm cache should have LOADED)')
            self.assertNotIn('No usable stored pickle file', out2,
                             fs + ' (it recomputed with a usable pickle there)')

            #  and the two paths must agree
            self.assertEqual(M2.ndof, M1.ndof, fs + ' (ndof differs warm vs cold)')
            self.assertEqual(sorted(u.name for u in unks2), sorted(names1),
                             fs + ' (the unknown list differs warm vs cold)')

    def test_pkB_a_pickle_without_ndof_is_stale(self):
        """A pickle written before mechanism.ndof existed must be recomputed.

           Unpickling does not call __init__, so such a mechanism can never
           acquire the attribute on its own, and every consumer now reads it."""
        import tempfile
        import pickle as _pk
        fs = ' kinematics_pickle ndof-staleness FAIL'

        with tempfile.TemporaryDirectory() as d:
            pdir = d + '/'
            self._load(pdir)                       # populate the cache
            path = pdir + 'Brad_pickle.p'

            with open(path, 'rb') as f:
                m, R, unks = _pk.load(f)
            del m.ndof                             # make it look pre-ndof
            with open(path, 'wb') as f:
                _pk.dump([m, R, unks], f, protocol=pprotocol)

            M, R2, ext, out = self._load(pdir)
            self.assertIn('predates M.ndof', out,
                          fs + ' (the guard did not fire)')
            self.assertEqual(M.ndof, 3,
                             fs + ' (the recomputed mechanism has no ndof)')

    def test_pkC_a_changed_dh_table_is_stale(self):
        """dh_tables_match() is the other staleness guard.  Tested directly:
           its wiring into kinematics_pickle is proved by pkB, and a second
           end-to-end recompute would cost another cold FK for nothing."""
        fs = ' dh_tables_match FAIL'
        dh, vv, params, pvals, unks = self.brad()

        self.assertTrue(dh_tables_match(dh, dh), fs + ' (a table differs from itself)')

        changed = sp.Matrix(dh)
        changed[1, 1] = changed[1, 1] + 1          # one cell
        self.assertFalse(dh_tables_match(dh, changed),
                         fs + ' (a changed cell went undetected)')
        self.assertFalse(dh_tables_match(None, dh), fs + ' (None should not match)')

    def test_pkD_unset_index_raises_instead_of_quitting(self):
        """get_variable_index() must RAISE on an unset index, never quit().

           It runs inside the sum-of-angles scan, inside kinematics_pickle,
           inside a BT leaf:  quit() there killed the process and took a
           full test run with it."""
        fs = ' get_variable_index FAIL'
        th_1, th_2 = sp.symbols('th_1 th_2')
        good = kc.unknown(th_1)
        good.n = 1
        bad = kc.unknown(th_2)                     # .n defaults to 0 == UNSET

        self.assertEqual(get_variable_index([good], th_1), 1,
                         fs + ' (a properly numbered unknown)')

        with self.assertRaises(ValueError, msg=fs + ' (must raise, not quit)'):
            get_variable_index([bad], th_2)

        #  and the message has to say how to fix it
        try:
            get_variable_index([bad], th_2)
        except ValueError as e:
            self.assertIn('number_unknowns', str(e),
                          fs + ' (the message should name the remedy)')

        #  a symbol that is simply absent is also an error, not a False
        with self.assertRaises(ValueError, msg=fs + ' (absent symbol)'):
            get_variable_index([good], th_2)


class TestSolver033(unittest.TestCase):
    """The equation registry (Robot.eqn_id / register) behind --long.

       A hand-built Robot with two small matrix equations:  milliseconds, no
       FK, no solve."""

    def setUp(self):
        print('\n\n=======  Test equation registry  =========')

    def runTest(self):
        self.test_erA_same_equation_same_id()
        self.test_erB_element_origins()
        self.test_erC_registered_transforms()
        self.test_erD_unregistered()
        #  set_solved() -> the long report is tested in output_latex.py
        #  (TestSolver015), against a real robot.

    def robot(self):
        Px, Py = sp.symbols('Px Py')
        R = Robot()
        Td = sp.zeros(4)
        Td[0, 3], Td[1, 3] = Px, Py
        Ts = sp.zeros(4)
        Ts[0, 3], Ts[1, 3] = l_1*sp.cos(th_1), l_1*sp.sin(th_1) + d_2
        Td2 = sp.zeros(4)
        Td2[0, 3] = Px            # the same element again:  a second origin
        Ts2 = sp.zeros(4)
        Ts2[0, 3] = l_1*sp.cos(th_1)
        R.mequation_list = [kc.matrix_equation(Td, Ts),
                            kc.matrix_equation(Td2, Ts2)]
        return R, Px, Py

    def test_erA_same_equation_same_id(self):
        fs = 'equation registry: one equation, one id '
        R, Px, Py = self.robot()
        e = kc.kequation(Px, l_1*sp.cos(th_1))
        eid = R.eqn_id(e)
        self.assertEqual(eid, 'E1', fs)
        #  updateL's rebuild, the negation, and a solver's re-split are all
        #  the same statement
        for same in (kc.kequation(0, Px - l_1*sp.cos(th_1)),
                     kc.kequation(0, l_1*sp.cos(th_1) - Px),
                     kc.kequation(Px - l_1*sp.cos(th_1), 0)):
            self.assertEqual(R.eqn_id(same), eid, fs + str(same))
        self.assertIsNone(R.eqn_id(kc.kequation(Px, Px)), fs + '(0 = 0)')
        self.assertEqual(len(R.eqn_records), 1, fs + '(no extra records)')

    def test_erB_element_origins(self):
        fs = 'equation registry: element origins '
        R, Px, Py = self.robot()
        rec = R.eqn_record(kc.kequation(0, Px - l_1*sp.cos(th_1)))
        self.assertEqual(rec.origins, [(0, 0, 3), (1, 0, 3)], fs)
        #  shown in the form the matrix equation states it, not the caller's
        self.assertEqual(rec.eqn.LHS, Px, fs + '(form)')

    def test_erC_registered_transforms(self):
        fs = 'equation registry: transforms '
        R, Px, Py = self.robot()
        a = kc.kequation(Px, l_1*sp.cos(th_1))
        b = kc.kequation(Py, l_1*sp.sin(th_1) + d_2)
        new = kc.kequation(Px**2 + (Py - d_2)**2, l_1**2)
        R.register(new, 'squaring and adding', parents=[a, b])
        self.assertEqual(R.eqn_records, {}, fs + '(registering numbers nothing)')
        rec = R.eqn_record(new)
        self.assertEqual(rec.eid, 'E3', fs + '(parents are numbered first)')
        self.assertEqual(rec.parents, ['E1', 'E2'], fs)
        self.assertEqual(rec.how, 'squaring and adding', fs)

        #  an element rewritten in place (sub_transform) is explained by the
        #  rewrite, not by being an element
        R2, Px, Py = self.robot()
        Meq = R2.mequation_list[0]
        R2.register(kc.kequation(Meq.Td[1, 3], Meq.Ts[1, 3]), origin=(0, 1, 3))
        newrhs = l_1*sp.sin(th_1) + 2*d_2
        R2.register(kc.kequation(Py, newrhs), 'substituting',
                    parents=[kc.kequation(Meq.Td[1, 3], Meq.Ts[1, 3])],
                    meqn=0, rewrites=True)
        Meq.Ts[1, 3] = newrhs
        R2.forget_meqn_index()
        rec = R2.eqn_record(kc.kequation(Py, newrhs))
        self.assertEqual(rec.how, 'substituting', fs + '(rewrites=True)')
        self.assertEqual(R2.eqn_records[rec.parents[0]].origins, [(0, 1, 3)],
                         fs + '(the old element keeps its origin)')

    def test_erD_unregistered(self):
        fs = 'equation registry: unregistered equations '
        R, Px, Py = self.robot()
        soa = kc.kequation(th_23, th_2 + th_3)
        R.kequation_aux_list.append(soa)
        rec = R.eqn_record(kc.kequation(0, th_23 - th_2 - th_3))
        self.assertEqual(rec.how, 'sum-of-angles definition', fs)
        self.assertEqual(rec.eqn.LHS, th_23, fs + '(the aux list form)')
        stray = R.eqn_record(kc.kequation(Py, d_2**2))
        self.assertTrue(not stray.origins and not stray.how and not stray.parents,
                        fs + '(no origin is recorded as none)')
        self.assertNotIn('eqn_records', R.__getstate__(), fs + '(not pickled)')


class TestSolver041(unittest.TestCase):
    """sum_of_angles_sub():  sums of joint angles of any length inside sin
       and cos become one variable (th_23, th_1234), longest first.

       Hand-built expressions and a bare Robot:  milliseconds, except the
       last test, which computes Planar4R's FK into a temporary directory."""

    def setUp(self):
        print('\n\n=======  Test sums of angles of any length  =========')

    def runTest(self):
        self.test_soaA_two_and_three()
        self.test_soaB_four_and_five()
        self.test_soaC_longest_first()
        self.test_soaD_existing_variable_reused()
        self.test_soaE_not_a_sum_of_angles()
        self.test_soaF_index_is_chain_position()
        self.test_soaG_unset_index_raises()
        self.test_soaH_value_unchanged()
        self.test_soaI_puma_style_expression()
        self.test_soaK_parallel_runs()
        self.test_soaL_angle_sum_check()
        self.test_soaJ_planar4r_fk()

    @staticmethod
    def joints(k):
        '''th_1 .. th_k as unknowns numbered by chain position.'''
        vs = [kc.unknown(sp.Symbol(f'th_{i}')) for i in range(1, k + 1)]
        for i, v in enumerate(vs):
            v.n = i + 1
        return vs

    @staticmethod
    def sub(expr, variables):
        '''sum_of_angles_sub on a fresh Robot, its printing silenced.'''
        import contextlib
        import io as _io
        R = Robot()
        with contextlib.redirect_stdout(_io.StringIO()):
            out, newj, newe = sum_of_angles_sub(R, expr, variables)
        return out, newj, newe, R

    def test_soaA_two_and_three(self):
        '''The cases the old three-term pattern handled.'''
        t1, t2, t3 = sp.symbols('th_1 th_2 th_3')
        vs = self.joints(3)
        out, newj, newe, R = self.sub(sp.sin(t1 + t2), vs)
        self.assertEqual(out, sp.sin(sp.Symbol('th_12')))
        self.assertEqual(newj.n, 12)
        self.assertEqual(newe.RHS, t1 + t2)
        out, newj, _, _ = self.sub(sp.cos(t1 + t2 + t3), vs)
        self.assertEqual(out, sp.cos(sp.Symbol('th_123')))
        self.assertEqual(newj.n, 123)

    def test_soaB_four_and_five(self):
        '''What the old pattern raised on:  Planar4R and Planar5R.'''
        t = sp.symbols('th_1:6')
        vs = self.joints(5)
        out, newj, newe, R = self.sub(sp.sin(t[0] + t[1] + t[2] + t[3]), vs)
        self.assertEqual(out, sp.sin(sp.Symbol('th_1234')))
        self.assertEqual(newj.n, 1234)
        self.assertEqual(newe.LHS, sp.Symbol('th_1234'))
        self.assertEqual(newe.RHS, t[0] + t[1] + t[2] + t[3])
        self.assertIn(newe, R.kequation_aux_list)
        self.assertIn(newj, vs)
        out, newj, _, _ = self.sub(sp.cos(sum(t)), vs)
        self.assertEqual(out, sp.cos(sp.Symbol('th_12345')))

    def test_soaC_longest_first(self):
        '''th_1 + th_2 + th_3 + th_4 must become th_1234, never th_12 + th_34,
           whatever order the sums are met in;  the shorter sums elsewhere in
           the expression get their own variables.'''
        t1, t2, t3, t4 = sp.symbols('th_1:5')
        l1, l2 = sp.symbols('l_1 l_2')
        e = (l1 * sp.cos(t3 + t4) + l2 * sp.sin(t1 + t2 + t3 + t4)
             + sp.cos(t1 + t2) * sp.cos(t2 + t3 + t4))
        vs = self.joints(4)
        out, _, _, R = self.sub(e, vs)
        th = {k: sp.Symbol('th_' + k) for k in ('34', '1234', '12', '234')}
        self.assertEqual(out, l1 * sp.cos(th['34']) + l2 * sp.sin(th['1234'])
                         + sp.cos(th['12']) * sp.cos(th['234']))
        self.assertEqual(sorted(v.n for v in vs if v.n > 9), [12, 34, 234, 1234])
        self.assertEqual(len(R.kequation_aux_list), 4)

    def test_soaD_existing_variable_reused(self):
        '''A sum already defined (th_34 from an earlier entry) is reused:  no
           second unknown, no second definition.'''
        t3, t4 = sp.symbols('th_3 th_4')
        vs = self.joints(4)
        self.sub(sp.sin(t3 + t4), vs)
        n_before = len(vs)
        out, newj, newe, R = self.sub(sp.cos(t3 + t4) + sp.sin(t3 + t4), vs)
        self.assertEqual(out, sp.cos(sp.Symbol('th_34')) + sp.sin(sp.Symbol('th_34')))
        self.assertIsNone(newj)
        self.assertIsNone(newe)
        self.assertEqual(len(vs), n_before)
        self.assertEqual(R.kequation_aux_list, [])

    def test_soaE_not_a_sum_of_angles(self):
        '''A difference, a coefficient, a constant offset or a length in the
           argument is not a sum of joint angles:  left alone, no error.'''
        t1, t2 = sp.symbols('th_1 th_2')
        d2 = sp.Symbol('d_2')
        vs = self.joints(2)
        for e in (sp.sin(t1 - t2), sp.cos(2 * t1 + t2), sp.sin(t1 + sp.Rational(1, 3)),
                  sp.cos(t1 + d2), sp.sin(t1), sp.Symbol('Px') * (t1 + t2)):
            out, newj, newe, R = self.sub(e, vs)
            self.assertEqual(out, e)
            self.assertIsNone(newj)
        self.assertEqual(len(vs), 2)

    def test_soaF_index_is_chain_position(self):
        '''The new name comes from the joints' chain positions, not their
           names (the long-standing a1, a2 -> th_12 test in leavestest).'''
        a1, a2 = sp.symbols('a1 a2')
        vs = [kc.unknown(a1), kc.unknown(a2)]
        vs[0].n, vs[1].n = 2, 3
        out, newj, _, _ = self.sub(sp.sin(a1 + a2), vs)
        self.assertEqual(out, sp.sin(sp.Symbol('th_23')))
        self.assertEqual(newj.n, 23)

    def test_soaG_unset_index_raises(self):
        '''A joint with n == 0 (unset) raises ValueError, as before:  a
           leaf's handler reports it instead of the process quitting.'''
        t1, t2 = sp.symbols('th_1 th_2')
        vs = [kc.unknown(t1), kc.unknown(t2)]
        vs[0].n = 1
        with self.assertRaises(ValueError):
            self.sub(sp.sin(t1 + t2), vs)

    def test_soaH_value_unchanged(self):
        '''The rewritten expression, with every new variable replaced by its
           definition, equals the original at random joint values.'''
        import random
        t = sp.symbols('th_1:6')
        e = (sp.sin(t[0] + t[1] + t[2] + t[3]) * sp.cos(t[1] + t[2])
             + sp.cos(t[2] + t[3] + t[4]) - sp.sin(sum(t)) * sp.cos(t[3] + t[4]))
        vs = self.joints(5)
        out, _, _, R = self.sub(e, vs)
        back = out.subs({q.LHS: q.RHS for q in R.kequation_aux_list})
        rng = random.Random(41)
        for _ in range(5):
            vals = {s: rng.uniform(-3, 3) for s in t}
            self.assertAlmostEqual(float(back.subs(vals)), float(e.subs(vals)), places=12)

    def test_soaI_puma_style_expression(self):
        '''The expression of leavestest's test_SOA_idsub_2 gives the same
           result it always has:  th_234 and th_34, never th_2 + th_34.'''
        th = sp.symbols('th_1:7')
        Px, Py, Pz, a_2, a_3, d_1 = sp.symbols('Px Py Pz a_2 a_3 d_1')
        e = (Px * sp.sin(th[1] + th[2] + th[3]) * sp.cos(th[0])
             + Py * sp.sin(th[0]) * sp.sin(th[1] + th[2] + th[3])
             + Pz * sp.cos(th[1] + th[2] + th[3]) - a_2 * sp.sin(th[2] + th[3])
             - a_3 * sp.sin(th[3]) - d_1 * sp.cos(th[1] + th[2] + th[3]))
        out, _, _, _ = self.sub(e, self.joints(6))
        self.assertEqual(str(out), 'Px*sin(th_234)*cos(th_1) + Py*sin(th_1)*sin(th_234) + '
                         'Pz*cos(th_234) - a_2*sin(th_34) - a_3*sin(th_4) - d_1*cos(th_234)')

    def test_soaK_parallel_runs(self):
        '''Where the DH table says sums must appear:  the revolute joints of
           each stretch of parallel axes.  A prismatic joint inside a stretch
           does not break it;  alpha = pi flips it.'''
        import contextlib
        import io as _io
        from ikbtfunctions.ik_robots import robot_params
        from ikbtbasics.dh_analysis import parallel_runs

        def runs(name):
            with contextlib.redirect_stdout(_io.StringIO()):
                dh, vv, params, pvals, unks = robot_params(name)
            return [(r['joints'], r['flipped'])
                    for r in parallel_runs(dh, pvals, vv, len(unks))]

        self.assertEqual(runs('Puma'), [([2, 3], False)])
        self.assertEqual(runs('UR5'), [([2, 3, 4], False)])
        self.assertEqual(runs('Planar4R'), [([1, 2, 3, 4], False)])
        self.assertEqual(runs('Planar5R'), [([1, 2, 3, 4, 5], False)])
        self.assertEqual(runs('Wrist'), [])
        #  joints 2 (prismatic) and 3 parallel, 4 (prismatic) and 5:  no
        #  two REVOLUTE joints share a stretch, so no sum
        self.assertEqual(runs('Bartell'), [])
        #  joints 2, 3, 4 (prismatic) parallel, alpha = pi between 3 and 4:
        #  the flip is not between two revolute joints, so th_2 + th_3 adds
        #  (its cached FK has th_23 = th_2 + th_3)
        self.assertEqual(runs('Parkman13'), [([2, 3], False)])
        #  a flip BETWEEN revolute joints:  planar 3R, alpha = pi between
        #  joints 2 and 3
        l1, l2 = sp.symbols('l_1 l_2')
        th = sp.symbols('th_1:4')
        dh = sp.Matrix([[0, 0, 0, th[0]], [0, l1, 0, th[1]], [sp.pi, l2, 0, th[2]],
                        [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]])
        r = parallel_runs(dh, {l1: 1, l2: 1}, [1, 1, 1, 0, 0, 0], 3)
        self.assertEqual(r, [{'joints': [1, 2, 3], 'flipped': True}])

    def test_soaL_angle_sum_check(self):
        '''What the check reports:  nothing when the scan found exactly the
           predicted sums (and any shorter piece of one), a missing full sum,
           a sum across non-parallel axes, and a flipped stretch.'''
        from ikbtbasics.dh_analysis import angle_sum_check
        runs = [{'joints': [2, 3, 4], 'flipped': False}]
        self.assertEqual(angle_sum_check(runs, {'234', '34', '23'}), [])
        self.assertEqual(angle_sum_check(runs, {'234'}), [])
        missing = angle_sum_check(runs, {'23', '34'})
        self.assertEqual(len(missing), 1)
        self.assertIn('th_234', missing[0])
        odd = angle_sum_check(runs, {'234', '45'})
        self.assertEqual(len(odd), 1)
        self.assertIn('th_45', odd[0])
        flip = angle_sum_check([{'joints': [3, 5], 'flipped': True}], set())
        self.assertEqual(len(flip), 1)
        self.assertIn('subtract', flip[0])
        self.assertEqual(angle_sum_check([], set()), [])

    def test_soaJ_planar4r_fk(self):
        '''The real case:  Planar4R's FK, computed cold into a temporary
           directory, now loads.  The old pattern raised ValueError here.
           Its sums of angles all appear, and no equation keeps a sum of
           joint angles inside a sin or cos.'''
        import contextlib
        import io as _io
        import tempfile
        from ikbtfunctions.ik_robots import robot_params
        buf = _io.StringIO()
        d = tempfile.mkdtemp(prefix='ikbt_soa_')
        try:
            with contextlib.redirect_stdout(buf):
                dh, vv, params, pvals, unks = robot_params('Planar4R')
                M, R, ext = kinematics_pickle('Planar4R', dh, params, pvals, vv,
                                              unks, pickle_dir=d + '/')
        finally:
            sh.rmtree(d, ignore_errors=True)
        names = {str(v.symbol) for v in ext}
        self.assertIn('th_1234', names)
        #  the DH table predicted it, and nothing else was found
        from ikbtbasics.dh_analysis import parallel_runs, angle_sum_check
        runs = parallel_runs(dh, pvals, vv, M.ndof)
        self.assertEqual(angle_sum_check(runs, {str(v.n) for v in ext if v.n > 9}), [])
        defs = {str(q.LHS): q.RHS for q in R.kequation_aux_list}
        t = sp.symbols('th_1:5')
        self.assertEqual(defs['th_1234'], t[0] + t[1] + t[2] + t[3])
        for meq in R.mequation_list:
            for side in (meq.Td, meq.Ts):
                self.assertEqual(_angle_sums(side, ext), {})


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver030)
    suite.addTest(TestSolver033())
    suite.addTest(TestSolver041())
    unittest.TextTestRunner(verbosity=2).run(suite)


#############    main       test the library  #########################
#
if __name__ == "__main__":   # tester code for the classes in this file
    run_test()

