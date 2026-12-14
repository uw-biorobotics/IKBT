#!/usr/bin/python
#

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
import unittest
import re   # regular expressions for output conversions
import sympy as sp
import numpy as np

from ikbtbasics.pykinsym import *

from ikbtbasics.solutionGraphV3 import *

import ikbtfunctions.helperfunctions as hf


#
#  Configure here for speed if jacobian is not needed
JACOBIAN = True       #  False = disable velocity calculations for FK speed

# joint velocities of each link (qd stands for q-dot)
(qd_0, qd_1, qd_2, qd_3, qd_4, qd_5, qd_6) = sp.symbols(('qd_0','qd_1','qd_2','qd_3','qd_4','qd_5','qd_6'))
######################################################################
#
#   Python class for symbolic analysis of serial mechanisms
#        Revision 1      4-Feb-2016
#        Revision 2  1-Apr-2016
#        Revision 3  14-Mar-2017  (add kequation and eqn_set)
#        Revision 4  25-May-2017  (update to unittest debugging)
#

sp.init_printing()
sp.var('x')

#  Kinematic Equation class
class kequation:
    def __init__(self,LHS=x,RHS=x):
        self.LHS = LHS
        self.RHS = RHS
        self.string = str(LHS) + ' = '+ str(RHS)

    def prt(self):
        print(self.LHS, ' = ', self.RHS)
    #string representation of equations (so other module can print out the equ, instead of a pointer)
    def __repr__(self):
        return self.string

    def __eq__(self,other):
        if other is None:
            return False
        if (self.LHS - other.LHS ==0 and self.RHS - other.RHS ==0):
            return True
        else:
            return False
    def __ne__(self,other):
        if not self.__eq__(other):
            return True
        else:
            return False
    def __hash__(self):
        return hash(str(self.LHS) + str(self.RHS))

    def LaTexOutput(self, align=False):
        tab = ' '
        if align:
            tab = ' &'
        self.string = theta_expand(sp.latex(self.LHS)) + tab +  '= ' + theta_expand(sp.latex(self.RHS))

        tmp = self.string
        tmp = re.sub(r'_(\d+)',  r'_{\1}', tmp)   # get all digits of subscript into {}
        #  atan2 formatting.  sympy prints atan2 as '\operatorname{atan}_{2}',
        #  which sets as "atan" with a subscript 2.  The original pattern here
        #  was 'atan_{2}', which that string does not contain -- so the fix has
        #  never fired and every atan2 in every report has been mis-set.
        tmp = re.sub(r'\\operatorname\{atan\}_\{2\}', r'\\operatorname{atan2}', tmp)
        tmp = re.sub(r'atan_\{2\}', 'atan2', tmp)   # older/plainer spelling
        return tmp




class unknown(object):
    def __init__(self,u=sp.var('x'), mat_eqn=None):
        self.symbol = u
        self.name = str(u)
        self.n = 0           # index of the unk in the serial chain (1-6) 0=unset
                        #  NEW: self.n can be 23 e.g. for (th2+th3) or 234 for (th2+th3+th4)
        self.eqnlist = []    # list of kequations containing this UNK
        self.readytosolve = False
        self.eqntosolve = None #this has to be NONE, otherwise the None judgement in tan_solver wouldn't work

        self.secondeqn  = None
        #  The equation(s) this unknown was solved from, kept by set_solved()
        #  for the long report.  kequations, not ids:  Robot.eqn_id() numbers
        #  them only if the report asks.
        self.derivation = []
        #  The equations disambiguate used to pick one branch of a pair, if it did.
        self.decided_by = []

        self.solvemethod = ''
        self.solved = False
        self.solveorder = 0
        self.solutions = []   # list of solutions, store final solutions
        self.solutionNames = []  # symbols for each solution eg x_2s1
        self.versionNames = []   # version names, eg x_2v3 (NOT solution names)
        self.dependencies = set()  # unknowns on which this soln depends (all solved)
        self.nversions = 1  # filled in by Robot.create_solution_set() in solution order
        self.nsolutions = 0   # number of solutions (== len(self.solutions))
        self.assumption = [] #assumputions about the solutions
        #  Set by a solver leaf that splits into branches on a SIGN it could not
        #  determine:  {'solutions': the branches it emitted, 'expr': ONE
        #  expression valid for every branch, still holding the unknowns whose
        #  sign decided the split}.  Read by the disambiguate leaf, which tries
        #  to express those unknowns from equations no solver used.
        self.unsplit = None
        self.LHSversionNames = []
        self.argument = sp.var('a')*sp.var('b')  # argument to arcin() for example (used for generating checking code output)

        # for nodes ranking
        self.sincos_solutions = [] # solutions from sin or cos
        self.sincos_eqnlist = []
        self.solvable_sincos = False
        self.tan_solutions = [] #solutions from tangent solvers
        self.tan_eqnlist = []
        self.solvable_tan = False
        # end: nodes ranking
        if mat_eqn != None:     #  list of kequation scontaining this unknown
            self.scan(mat_eqn)

    def __eq__(self, other): #equal judgement, also hashing in python 3.x
        if other != None:
            return self.symbol == other.symbol
        return False

    def __hash__(self): #hash function "inherits" from symbol
        return self.symbol.__hash__()

    def __repr__(self): # string representation
        return self.symbol.__repr__()

    def add_solvemethod(self, name):
        '''Append a method to solvemethod, with ", " between methods.

           None after a trailing space:  x2z2's 'x2z2 transform and ' and the
           ranker's ', best ranked, ' are built to run on into the next one.'''
        s = self.solvemethod
        self.solvemethod = s + ('' if not s or s.endswith(' ') else ', ') + name

    def withdraw_solvemethod(self, name):
        '''Undo add_solvemethod(name):  the leaf that added it declined.'''
        s = self.solvemethod
        for tail in (', ' + name, name):
            if s.endswith(tail):
                self.solvemethod = s[:-len(tail)]
                return

    def details(self):   # easier debugging
        sret = ''
        sret += 'Name:       ' + self.name + '\n'
        sret += 'Solved:     ' + str(self.solved) + '\n'
        sret += 'Solveorder: ' + str(self.solveorder)  + '\n'
        sret += 'Solutions:  ' + str(self.solutions)   + '  n_si = ' + str(len(self.solutions)) +'\n'
        sret += 'Deps:       ' + str(self.dependencies) + '\n'
        sret += 'Nversions:  ' + str(self.nversions)   + '\n'
        sret += 'Sol. Names: ' + str(self.solutionNames) + '\n'
        if self.nversions < 65:
            sret += 'Ver. Names: ' + str(self.versionNames) + '\n'
        else:
            sret += 'Ver. Names: ' + str(self.versionNames[0:64]) + '   ...  \n'
        sret += 'Assumptions:' + str(self.assumption)  + '\n'
        return sret

    #class unknown
    def set_solved(self, R, unknowns):
        #  RE-ENTRY GUARD.  Everything below APPENDS -- solutionNames,
        #  versionNames, a Node on R.solution_nodes, R.solveN -- so a second
        #  call would give the variable a duplicate column in the version
        #  matrix and inflate the solution count.
        #
        #  A call arriving here with self.solved already True is a genuine
        #  second solve in a later pass, not the ranked retry:  rank_leaf calls
        #  set_solved() once after choosing, and the solvers never call it.
        #  First answer wins -- every other solution already depends on it.
        if self.solved:
            # TODO:  verify that this "re-entry guard" is really needed.
            #
            #  UNDO WHAT THE SECOND SOLVE ALREADY DID.  Returning early is not
            #  enough:  a solver leaf appends to self.solutions and overwrites
            #  self.nsolutions BEFORE calling set_solved, so ignoring the call
            #  leaves solutions LONGER than solutionNames -- which only
            #  set_solved appends to -- and any consumer walking solutions while
            #  indexing solutionNames[i] runs off the end.
            #
            #  The extras are always at the END, because the solvers append.
            #  self.assumption is left alone:  it is appended and printed,
            #  never indexed against a solution.
            extra = len(self.solutions) - len(self.solutionNames)
            if extra > 0:
                del self.solutions[len(self.solutionNames):]
            self.nsolutions = len(self.solutionNames)
            print('set_solved: ', self.symbol,
                  ' is already solved -- ignoring a second solve by: ',
                  self.solvemethod,
                  ('(discarded %d extra solution(s))' % extra) if extra > 0 else '')
            return

        self.solved = True
        self.readytosolve = False
        print('\n\n')
        print('set_solved (for solutionGraphV3: ', self.symbol, '      by: ', self.solvemethod)

        # make sure our calling state is valid
        fs = 'set_solved: solutions empty '
        self.nsolutions = len(self.solutions)
        assert (self.nsolutions >= 1), fs
        assert (self.nsolutions > 0), fs

        # below is a lot of command line history clutter but super hard to use / read
        # print('            ', self.symbol, '=', self.solutions[0], '\n\n')

        self.derivation = [e for e in (self.eqntosolve, self.secondeqn)
                           if e is not None]

        R.solveN += 1                 # increment solution level counter
        self.solveorder = R.solveN    # first solution starts with 0 (no more "Root")

        self.record_versions(R, unknowns)
        R.solution_nodes.append(Node(self))
        print(self.details())

    def record_versions(self, R, unknowns):
        '''Dependencies, solution names, version names and graph edges, all
           read from self.solutions.  set_solved() calls it once;  the
           disambiguate leaf calls it again on every solved unknown after it
           has replaced a branch pair with one solution, because the version
           counts of everything downstream change with it.'''
        self.dependencies = set()
        self.solutionNames = []
        self.versionNames = []
        self.nsolutions = len(self.solutions)
        for n, sol in enumerate(self.solutions, start=1):
            self.dependencies.update(hf.get_deps(unknowns, sol))
            self.solutionNames.append(self.name + 's' + str(n))

        nver = len(self.solutions)
        for d in self.dependencies:
            nver *= d.nsolutions
        self.nversions = nver
        for i in range(nver):
            #  VERSION names, not solution names.  A solution is one branch of
            #  this unknown's own equation;  a version is one row of the
            #  complete solution matrix.  Different things, different names --
            #  see "Terminology" in CLAUDE.md (solutions and versions).
            self.versionNames.append(self.name + 'v' + str(i+1))

        for d in self.dependencies:
            R.notation_graph_edges.add(Edge(self,d))  #edge(unk, dependency)

    def scan(self,MatEqn):        # find list of kequations containing this UNK
        self.eqnlist = []   # reset eqn list
        rng = [0,1,2,3]
        for i in rng:
            for j in rng:
                eqn = MatEqn.Ts[i,j]
                if (eqn != 0):
                    if eqn.has(self.symbol):
                        self.eqnlist.append(kc.kequation(MatEqn.Td[i,j],eqn))

                eqn = MatEqn.Td[i,j]
                if (eqn != 0):
                    if eqn.has(self.symbol):
                        self.eqnlist.append(kc.kequation(MatEqn.Ts[i,j],eqn))


        self.eqnlist = erank(self.eqnlist)  # sort them in place


class matrix_equation:
    def __init__(self, Td=sp.zeros(4), Ts=sp.zeros(4)):
        self.Td = sp.zeros(4)  # LHS (T desired)
        self.Ts = sp.zeros(4)  # RHS (T symbolic)
        self.auxeqns = []   # aux equations such as th12 = th_1 + th_2 (!)
        for i in range(0,3):  # just first 3 rows
            for j in range(0,4):  # all 4 cols
                self.Td[i,j] = Td[i,j]
                self.Ts[i,j] = Ts[i,j]
        self.Td[3,3] = 1  # handle row 4
        self.Ts[3,3] = 1
    # put the matrix elements (Td,Ts) into a list of equations
    def get_kequation_list(self):
        list = []
        for i in range(0,3):     # only 3 rows are interesting
            for j in range(0,4):  # all 4 cols are interesting
                list.append(kequation(self.Td[i,j], self.Ts[i,j]))
        for e in self.auxeqns:  # also return any SOA eqns
            list.append(e)
        return list
    def __repr__(self):
        print('\n  - - - \n')
        sp.pprint(notation_squeeze(self.Td))
        print(' = ')
        sp.pprint(notation_squeeze(self.Ts))
        return ' '

#  Which split  T_0i^-1 * Td * T_jN^-1 = T_ij  each entry of
#  mechanism.get_mequation_set() is, in list order:  entry k is
#  meqn_splits(N)[k], where N is the number of DH rows.  (i, j) indexes
#  T = [T_01, ..., T_(N-1)N], so joint n (1-based) is in T[n-1], and the
#  right-hand side T_ij holds joints i+1 .. j.
#
#  The first N + 2 are the historical set (for N = 6:  the six left peels,
#  then (1,5) and (2,4), which UR5 needs) and keep their indices;  the other
#  splits with 0 <= i < j <= N follow.  N = 6 gives 21 splits, N = 7 gives 28.
def meqn_splits(N=6):
    first = [(i, N) for i in range(N)] + [(1, N-1), (2, N-2)]
    return first + [(i, j) for i in range(N) for j in range(i+1, N+1)
                    if (i, j) not in first]


#  The 6-row table, kept for callers that predate meqn_splits().  Use
#  M.splits, which matches the arm's own number of rows.
MEQN_SPLITS = meqn_splits(6)


class mechanism:
    """The symbolic kinematics of one serial arm, built from its DH table.

       ANY NUMBER OF DH ROWS, N.  An arm with fewer than six joints arrives
       padded to 6 rows with all-zero rows (ik_robots.robot_params);  an arm
       with more has as many rows as its table (RR7: 7, Panda7: 8, the 8th a
       fixed flange).  Everything here loops over N:  Ts holds the N link
       transforms, J66 is 6 x N, and get_mequation_set() returns one matrix
       equation per split in meqn_splits(N).

       TWO NAMES KEPT FROM THE 6-ROW DAYS, because thirty files read them:
       T_06 is the base-to-hand transform T_0N, and J66 is the Jacobian
       expressed in the hand frame N.  For N = 6 the names are literal."""

    def __init__(self, dh, params, varvect):
        self.DH = dh
        self.vv = varvect
        self.params = params    # constant parameters a_4 etc
        self.pvals = {}         # dict for numerical param values

        #  How many DH rows:  6 for every arm of 6 joints or fewer (padded),
        #  more for a longer arm.
        self.N = dh.shape[0]
        self.splits = meqn_splits(self.N)

        #  HOW MANY JOINTS THIS ARM REALLY HAS.  A fixed property of the DH
        #  table, so it is computed once, here.  Short arms are padded with
        #  [0,0,0,0] rows, and a long arm may end in a fixed flange row, so
        #  count the leading rows whose joint cell carries a symbol.  Column 3
        #  (theta) for a rotary joint, column 2 (d) for a prismatic one.
        #
        #  NEVER COUNT THE UNKNOWN LIST INSTEAD.  kinematics_pickle() EXTENDS
        #  that list with sum-of-angle variables, and the one-variable branch
        #  REMOVES an entry from it -- so a count taken there reads 5 on a
        #  6-joint arm, and joint_triples() then stops at axes (3,4,5) and
        #  silently loses the Pieper triple at (4,5,6).  Assuming a joint known
        #  does not remove a joint.  (BH/Claude, 2026-09-27.)
        #
        #  A JOINT CELL HOLDS A JOINT VARIABLE, not merely a symbol:  Panda7's
        #  fixed flange row has d = l_7, a constant parameter.  So a symbol
        #  listed in params does not count.
        consts = {str(c) for c in params}
        self.ndof = 0
        for r in range(self.N):
            col = 3 if varvect[r] == 1 else 2
            if not ({str(x) for x in sp.sympify(dh[r, col]).free_symbols}
                    - consts):
                break                    # padding or a fixed row starts here
            self.ndof = r + 1
        self.jlims = np.array([[-np.pi, np.pi]] * self.N)   # numerical joint limits
        self.jnum = np.matrix(np.zeros((6, self.N)))  # a place to store numerical Jacobian


    ###############  compute kinematic transforms and equations for the manipulator (including Jacobian)
    def forward_kinematics(self):
        N = self.N

        # standardize on the order "alpha N-1, a N-1, d N, theta N' for the DH table columns.
        al = 0   # Alpha_{n-1)
        a = 1    # a_{n-1}
        d = 2    # d_n
        th = 3   # th_n

        # find any alphas which are not n*90deg
        alpha_subs = {}
        #  Replace cos(alpha) and sin(alpha) expresssions with symbols representing constants
        for i in range(N):
            alpha_i = self.DH[i,al]
            if not (sp.sin(alpha_i) == 0 or sp.cos(alpha_i) == 0):  # alpha is not "nice"

                tmpvc = sp.var(f'ca{i}')  # create new parameter for cos(al)-> ca1, ca2, etc
                tmpvs = sp.var(f'sa{i}')  # create new parameter for sin(al)

                self.params.append(tmpvc)   #
                self.params.append(tmpvs)   #

                #  STORE A NUMBER, not the string 'np.cos(al_1)'.  alpha is a
                #  constant and al_1 is itself in pvals, so sin and cos of it
                #  are constants too -- evaluating here keeps every pvals entry
                #  numeric, which is what every consumer wants.  Full precision:
                #  rounding for the report is the report's business.
                #
                #  The string remains the fallback for an alpha whose symbols
                #  have no numeric value;  a wrong number would be worse.
                cv = sv = None
                try:
                    #  NUMERIC ENTRIES ONLY.  pvals may hold a fallback string
                    #  from an earlier row, and sympy would parse
                    #  'np.cos(al_1)' as np*cos(al_1), inventing a symbol np.
                    subs = {k: v for k, v in self.pvals.items()
                            if isinstance(v, (int, float))}
                    a_num = sp.sympify(alpha_i).subs(subs)
                    if not a_num.free_symbols:
                        cv = float(sp.cos(a_num).evalf())
                        sv = float(sp.sin(a_num).evalf())
                except Exception:
                    cv = sv = None

                self.pvals[tmpvc] = cv if cv is not None else f'np.cos({alpha_i})'
                self.pvals[tmpvs] = sv if sv is not None else f'np.sin({alpha_i})'

                alpha_subs[sp.cos(alpha_i)] = tmpvc  # we will make these subs in the T matrics
                alpha_subs[sp.sin(alpha_i)] = tmpvs

        #  Symbolic 4x4 transform of each link, T_(i-1)i, with the not-nice
        #  sin/cos(alpha) replaced by constants (Raven-II has such alphas).
        #  Replacing them by numbers instead is possible, but puts too many
        #  float constants in the generated code.
        self.Ts = [Link_S(self.DH[i,al], self.DH[i,a], self.DH[i,d],
                          self.DH[i,th]).subs(alpha_subs).doit()
                   for i in range(N)]

        #  here is the full FK derivation:  T_0N, multiplied left to right
        P = self.Ts[0]
        for T in self.Ts[1:]:
            P = P * T
        self.T_06 = sp.trigsimp(P)

        ###################################################
        #
        #   Select axes for application of sum-of-angles
        #
        #  Only trigsimp where consecutive axes are parallel;  elsewhere it
        #  costs time and finds nothing.  Rows 1 .. N-2 (for N = 6, rows 1-4,
        #  as always).
        simp = np.zeros(N)
        for j in range(1, N-1):  # we will only trigsimp if \alpha_N-1 == {0,pi} signifying
                                 # parallel axes
            if(self.DH[j,al] == 0 or self.DH[j,al] ==  sp.pi):
                simp[j] = 1

        if(JACOBIAN):
            #  Velocity propagation (Craig ch. 5), link by link, in each
            #  link's own frame.  w and v end in the hand frame N.
            qd = [sp.Symbol(f'qd_{i+1}') for i in range(N)]
            w = sp.Matrix([0,0,0])
            v = sp.Matrix([0,0,0])
            for i in range(N):
                R = self.Ts[i][0:3, 0:3]
                Pi = self.Ts[i][0:3, 3]
                w_new = R.T * w
                if(self.vv[i] == 1):
                    w_new += sp.Matrix([0,0,qd[i]])
                if(simp[i]):
                    w_new = sp.trigsimp(w_new)
                v_new = R.T*(v + w.cross(Pi))
                if(self.vv[i] == 0):
                    v_new += sp.Matrix([0,0,qd[i]])
                if(simp[i]):
                    v_new = sp.trigsimp(v_new)
                w, v = w_new, v_new

            self.qdot = sp.Matrix(qd)
            self.J66  = ManipJacobian_S(v, w, self.qdot)


    ###################################################
    #
    #   Compute the full set of FK equations for input
    #     to an IK solver, one per split (i, j) of meqn_splits(N):
    #
    #    T_0i^-1 * Td * T_jN^-1  =  T_(i)(i+1) * ... * T_(j-1)j
    #
    #  For N = 6 the first eight are the historical set:
    #    Td                   = T01*T12*....T56
    #    T10*Td               = T12*....T56
    #            . . .
    #    T54*T43*T32*T21*T10*Td = T56
    #    T10*Td*T65           = T12*T23*T34*T45  (needed for UR5)
    #    T21*T10*Td*T65*T54   = T23*T34
    #  then the other 13 of the 21 (Oct '26).  An arm whose BASE joints
    #  form the Pieper triple (Raven-II) needs the pure right peels among them.
    #
    #  The products are formed in the same order as the original explicit
    #  6-row code, so a 6-row arm gets exactly the same expressions.

    def get_mequation_set(self):
        self.Td = hf.ik_lhs()
        T = self.Ts
        N = self.N
        nfirst = N + 2
        list = []
        for k, (i, j) in enumerate(self.splits):
            if k < nfirst:
                #  the historical set:  inverses multiplied left to right
                #  (T_(i-1)i^-1 * ... * T_01^-1) * Td * (T_(j+1)... ^-1)
                L = None
                for m in range(i-1, -1, -1):
                    L = H_inv_S(T[m]) if L is None else L*H_inv_S(T[m])
                lhs = self.Td if L is None else L*self.Td
                for m in range(N-1, j-1, -1):
                    lhs = lhs*H_inv_S(T[m])
                rhs = T[i]
                for m in range(i+1, j):
                    rhs = rhs*T[m]
            else:
                lhs = self.Td
                for m in range(i):
                    lhs = H_inv_S(T[m])*lhs
                for m in range(N-1, j-1, -1):
                    lhs = lhs*H_inv_S(T[m])
                rhs = sp.eye(4)
                for m in range(i, j):
                    rhs = rhs*T[m]
            list.append(matrix_equation(lhs,rhs))
            if (i, j) == (0, N):
                self.T_06 = rhs

        return list


#########################################################################################
#
#      Numerical Functions
#

# sample pose: {th_1: 30*deg, th_2: 45*deg}
# sample params: {a_1: 2, l_4: 10}
# M: a mechanism

def forward_kinematics_N(M, pose, params):
    pp = pose.copy()
    pp.update(params)    # combine the pose and the params
    T1 = sp.N(M.T_06.subs(pp))    # substitute for all symbols (including sp.pi)

    # test to make sure all symbols are substituted with numeric values
    Num_check(T1)     # this quits if fails

    T2 = np.matrix(T1)   # convert from sympy to numpy matrix
    return T2







#####################################################################################
# Test code below.  See sincos_solver.py for example
#




class TestSolver008(unittest.TestCase):
    def setUp(self):
        ((th_1, th_2, th_3, th_4, th_5, th_6)) = sp.symbols(('th_1', 'th_2', 'th_3', 'th_4', 'th_5', 'th_6'))

        sp.var('h l_1 l_3 l_4')
        self.DB = False  # debug flag
        print('===============  Test kin_cl library  =====================')
        return

    def runTest(self):
        self.a_test_kin_cl()
        self.a_test_kequation()
        self.a_test_n_rows()

    # test Latex output for kequation
    def a_test_kequation(self):   # another kequation test in ik_classes
        e1 = kequation(th_2, sp.sin(th_1)*l_1 + sp.sqrt(l_4))
        e2 = kequation(th_2, sp.sin(th_1)*l_1 / sp.sqrt(l_4))
        print('>>-----------------------------<<')
        print(e1)
        print(e1.LaTexOutput())
        print(e1.LaTexOutput(True))
        print('>>-----------------------------<<')
        fs = 'kequation LaTex output  FAIL'
        self.assertTrue(e1.LaTexOutput() == r'\theta_{2} = l_{1} \sin{\left(\theta_{1} \right)} + \sqrt{l_{4}}', fs)
        self.assertTrue(e1.LaTexOutput(True) == r'\theta_{2} &= l_{1} \sin{\left(\theta_{1} \right)} + \sqrt{l_{4}}', fs + ' (align)')

        print('>>-----------------------------<<')
        print(e2)
        print(e2.LaTexOutput())
        print(e2.LaTexOutput(True))
        print('>>-----------------------------<<')

        return

    def a_test_kin_cl(self):
        params = [h, l_3, l_4]
        params = {h:5, l_3: 2, l_4: 6}

        # 1 for rotary, 0 for prismatic
        v = [1,1,1,1,1,1]

        # standardize on the order "alpha N-1, a N-1, d N, theta N' for the DH table columns.
        dh = sp.Matrix([
            [sp.pi/2, 0, h,   th_1],
            [0,       0, 0,   th_2   ],
            [-sp.pi/2, 0, l_3, th_3  ],
            [0,     l_4, 0,   th_4  ],
            [0,       0,  0,   0],
            [0,       0,  0,   0]
            ])

        M = mechanism(dh, params, v)

        M.forward_kinematics()

        print(' - - - ')
        m = M.Ts[0]*M.Ts[1]
        sp.pprint(notation_squeeze(m))

        fs = 'kinematics class FAIL'
        self.assertTrue(m[0,0]==  sp.cos(th_1)*sp.cos(th_2)-sp.sin(th_1)*sp.sin(th_2), fs)
        self.assertTrue(m[0,1]== -sp.cos(th_1)*sp.sin(th_2)-sp.cos(th_2)*sp.sin(th_1), fs)
        self.assertTrue(m[1,2]== -1, fs)
        self.assertTrue(m[1,3]== -h, fs)


        #   Test get_mequation_set()
        L = M.get_mequation_set()

        fs = 'intermediate equations FAIL'

        sp.var('r_21 r_22 r_23 Py')

        self.assertTrue(L[2].Td[2,0] == -r_21, fs)
        self.assertTrue(L[2].Td[2,1] == -r_22, fs)
        self.assertTrue(L[2].Td[2,2] == -r_23, fs)
        self.assertTrue(L[2].Td[2,3] == -Py-h, fs)


        if(JACOBIAN and False):    # reactivate this later
            #  (mechanism has no Jacobian_N method;  it would have to be written)
            print(' --- Numerical Jacobian ---')
            pose = {th_1: 20*deg, th_2:45*deg, th_3:15*deg, th_4:-21.7*deg}
            M.Jacobian_N(pose)


    def a_test_n_rows(self):
        """S6:  a 7-joint arm plus a fixed flange row (N = 8 DH rows).

           Checks the joint count (the flange's d = l_8 is a constant, not a
           joint), the split table, and FK and Jacobian against plain numpy:
           T_0N is the product of all N link transforms, and column i of J66
           is the hand-frame twist (T^-1 dT/dq_i) by central differences."""
        fs = 'n-row mechanism FAIL'
        th = sp.symbols('th_1:8')
        l_1, l_3, l_5, l_8 = sp.symbols('l_1 l_3 l_5 l_8')
        al = [0, -sp.pi/2, sp.pi/2, sp.pi/2, -sp.pi/2, sp.pi/2, sp.pi/2, 0]
        a_ = [0, 0, 0, l_3, 0, 0, 0, 0]
        d_ = [l_1, 0, 0, 0, l_5, 0, 0, l_8]
        dh = sp.Matrix([[al[i], a_[i], d_[i], th[i] if i < 7 else 0]
                        for i in range(8)])
        vv = [1]*7 + [0]
        M = mechanism(dh, [l_1, l_3, l_5, l_8], vv)
        self.assertEqual(M.N, 8, fs)
        self.assertEqual(M.ndof, 7, fs + ' (the flange row is not a joint)')
        M.forward_kinematics()
        L = M.get_mequation_set()
        self.assertEqual(len(L), len(meqn_splits(8)), fs)
        self.assertEqual(len(L), 36, fs + ' (0 <= i < j <= 8)')
        self.assertEqual(M.J66.shape, (6, 8), fs)

        pv = {l_1: 0.33, l_3: 0.08, l_5: 0.38, l_8: 0.1}
        rng = np.random.default_rng(7)

        def fk(q):
            T = np.eye(4)
            for i in range(8):
                row = [float(sp.sympify(dh[i, c]).subs(pv).subs(
                       dict(zip(th, q)))) for c in range(4)]
                T = T @ np.asarray(Link_N(*row), dtype=float)
            return T

        for _ in range(3):
            q = rng.uniform(-np.pi, np.pi, 7)
            sub = dict(pv); sub.update(dict(zip(th, q)))
            T = np.array(M.T_06.subs(sub).evalf(), dtype=float)
            self.assertLess(np.abs(T - fk(q)).max(), 1e-12, fs + ' (FK)')
            T0 = np.array(L[0].Ts.subs(sub).evalf(), dtype=float)
            self.assertLess(np.abs(T0 - fk(q)).max(), 1e-12, fs + ' (split 0)')
            J = np.array(M.J66.subs(sub).evalf(), dtype=float)
            h_ = 1e-6
            for i in range(7):
                dq = np.zeros(7); dq[i] = h_
                dT = (fk(q + dq) - fk(q - dq)) / (2*h_)
                X = np.linalg.inv(fk(q)) @ dT
                tw = np.array([X[0, 3], X[1, 3], X[2, 3],
                               X[2, 1], X[0, 2], X[1, 0]])
                self.assertLess(np.abs(J[:, i] - tw).max(), 1e-7,
                                fs + f' (Jacobian column {i+1})')


#
#    Can run these tests from the command line by invoking this file,
#      - or - by calling run_test() from elsewhere.
#

def run_test():
    print('\n\n===============  Test kin_cl.py =====================')
    testsuite = unittest.TestLoader().loadTestsFromTestCase(TestSolver008)
    unittest.TextTestRunner(verbosity=2).run(testsuite)

if __name__ == "__main__":

    print('\n\n===============  Test kin_cl.py =====================')
    testsuite = unittest.TestLoader().loadTestsFromTestCase(TestSolver008)
    unittest.TextTestRunner(verbosity=2).run(testsuite)
    #unittest.main()



