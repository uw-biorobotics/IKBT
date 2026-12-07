#!/usr/bin/python
#
# updated testing system for classes and BT leaves
#
# BH May 2026


# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

from io import StringIO   # new way to import for Python recent vintage

import unittest
import sys
from tests import HTMLTestRunner

import sympy as sp
import numpy as np
from sys import exit

sys.path.append('../')
sys.path.append('../ikbtfunctions')   # allow this test to go 'up' to project main dir.

from ikbtfunctions.helperfunctions import *
from tests.helpertest import *    # had to separate tests from helperfunctions b/c of circular imports

from ikbtbasics.kin_cl import *
from ikbtbasics.ik_classes import *     # special classes for Inverse kinematics in sympy

from ikbtleaves.algebra_solver import *
from ikbtleaves.sinANDcos_solver import *
from ikbtleaves.sincos_solver import *
from ikbtleaves.tan_solver import *
from ikbtleaves.two_eqn_m7 import *
from ikbtleaves.sub_transform import *
from ikbtleaves.updateL import *
from ikbtleaves.x2y2_transform import *
from ikbtleaves.rank_leaf import TestSolver011   # named import: rank_leaf also
                                                #  defines count_variables()
#  Named imports below:  these modules export helpers (element_forms,
#  comp_det, ...) that would shadow names already imported above.
from ikbtleaves.invariant_gen  import TestSolver012
from tests.bt_assembly_test    import TestSolver013
from ikbtleaves.comp_detect    import TestSolver014
from ikbtfunctions.output_latex import TestSolver015
from ikbtbasics.ik_classes   import TestSolver030, TestSolver033, TestSolver041
from ikbtleaves.symbolic_loop   import TestSolver016
from ikbtleaves.output_gen      import TestSolver017
from ikbtleaves.hybrid_ik       import TestSolver018
from ikbtbasics.dh_analysis     import TestSolver019
from ikbtleaves.clear_state     import TestSolver020
from ikbtfunctions.progress    import TestSolver021
from ikbtbasics.numeric_ik     import TestSolver022
from ikbtleaves.parallel_triple import TestSolver023
from ikbtfunctions.output_hybrid_python import TestSolver024
from ikbtfunctions.subexpressions import TestSolver025
from ikbtfunctions.texwidth import TestSolver026
from ikbtleaves.assigner_leaf import TestSolver027
from ikbtleaves.onevar_ik    import TestSolver028
from ikbtfunctions.output_onevar_python import TestSolver029
from ikbtfunctions.output_redundant_python import TestSolver042
from ikbtfunctions.output_cpp_common import TestSolver031
from ikbtleaves.disambiguate import TestSolver032
from ikbtfunctions.ik_robots import TestSolver034
from ikbtfunctions.output_checked_python import TestSolver035
from ikbtfunctions.solution_keys import TestSolver036
from ikbtbasics.subspace import TestSolver037
from ikbtleaves.redundancy import TestSolver038
from ikbtbasics.nullspace import TestSolver039


import b3 as b3          # behavior trees

((th_1, th_2, th_3, th_4, th_5, th_6)) = sp.symbols(('th_1', 'th_2', 'th_3', 'th_4', 'th_5', 'th_6'))
((d_1, d_2, d_3, d_4, d_5, d_6)) = sp.symbols(('d_1', 'd_2', 'd_3', 'd_4', 'd_5', 'd_6'))

possible_unkns = set([th_1, th_2, th_3, th_4, th_5, th_6, d_1, d_2, d_3, d_4, d_5, d_6]) #didn't count th_XY

class TestIkClass(unittest.TestCase):

    def test_SOA_idsub_1(self):
            
        
        ############################################################3
        #
        #  basic sum of angles identification and substitution testing:
        #
        s = 'Basic Sum of Angles Testing'
        print('\n\n ' + s + '\n\n')
        
        sp.var('a1 a2 a3')   # note subscripts required
        
        vars01 = [kc.unknown(a1), kc.unknown(a2), kc.unknown(a3)]
        
        i=1
        for v in vars01:   # variables need an index to place them in mechanism order
                        #   must start with 1 for DH/Craig compatibility 
            v.n = i
            i+=1 
    
        term1 = sp.sin(a1+a2)
        term2 = sp.sin(a1+a2+a3)
        # normally sum_of_angles_sub is used in the context of a Robot Object
        #  (which holds results).  So lets make one:
        rtest = Robot()
        term1a, newj, newe = sum_of_angles_sub(rtest,term1, vars01)
        fs = ' new equation not correctly established'
        assert str(newj.symbol) == 'th_12', fs
        print('new eqn', newe)
        term2a, newj, newe = sum_of_angles_sub(rtest,term2, vars01)
        assert str(newj.symbol) == 'th_123', fs
        print('new eqn', newe)
        
        fs = 'Sum of angles: basic test fail'
        assert term1a == sp.sin(th_12), fs
        assert term2a == sp.sin(th_123), fs
        

    def test_SOA_idsub_2(self):
            
        #####################################################################
        #
        #   Problem-specific SOA test
        #

        s = 'Problem Specific Sum of Angles Testing'
        print('\n\n ' + s + '\n\n')
        
        sp.var('Px Py Pz')
        unks01 =  [kc.unknown(th_1), kc.unknown(th_2), kc.unknown(th_3), kc.unknown(th_4), kc.unknown(th_5), kc.unknown(th_6)]
        rtest = Robot()
        i=1
        for v in unks01:   # variables need an index to place them in mechanism order
                        #   must start with 1 for DH/Craig compatibility 
            v.n = i
            i+=1 


        # set up a specific term which should fire the sum-of-angle sub.
        eqnterm = Px*sp.sin(th_2 + th_3 + th_4)*sp.cos(th_1) + Py*sp.sin(th_1)*sp.sin(th_2 + th_3 + th_4) + Pz*sp.cos(th_2 + th_3 + th_4) - a_2*sp.sin(th_3 + th_4) - a_3*sp.sin(th_4) - d_1*sp.cos(th_2 + th_3 + th_4)
        
        term2, newj, newe = sum_of_angles_sub(rtest,eqnterm, unks01)
        if newj:
            unks01.append(newj)
        if newe:
            print(' NEW Equation: ', newe)
            
        print('--- before SOA')
        print(eqnterm)
        print('--- after SOA')
        print(term2)
        print('---')
        print('new unknown list: ', unks01)
        
        fs = 'FAIL problem specific SOA tests'
        print('====== term 2')
        print(term2)
        print('=============')
        assert kc.unknown(th_234) in unks01, fs
        assert kc.unknown(th_34) in unks01, fs
        correctString = 'Px*sin(th_234)*cos(th_1) + Py*sin(th_1)*sin(th_234) + Pz*cos(th_234) - a_2*sin(th_34) - a_3*sin(th_4) - d_1*cos(th_234)'
        print('----- Correct:')
        print(correctString)
        print('--------------')
        #  THIS ONE HAS FAILED INTERMITTENTLY in the past, and has been
        #  reliable through 2026.  The failure was the 3-way sum-of-angles
        #  substitution not firing, leaving terms like (th_2 + th_34) in place
        #  of th_234.  If it fails again, that is the shape to look for -- and
        #  since it comes and goes, run it several times before concluding it
        #  is fixed.
        assert str(term2) == correctString, fs
    
    def test_SOA_idsub_3(self):
            
        #####################################################
        #
        #  advanced SOA testing 
        #
        # Generate some SUM of Angles Kin eqns using a full robot
        #  arm which is known to have them. (Simplified UR5)
        
        s = 'Advanced Sum of Angles Testing: DH parameters/UR5'
        print('\n\n ' + s + '\n\n')
        
        
        dh = sp.Matrix([
                [    0    ,    0 ,  d_1 ,     th_1  ],  # based on UR5 but simplified
                [-sp.pi/2 ,    0 ,   0  ,     th_2  ],
                [    0    ,   a_2,   0  ,     th_3  ],
                [    0    ,   a_3,   0  ,     th_4  ],
                [ sp.pi/2 ,   0 ,    0  ,     th_5  ],
                [ sp.pi/2 ,   0 ,    0  ,     th_6  ]
                ])
        vv = [1,1,1,1,1,1]

        variables =  [kc.unknown(th_1), kc.unknown(th_2), kc.unknown(th_3), kc.unknown(th_4), kc.unknown(th_5), kc.unknown(th_6)]
        i=1
        for v in variables:
            v.n = i   # set the variable index (joint number)
            i += 1

        params = [d_1, a_2, a_3]
        pvals = {d_1:1, a_2:1,  a_3:1}  # meters

        robot = 'SOA Test Robot'

        [m, R, tmpvars] = kinematics_pickle(robot, dh, params, pvals, vv, variables)

        variables = tmpvars
        R.name = robot
        R.params = params

        ##   check the pickle in case DH params were changed
        check_the_pickle(m.DH, dh)   # check that two mechanisms have identical DH params

        print('\n the variables: ', variables)
        assert len(variables) == 9, 'wrong number of variables'
        print('\n\n')

        # ###   Temp code:  manually review all the FK matrix equations(!)
        # eqn = 0
        # row = 2
        # col = 3
        # print('Equations: ')
        # enbr = 0
        # for eqn in R.mequation_list:
        #     print(enbr, ':  ', eqn.Td[row,col], '    =    ', eqn.Ts[row,col])
        #     enbr += 1
        # print('\n\n\n')
        # ###


        
        #  Now we test some expected RHS results
        sp.var('A1 A2') # two possible answers

        # Assertion 1
        k = 0   # equation
        i = 0   # row
        j = 0   # col
        A1 = R.mequation_list[k].Ts[i,j]
        # expected correct answer: (contains a 3-way SOA: th_234)
        A2 = -(sp.sin(th_1)*sp.sin(th_5) - sp.cos(th_1)*sp.cos(th_234)*sp.cos(th_5))*sp.cos(th_6) + sp.sin(th_234)*sp.sin(th_6)*sp.cos(th_1)

        #print('\n\n\n')
        #print('--- (round 3.1)')
        #print(A1)         
        #print('---')
        #print(A2)
        #print('---')
        #print(sp.simplify(A1-A2))
        #print('\n\n\n')
        
        fs = 'ik_classes: sum_of_angles_transform FAILS 3-way sum'
        assert sp.simplify(A1-A2)== 0, fs 

        # Assertion 2
        sp.var('Px Py Pz')
        k = 5   # equation
        i = 2   # row
        j = 3   # col
        A1 =  R.mequation_list[k].Td[i,j]
        # expected correct answer:
        A2 =  Px*sp.sin(th_234)*sp.cos(th_1) + Py*sp.sin(th_1)*sp.sin(th_234) + Pz*sp.cos(th_234) - a_2*sp.sin(th_34) - a_3*sp.sin(th_4) - d_1*sp.cos(th_234)


        #
        #   This test is just NOT passing.  Problem is a previously defined
        #   th_34 can override a subsequently found th_234 such that
        #    (th_2+th_3+th_4) --> (th_2+th34) instead of (th_345)
        #     BH 17-Dec-21
        #
        

        #print('\n\n\n')
        #print('--- (round 3.2)')
        #print(A1)         ##   failing to substitute 3-way SOA right now
        #print('---')
        #print(A2)
        #print('---')
        #print(sp.simplify(A1-A2))
        #print('\n\n\n')
        
        #   Need to restore this test!!!!    TBD  HACK
        #assert sp.simplify(A1-A2)==0, fs+' 002'



    def test_atansubs(self):
        #
        #   Test correct behavior of substitution in the sp.atan2(y,x) function.
        #
        sp.var('a b c d e')
        a = sp.atan2(b,c)   # make sure this function compiles
        a.subs(b,e), ' (Expect atanw(e, c))'
        self.assertEqual(a.subs(b,e), sp.atan2(e,c))

    def test_unknown(self):
       ####Test unknown class
        ua = unknown(a)
        ub = unknown(b)
        fs = ' unknown object element "solved" FAIL'
        self.assertEqual(ua.solved,False, fs)
        ub.solved = True
        self.assertEqual(ub.solved,True, fs)

    def test_matrixequation(self):
             ##Test matrix_equation class
            T1 = ik_lhs()
            T2 = sp.zeros(5)
            T2[1,1] = a   # note: a = atan2(b,c) above
            T2[1,2] = a+b
            T2[2,2] = sp.sin(c)
            T2[2,3] = l_1*sp.sin(d) + 2*l_2*sp.cos(d)
            T2[3,1] = c+sp.cos(c)*l_1
            tme = matrix_equation(T1,T2)
            sp.var('e22 ')
            fs = 'Matrix Equation Class, FAIL'
            self.assertEqual(tme.Ts[1,1],a, fs)
            self.assertEqual(tme.Td[1,1],sp.var('r_22'), fs)
            self.assertEqual(tme.Ts[1,2],a+b, fs)
            self.assertEqual(tme.Ts[2,2],sp.sin(c), fs)
            self.assertEqual(tme.Ts[2,3],l_1*sp.sin(d)+2*l_2*sp.cos(d), fs)

    def test_equationsorting(self):
        e1 = kequation(l_1, sp.sin(th_1) + sp.cos(th_1)*l_1)
        e2 = kequation(l_2, sp.sin(th_1))
        e3 = kequation(l_3, sp.sin(th_1) + sp.cos(th_1)*l_1 + sp.cos(th_3)*l_2)
        l = [e1, e2, e3]

        l = erank(l)  # should sort in place by increasing length of expression
                      # also erank returns a new instance of the sorted list

        self.assertEqual(l,[e2, e1, e3], ' Equation length sorting FAIL')

    def test_unkhash(self):
        # unknown class hash function testing
        a = unknown(th_1)
        b = unknown(th_1)
        c = set()
        c.add(a)
        c.add(b)
        self.assertEqual(len(c),1, "hashing (unknown/variable) class fail")

class TestSolvers(unittest.TestCase):
    def setUp(self):
        self.DB = False  # debug flag
        return


def run_test_IK_class():
    suite1 = unittest.TestLoader().loadTestsFromTestCase(TestIkClass)
    print('\n\n>>>>>>>>>>>>>>>>>>>>  Test ik_classes >>>>>>>>>>>>>>>>>>>>\n')
    unittest.TextTestRunner(verbosity=2).run(suite1)

if __name__ == '__main__':
    HTML = False
    if (len(sys.argv) > 1):
        if(str(sys.argv[1]) == 'html'):
            HTML = True
            sys.argv = sys.argv[:-1] # delete html arg (but rest go to HTMLTestRunner)
        else:
            print('invalid arguments: ', sys.argv, file=sys.stderr)
            quit()

    #####################################################################
    # set up the test suites
    #
    #   Tests of basic classes
    suite1 = unittest.TestLoader().loadTestsFromTestCase(TestIkClass)
    suite1.addTest(TestSolver008())   # kin_cl.py   # basic kinematics classes

    # test the leaves (id/solvers)
    suite2 = unittest.TestLoader().loadTestsFromTestCase(TestSolver001)  # sincos_solver.py
    suite2.addTest(TestSolver002())  # algebra_solver.py
    suite2.addTest(TestSolver003())  # sinANDcos_solver.py
    suite2.addTest(TestSolver004())  # tan_solver.py
    suite2.addTest(TestSolver005())  # two_eqn_m7.py  # simultaneous equations
    suite2.addTest(TestSolver011())  # rank_leaf.py   # ranking tan vs sin/cos

    # test the transforms and misc. tests
    suite3 = unittest.TestLoader().loadTestsFromTestCase(TestSolver006)  # sub_transform.py
    suite3.addTest(TestSolver010())   # x2y2_transform.py
    suite3.addTest(TestSolver007())   # updateL.py  # updating matrix equation lists
    suite3.addTest(TestSolver012())   # invariant_gen.py  # kinematic invariants
    suite3.addTest(TestSolver013())   # bt_assembly.py    # shape of the real tree
    suite3.addTest(TestSolver014())   # comp_detect.py    # termination / give up cleanly
    suite3.addTest(TestSolver015())   # output_latex.py   # per-link transform section
    suite3.addTest(TestSolver016())   # symbolic_loop.py   # outer solve loop + exit status
    suite3.addTest(TestSolver017())   # output_gen.py      # codegen leaf, default OFF
    suite3.addTest(TestSolver018())   # hybrid_ik.py       # hybrid geometry + branch gate
    suite3.addTest(TestSolver019())   # dh_analysis.py     # Pieper triples + simplification cost
    suite3.addTest(TestSolver020())   # clear_state.py     # state hygiene at each solver head
    suite3.addTest(TestSolver021())   # progress.py       # per-pass ledger, no ETA, sympy meter
    suite3.addTest(TestSolver022())   # numeric_ik.py     # damped least squares refinement
    suite3.addTest(TestSolver023())   # parallel_triple.py # 3 parallel axes transform
    suite3.addTest(TestSolver024())   # output_hybrid_python.py # hybrid codegen vs. the library
    suite3.addTest(TestSolver025())   # subexpressions.py  # naming long subexpressions
    suite3.addTest(TestSolver026())   # texwidth.py       # which equations overflow the page
    suite3.addTest(TestSolver027())   # assigner_leaf.py  # promote a DETERMINED unknown
    suite3.addTest(TestSolver028())   # onevar_ik.py      # rank + install a known variable
    suite3.addTest(TestSolver029())   # output_onevar_python.py # the 1-D search
    suite3.addTest(TestSolver030())   # ik_classes.py     # COLD fk cache + staleness guards
    #  The class numbers must all differ.  This file does
    #  `from <leaf> import *` for every leaf, so two test classes sharing a
    #  name would leave one of them shadowed and never run.
    suite3.addTest(TestSolver031())   # output_cpp_common.py # the C++ generator
    suite3.addTest(TestSolver032())   # disambiguate.py   # unused equations decide a branch
    suite3.addTest(TestSolver033())   # ik_classes.py     # equation registry (--long)
    suite3.addTest(TestSolver034())   # ik_robots.py      # Robot_Models/*.json loader
    suite3.addTest(TestSolver035())   # output_checked_python.py # checked and repaired IK modes
    suite3.addTest(TestSolver036())   # solution_keys.py  # the key table vs. ikbt_types.h
    suite3.addTest(TestSolver037())   # subspace.py       # generic rank from the DH table
    suite3.addTest(TestSolver038())   # redundancy.py     # the rank gate and its leaves
    suite3.addTest(TestSolver041())   # ik_classes.py     # sums of angles of any length
    suite3.addTest(TestSolver042())   # output_redundant_python.py # the redundant search
    suite3.addTest(TestSolver039())   # nullspace.py      # null space, guards, merits
    suite1.addTest(TestSolver009())   # helperfunctions.py

    if(not HTML):
        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test ik_classes >>>>>>>>>>>>>>>>>>>>\n')
        unittest.TextTestRunner(verbosity=2).run(suite1)
        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test ID/Solver nodes>>>>>>>>>>>>>>>>>>>>\n')
        unittest.TextTestRunner(verbosity=2).run(suite2)
        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test transforms and misc nodes >>>>>>>>>>>>>>>>>>>>\n')
        print(' (please be patient - slower tests)')
        unittest.TextTestRunner(verbosity=2).run(suite3)
    else:
       # output to a file
        projdir = 'IKBT/'
        testfname =  projdir + 'IKBT_testreport.html'
        try:
            fp = open(testfname, 'w')
        except:
            print('leavestest.py: Trouble opening file ',testname)
            quit()
            
        buffer =  StringIO()

        #print '\n     Opening for html output: '+testfname+'\n'
        print('\n     Opening StringIO() \n')
        html_runner = HTMLTestRunner.HTMLTestRunner(buffer,
                    title='IK-BT unit tests',
                    description='IK-BT Unit test results.'
                    )

        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test ik_classes >>>>>>>>>>>>>>>>>>>>\n')
        html_runner.title = 'IK-BT Kinematics Classes'
        html_runner.run(suite1)
        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test ID/Solver nodes>>>>>>>>>>>>>>>>>>>>\n')
        html_runner.title = 'IK-BT Solvers (leaves)'
        html_runner.run(suite2)
        print('\n\n>>>>>>>>>>>>>>>>>>>>  Test transforms and misc nodes >>>>>>>>>>>>>>>>>>>>\n')
        print(' (please be patient - slower tests)')
        html_runner.title = 'IK-BT Transforms'
        html_runner.run(suite3)
        print(' ****************************', file=fp)
        print(buffer.getvalue(), file=fp)
        fp.close()



