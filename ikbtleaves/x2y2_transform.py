#!/usr/bin/python
#
#   x2z2
#     BT Nodes for Testing, ID, Solving
#

#   Solve using the x^2 + y^2 method Craig uses
#      for puma joint 2 (eqn 4.65 p 118)
#
#    BH    2/2/17
#
#    BH : Dec-21:  SIMPLIFY!    After squaring and summing,
#       if a one-unk equation is identified, just add
#       it to the list of one-unk equations (in a persistent way).
#
#     To reflect this change we rename it to x2y2_transform!

#     also please forgive occasional references to x2z2 instead of x2y2
#        they are the same!!
#

# Copyright 2021 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
import sympy as sp  
import numpy as np
from sys import exit

from ikbtfunctions.helperfunctions import *
from ikbtbasics.kin_cl import *
from ikbtbasics.ik_classes import *     # special classes for Inverse kinematics in sympy
from ikbtfunctions.ik_robots import *


 
sp.var('th_23 Px Py Pz')

class test_x2z2(b3.Action):    # tester for your ID    
   def tick(self, tick):
       
    test_number = tick.blackboard.get('test_number')
    assert(test_number in [1, 2]), ' BAD TEST NUMBER'
    
    if(test_number == 1):
        #  Simplistic test in which we
        # just set up bb data for testing  (not really a test!)
        Td = ik_lhs()      # basic LHS template for TEST
        Ts = sp.zeros(4)
        
        
        Td[0,3] =  sp.cos(th_1)*Px + sp.sin(th_1)*Py
        Ts[0,3] =  a_3*sp.cos(th_23) - d_4*sp.sin(th_23) + a_2 * sp.cos(th_2)

        Td[2,3] =  -Pz
        Ts[2,3] =  a_3*sp.sin(th_23) + d_4*sp.cos(th_23) + a_2 * sp.sin(th_2)
    
        testm = matrix_equation(Td,Ts)        
        R = Robot()
        R.mequation_list = [testm]
        
        ud1  = unknown(th_1)
        uth2 = unknown(th_2)
        uth3 = unknown(th_3)
        uth23 = unknown(th_23)
        uth4 = unknown(th_4)
        uth5 = unknown(th_5)
        
        variables = [ud1, uth2, uth23, uth3, uth4, uth5]
        
        ud1.solutions.append(a_3) # placeholder
        ud1.nsolutions = 1
        ud1.set_solved(R,variables)  # needed for this test
        #uth23.set_solved(R,variables)  # needed for this test
        
        R.sum_of_angles_transform(variables)        # should add th_23=th_2+th_3 to list
 
        [L1, L2, L3p] = R.scan_for_equations(variables)  # lists of 1unk and 2unk equations
        
        tick.blackboard.set('eqns_1u', L1)
        tick.blackboard.set('eqns_2u', L2)
        tick.blackboard.set('eqns_3pu', L3p)
              
        tick.blackboard.set('unknowns',variables)
        tick.blackboard.set('Robot',R)
        return b3.SUCCESS
    
    if(test_number == 2):
        # tests in the context of the full Puma solution
        #
        #
        #   The famous Puma 560  (solved in Craig)
        # 
        robot = 'Puma'
        [dh_Puma560, vv_Puma,  params_Puma, pvals_Puma, unk_Puma] = robot_params('Puma') 
             
        dh = dh_Puma560
        vv = vv_Puma
        variables = unk_Puma  # variables aka unknowns
        params = params_Puma
        pvals = pvals_Puma

        ################## (all robots) ######################
        #  Chain positions, via the helper that exists for exactly this.
        #  unknown.n == 0 means UNSET, and get_variable_index() calls quit() on
        #  it mid sum-of-angles scan;  number_unknowns() is 1-based and is what
        #  ik_robots documents as mandatory for any unknown list built outside
        #  robot_params(), tests included.
        #
        #  Numbering from 1, not 0:  n == 0 means UNSET, so starting at 0
        #  would stamp "unset" onto th_1.  Only the RECOMPUTE path runs the
        #  SOA scan that reads .n, so a warm Puma pickle hides the mistake.
        variables = number_unknowns(variables)

        print('Testing x2z2transform with Puma Kinematics')
        # read kinematic model from pickle file / or compute it from scratch
        [M, R, variables ] = kinematics_pickle(robot, dh, params, pvals, vv, variables)

        ##   check the pickle in case DH params were changed in robot_params making the 
        #       pickle obsolete.
        check_the_pickle(dh_Puma560, M.DH) 
        
        R.name = 'Puma x2z2 Test Robot' 
        # set th_1 to solved 
        variables [0].solutions.append(a_3)
        variables [0].nsolutions = 1
        variables [0].set_solved(R,variables )  # needed for this test
        
        print('x2z2 setup for Test 2: generate SOA equations:\n')
        R.sum_of_angles_transform(variables )        # should add th_23=th_2+th_3 to list
        [L1, L2, L3p] = R.scan_for_equations(variables )  # lists of 1unk and 2unk equations
        
        tick.blackboard.set('eqns_1u', L1)
        tick.blackboard.set('eqns_2u', L2)
        tick.blackboard.set('eqns_3pu', L3p)
              
        tick.blackboard.set('unknowns', variables )
        tick.blackboard.set('Robot', R)
    
        return b3.SUCCESS


class x2z2_transform(b3.Action):     
    # Eff Dec 2021, x2z2 is NOW a transform which only generates a 1-unk equation
    # for *other* leaves to solve. 
    def __init__(self):
        super().__init__()             
        self.SolvedOneFlag = False      # set once this leaf has worked;  the early-out
                                        #   that read it is commented out in tick()

    def tick(self, tick):
        #if self.SolvedOneFlag:           #  we will only get lucky with this method once (HACK!)
            #print(' we already used x2z2 method')
            #return b3.FAILURE
        unknowns = tick.blackboard.get('unknowns')   # the current list of unknowns
        R = tick.blackboard.get('Robot')
        one_unk = tick.blackboard.get('eqns_1u')
        two_unk = tick.blackboard.get('eqns_2u') 
        more_unk = tick.blackboard.get('eqns_3pu') 

        u = tick.blackboard.get('curr_unk')
        
        if(self.BHdebug):
            print("x2z2, running: ", self.Name)
            print('len(3p): ', len(more_unk))
            print('len(2): ', len(two_unk))
            print('len(1): ', len(one_unk))
            print("currently looking at: ", u.symbol)
        
        solved = False    
        
        f1 = False
        f2 = False

        eqn_ls = []
        

        # note: x2y2 is somewhat costly,  
        #  This is a hack exploiting it seems to be needed only for
        #   Th 2 or Th_3 on the Puma and Kawasaki robot
        #  Operator precedence bug: this was
        #      if not u.symbol == th_3 or u.symbol == th_2 :
        #  which parses as  (not (u.symbol == th_3)) or (u.symbol == th_2)
        #  and so returned FAILURE for th_2 as well -- the 'or' clause was dead
        #  and only th_3 ever got through, despite the comment above saying the
        #  method is needed for Th_2 or Th_3.
        if u.symbol not in (th_2, th_3):
            return b3.FAILURE

            
        for e in (two_unk): # only two-unk list is enough
            tmp = e.RHS + e.LHS
            if (tmp.has(Py) or tmp.has(Px) or tmp.has(Pz)):
                eqn_ls.append(e)

        found = False

            
        if (self.BHdebug):
            print("found potential eqn list: ", len(eqn_ls))
            print(eqn_ls)
            
        
        # find any two equations and add their squares of each side
        #   ( we can't count on just [0,3],[2,3])
        #
        for i in range(len(eqn_ls)):  
            eqn1 = eqn_ls[i]
            r1 = eqn1.RHS
            l1 = eqn1.LHS
            for j in range(i+1, len(eqn_ls)):
                eqn2 = eqn_ls[j]
                r2 = eqn2.RHS
                l2 = eqn2.LHS
                
                if (self.BHdebug):
                    print("currently evaluating: ")
                    print(eqn1)
                    print(eqn2)
                    print("\n")
                    
                temp_l = l1*l1 + l2*l2
                temp_l = temp_l.simplify()
                
                if count_unknowns(unknowns, temp_l) == 0:
                    
                    temp_r = r1*r1 + r2*r2

                    temp_r = temp_r.simplify()
                    
                    #  Expand every sum-of-angles variable back into its
                    #  joints:  the fixed table covers th_12 .. th_456, and
                    #  R.kequation_aux_list holds the ones this arm's scan
                    #  made (th_1234, th_67, ...).
                    expand = dict(soa_expansions)
                    expand.update({e.LHS: e.RHS
                                   for e in getattr(R, 'kequation_aux_list', [])
                                   if isinstance(e.LHS, sp.Symbol)})
                    temp_r = temp_r.subs(expand)
                    
                    temp_r = temp_r.simplify()
                

                    if count_unknowns(unknowns, temp_r) == 1:
                        print("X2Z2 found a useful eqn!")
                        found = True
                if found:
                    break
            if found:
                break

        if not found:
            print("x2y2 did not find suitable eqns")
            return b3.FAILURE
        
        # find the current unknown
        #   temp_r was accepted above because count_unknowns() == 1, i.e. it
        #   holds exactly one UNSOLVED unknown -- that is the one we want.
        #   Take the FIRST unsolved match and stop.  Assigning on every
        #   match and keeping the last one can land on an already-solved
        #   unknown that also appears in temp_r, after which the new equation
        #   is never appended although the leaf reports SUCCESS.  The loop
        #   variable is `uu`, not `unknown`, so it cannot hide the imported
        #   class of that name.
        target = None
        for uu in unknowns:
            if temp_r.has(uu.symbol) and not uu.solved:
                target = uu
                if self.BHdebug: print('x2y2: The unknown variable is: ', uu.symbol)
                break
        if target is None:
            print('x2y2: no unsolved unknown in the new equation - discarding')
            return b3.FAILURE

        ######################################### NEW ###############
        ##  NEW  instead of solving it here, we just put it in the list
        # of one-unknown equations so that some other leaf can solve it
        #   (the search above has already required an unsolved unknown, so
        #    no further test is needed here)
        target.solvemethod += 'x2z2 transform and ' # only part of soln.
        R.kequation_aux_list.append(kc.kequation(temp_l,temp_r))
        R.register(R.kequation_aux_list[-1],
                   'squaring and adding two equations (Craig eq. 4.65)',
                   parents=[eqn1, eqn2])
        #############################################################
        tick.blackboard.set('Robot', R)
        tick.blackboard.set('unknowns',unknowns)   # the current list of unknowns
        self.SolvedOneFlag = True
         # we have a new 1-unk equation for other leafs to solve
         #   but nothing new is solved yet.
        return b3.SUCCESS  
       
#######################################################################
#  Test code:
class TestSolver010(unittest.TestCase):
    def setUp(self):
        self.DB = True  # debug flag
        print('\n\n============  Setup to Test x2z2 Transform  ==================')
        return
    
    def runTest(self):
        self.test_x2y2B_th2_is_not_rejected()
        self.test_x2z2()

    def test_x2y2B_th2_is_not_rejected(self):
        '''Regression: the leaf's own comment says the method is needed for
           "Th 2 or Th_3", but the guard was

               if not u.symbol == th_3 or u.symbol == th_2 :  return FAILURE

           which parses as (not (sym == th_3)) or (sym == th_2) -- so th_2 was
           REJECTED and the 'or' clause was dead.  Only th_3 ever got through.

           Same set-up as test 1 below (cheap -- no Puma kinematics), just
           assigned to th_2 instead of th_3.  Before the fix this returned
           FAILURE immediately; now it must get through and emit the new
           one-unknown equation.'''
        fs = ' x2y2 th_2-rejected FAIL'
        ik_tester = b3.BehaviorTree()
        setup = test_x2z2();          setup.Name = 'Setup'
        work  = x2z2_transform();     work.Name  = 'x2z2 ID/Transform'
        ik_tester.root = b3.Sequence([setup, work])

        bb = b3.Blackboard()
        bb.set('test_number', 1)
        bb.set('curr_unk', unknown(th_2))       # <-- th_2, not th_3
        status = ik_tester.tick("x2y2 with th_2 assigned", bb)

        self.assertEqual(status, b3.SUCCESS,
                         fs + ' (leaf rejected th_2 out of hand)')
        R = bb.get('Robot')
        self.assertGreater(len(R.kequation_aux_list), 0,
                           fs + ' (no new equation was emitted)')
        #  the emitted equation must be usable: exactly one unsolved unknown
        unkns = bb.get('unknowns')
        newe = R.kequation_aux_list[-1]
        self.assertEqual(count_unknowns(unkns, newe.RHS), 1,
                         fs + ' (emitted equation is not a 1-unknown equation)')
        ntests = 0
        for u in unkns:
            if 'x2z2 transform' in u.solvemethod:
                ntests += 1
        self.assertEqual(ntests, 1,
                         fs + ' (expected exactly one variable credited to x2z2,'
                              ' got %d)' % ntests)

    def test_x2z2(self): 
        ik_tester = b3.BehaviorTree()  # two leaves to 1) setup test 2) carry out test
        bb = b3.Blackboard()
        
        ###   A BT node to set everything up for tests
        x2z2_setup = test_x2z2()     # fcn can set up test 2 ways
        #x2z2_setup.BHdebug = True
        x2z2_setup.Name = "Setup"
        
        ###   BT node for the actual tests
        x2z2_work = x2z2_transform()   #  same node on two different setups
        x2z2_work.Name = "x2z2 ID/Transform"
        #x2z2_work.BHdebug = True 
        
        test = b3.Sequence([x2z2_setup, x2z2_work])
        ik_tester.root = test
        
        print('')
        print('              = = =    Test 1   = = = ') 
        print('')
        bb.set('test_number', 1)
        bb.set('curr_unk', unknown(th_3)) 
        #  this was set by test 1 and needs to be cleared
        x2z2_work.SolvedOneFlag = False   # reset the SolvedOneFlag
        ik_tester.tick("test x2z2 Transform (1)", bb)
        
        unkns = bb.get("unknowns")
        
        fs = 'x2z2 id/transform Test 1 FAIL'
        ntests = 0
        for u in unkns: 
            if(u.symbol == th_3):    # the special unknown for this test
               # all we are testing is that x2y2 claims that it has added
               #  a new (but simpler) equation to the list unsolved equations
               assert 'x2z2 transform' in u.solvemethod, fs 
        
        print('      x2z2 PASSED test 1')
        print('')
        print('              = = =   Test X2Z2 transform (Puma)  = = = ')
        print('')
        
        bb = b3.Blackboard()         # clear the previous bb
        bb.set('test_number', 2)     # set up Puma kinematics this time
        bb.set('curr_unk', unknown(th_3))
        ik_tester.tick("test x2z2 transform (2)", bb)
            
        unkns = bb.get("unknowns")
        
        fs = 'x2z2 id/transform Test 2 (Puma)   FAIL'
        ntests = 0
        for u in unkns: 
            if(u.symbol == th_3):
                assert 'x2z2 transform' in u.solvemethod, fs 
                
                
        print('\n\n              X2Z2 transform PASSED all tests\n\n') 
         
#
#    Can run your test from command line by invoking this file
#

def run_test():
    print('\n\n===============  Test X2Y2 transform=====================r')
    testsuite = unittest.TestLoader().loadTestsFromTestCase(TestSolver010)
    unittest.TextTestRunner(verbosity=2).run(testsuite)

if __name__ == "__main__":
    
    print('\n\n===============  Test X2Y2 transform=====================m')
    testsuite = unittest.TestLoader().loadTestsFromTestCase(TestSolver010)
    unittest.TextTestRunner(verbosity=2).run(testsuite)
   


