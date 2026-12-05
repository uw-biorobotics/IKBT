#!/usr/bin/python
#
#     Forward kinematics and Jacobian only, for a named robot
#
#        python3 fkOnly.py <RobotName>       ( no argument -> Raven-II )

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import sympy as sp
from sys import exit, argv
import pickle     # for storing pre-computed FK eqns
import unittest

# modified by BH, local version in current dir
import b3 as b3          # behavior trees

# local modules

import ikbtfunctions.helperfunctions as hf
import ikbtfunctions.output_latex as ol
import ikbtfunctions.output_python as op
import ikbtfunctions.output_cpp_common as occ
from   ikbtfunctions.ik_robots import *   # the robot models

TEST_DATA_GENERATION = False

sp.init_printing()

if not TEST_DATA_GENERATION:
    print("")
    print("          Generating Forward Kinematics & Jacobian Only ")
    print("")
    print("")
else:
    print('-'*50)
    print("")
    print("          Generating IKBT TEST DATA only ")
    print("")
    print("          (for production: line 32: TEST_DATA_GENERATION = False)")
    print("")
    print('-'*50)

# generic variables for any manipulator
((th_1, th_2, th_3, th_4, th_5, th_6)) = sp.symbols(('th_1', 'th_2', 'th_3', 'th_4', 'th_5', 'th_6'))
((d_1, d_2, d_3, d_4, d_5, d_6)) = sp.symbols(('d_1', 'd_2', 'd_3', 'd_4', 'd_5', 'd_6'))
((h,l_0, l_1, l_2, l_3, l_4)) = sp.symbols(('h','l_0', 'l_1', 'l_2', 'l_3', 'l_4'))
((a_2, a_3)) = sp.symbols(('a_2', 'a_3'))
sp.var('Px Py Pz')


#
#     Robot Parameters
#
if len(argv) == 1:  # no argument - use default
    #robot = 'Puma'
    #robot = 'Chair_Helper'
    #robot = 'Khat6DOF'
    robot = 'Raven-II'

elif len(argv) == 2:
    robot = str(argv[1])

print('')
print('')
print('             Working on '+robot)
print('')
print('')

#   Get the robot model
#   Cached FK:  computes the kinematic equations only if fk_eqns/ has no
#   usable pickle for this robot.
try:
    [dh, vv, params, pvals, unknowns] = robot_params(robot)  # Robot_Models/<robot>.json
    confirm_lengths(robot)          # lengths are metres:  a total that looks
                                    # like mm or inches is queried here
    [M, R, unknowns] = kinematics_pickle(robot, dh, params, pvals, vv, unknowns)
except RobotModelError as e:
    print(f'\n{e}\n')
    exit(1)

R.name = robot
R.params = params
R.variables = unknowns

##   check the pickle in case DH params were changed
dhp = M.DH
check_the_pickle(dhp, dh)   # check that two mechanisms have identical DH params

print('Generating Python code ...')
op.output_FK_python_code(R)   # FK and Jacobian are both complete by here

#  ... and the numeric C++ pair.  A DIFFERENT ARTIFACT from the line above,
#  not a translation of it:  output_FK_python_code() writes a readable
#  module-level dump of the symbolic T_06 with dummy joint values, and this
#  writes CodeGen/Cpp/<Robot>CppCode/FK_numeric<Robot>.h -- fk_<Robot>(q) and
#  jacobian_<Robot>(q), with the parameters baked in.  The names differ for
#  that reason;  sharing one would mean whichever ran last replaced the other.
#
#  DEGRADES TO A WARNING.  It needs every parameter to have a numeric value,
#  and a robot whose pvals are incomplete is a perfectly good subject for
#  symbolic FK.  Losing the whole run over the bonus artifact would be wrong.
print('Generating C++ code ...')
try:
    print('   wrote', occ.write_fk_module_cpp(
        M, R.name, jacobian=True,
        what='Forward kinematics and Jacobian for %s' % R.name))
except Exception as e:
    print('   no C++ FK module -- %s: %s' % (type(e).__name__, e))

if TEST_DATA_GENERATION:
    # Now we're going to save some results for use in tests.
    print(' Storing results for test use')
    test_pickle_dir = 'Test_pickles/'
    name = test_pickle_dir + R.name + 'test_pickle.p'
    with open(name,'wb') as pf:
        pickle.dump( [R, unks], pf)
    quit()

ol.output_FK_equations(R)  # output Latex.

 


print('End of Forward Kinematics Computation Job')


