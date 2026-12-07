#!/usr/bin/python
#
#     Full IK solution of a named robot.
#
#   Command-line front end only.  The pipeline is in ikbtfunctions/ik_driver.py
#   and the behavior tree in ikbtfunctions/bt_assembly.py, so importing either
#   does not trigger a solve.
#
#        python3 ikSolver.py <RobotName> [--perf] [--long] [--special]   ( no argument -> Wrist )
#
#   --perf  report per-call sympy timings, and name each slow call AS IT
#           HAPPENS.  That heartbeat is the only thing that can print from
#           inside a blocking sp.simplify(), so it is what to reach for when
#           a robot looks hung.  Off by default: the extra lines bury the
#           per-pass progress report.
#
#   --long  (or --longreport)  the report's "Solutions in Generic Form" shows,
#           under each solution, the equation(s) it was solved from and where
#           each came from:  an element of one of the matrix equations, or a
#           transform of other equations.
#
#   --special  after the solve, solve the arm again on each clean degenerate
#           condition (special cases, redundancy_design.md §4.7), for
#           solve_<R>(T, repair=True) to use.  Off by default while stage S4b
#           is built.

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

import ikbtfunctions.ik_robots as ikr
import ikbtfunctions.ik_driver as ik_driver
from ikbtfunctions.ik_driver   import (run_solver,
                                       print_solved_equations, ensure_logdir,
                                       solved_anything)
from ikbtfunctions.bt_assembly import build_default_bt
from ikbtfunctions.progress    import enable_sympy_meter

TEST_DATA_GENERATION = False

sp.init_printing()

# generic variables for any maniplator
((th_1, th_2, th_3, th_4, th_5, th_6)) = sp.symbols(('th_1', 'th_2', 'th_3', 'th_4', 'th_5', 'th_6'))
((d_1, d_2, d_3, d_4, d_5, d_6)) = sp.symbols(('d_1', 'd_2', 'd_3', 'd_4', 'd_5', 'd_6'))
((h,l_0, l_1, l_2, l_3, l_4)) = sp.symbols(('h','l_0', 'l_1', 'l_2', 'l_3', 'l_4'))
((a_2, a_3)) = sp.symbols(('a_2', 'a_3'))
sp.var('Px Py Pz')


def banner():
    if not TEST_DATA_GENERATION:
        print("")
        print("          Running IK solution ")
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


def main(argv):
    #  --perf is stripped from argv HERE, before the robot-name logic below,
    #  which is positional and counts arguments.
    performance_output = '--perf' in argv
    argv = [a for a in argv if a != '--perf']
    #  --long and --longreport are the same flag:  the report shows where each
    #  solution came from (see ik_driver.LONG_REPORT).
    LONG_FLAGS = ('--long', '--longreport')
    ik_driver.LONG_REPORT = any(a in LONG_FLAGS for a in argv)
    argv = [a for a in argv if a not in LONG_FLAGS]
    special = '--special' in argv
    argv = [a for a in argv if a != '--special']


    ########################################################
    #
    #     Robot Parameters
    #
    ######################################################

    if len(argv) == 1:  # no argument - use default
        #robot = 'Puma'
        #robot = 'Chair_Helper'
        #robot = 'Khat6DOF'
        robot = 'Wrist'

    elif len(argv) == 2:
        robot = str(argv[1])

        if robot.lower() == 'list':
            for rn in ikr.ALL_ROBOTS:
                print(f'   {rn}')
            print(f'   (redundant test arms, not yet solvable:  {", ".join(ikr.REDUNDANT_ROBOTS)})')
            quit()

    banner()

    print('')
    print('')
    print('             Working on '+robot)
    print('')
    print('')

    #  The robot is loaded INSIDE the tree:  subspace_rank checks the DH table
    #  first (and warns about an alpha that is not a multiple of pi/2), then
    #  load_kinematics computes or reads the FK.  So a redundant arm is
    #  reported in a second, before the minutes of FK.

    ####################################################################################
    ##
    #                                   Set up the BT
    #
    #  codegen=True: the tree writes LaTex/ and CodeGen/ through the
    #  output_gen_full leaf.  This front end is the only caller that wants
    #  those files written.
    ikbt = build_default_bt(leaf_debug=False, solver_debug=False,
                            codegen=not TEST_DATA_GENERATION, special=special)

    #  Most of a solve is spent inside sp.simplify().  The meter is the only
    #  thing that can print DURING a blocking simplify, so it is useful when a
    #  robot appears to hang.  It wraps a sympy class, hence opt-in.
    if performance_output:
        enable_sympy_meter()
        ik_driver.REPORT_PROGRESS = True

    ensure_logdir()

    #
    #     Logging and per-robot debug setup
    #
    #   Every node is reachable by Name with bt_assembly.find(), e.g.
    #
    #       from ikbtfunctions.bt_assembly import find
    #       find(ikbt.root, 'Tangent ID').BHdebug = True
    #       find(ikbt.root, 'Sum of Angles ID').BHdebug = True
    #       find(ikbt.root, 'Completion Detect').FailAllDone = True
    #                       # SUCCEED when work REMAINS
    #                       # (default False = succeed when all done)
    #
    #   A tagged copy: find(ikbt.root, 'Tangent ID (onevar)').
    #   Logging, e.g.
    #
    #       ikbt.log_flag = 2       # log exits: 1=SUCCESS only, 2=BOTH S,F
    #       ikbt.log_file = open('logs/BT_'+robot+'_node_log.txt', 'w')
    #       ikbt.log_file.write(robot+' Solution Node Log\n')

    ################################################################################
    #
    #           Perform the Computation via ticking the BT
    #
    #  create_solutions=False always:  the output_gen_full leaf owns
    #  create_solution_set(), and it must be called exactly once because it
    #  appends to unknown.LHSversionNames.  (TEST_DATA_GENERATION wants the raw
    #  post-solve state, so nobody calls it on that path.)
    try:
        #  Lengths are metres.  A total arm length that looks like mm, cm or
        #  inches is queried here, before the solve, with Enter to go on.
        ikr.confirm_lengths(robot)
        R, unks, bb = run_solver(robot, None, ikbt, create_solutions=False)
    except ikr.RobotModelError as e:
        print(f'\n{e}\n')
        exit(1)

    if TEST_DATA_GENERATION:
        # Now we're going to save some results for use in tests.
        print(' Storing results for test use')
        test_pickle_dir = 'Test_pickles/'
        name = test_pickle_dir + R.name + 'test_pickle.p'
        with open(name, 'wb') as pf:
            pickle.dump([R, unks], pf)
        return

    if not solved_anything(bb):
        #  The tree gave up having solved nothing (see comp_det), so the codegen
        #  leaf never ticked and nothing was written.
        print('\n\n           No solution generated for ' + robot + '.')
        print('           Nothing written to LaTex/ or CodeGen/.\n')
        print('\n                  End of solution job \n                  (no solution) \n\n')
        return

    #  The solution set and all three output formats were produced inside the
    #  tick, by the output_gen_full leaf at the end of the symbolic branch.

    #################################################
    # print out all equations that used to solve variables
    print_solved_equations(unks)

    print('\n\n\n                  End of solution job \n                  (normal exit) \n\n')


if __name__ == "__main__":
    main(argv)
