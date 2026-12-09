#!/usr/bin/python
#
#     Small helper functions for IKBT debugging
#
 # had to separate tests form helperfunctions b/c of circular imports
 #   see tests/helpertest.py

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import unittest
import sys as sys
import sympy as sp

#######################################################################3
#
#    Some helper functions
#
#
def theta_expand(x):
    return x.replace(r'th_', r'\theta_') # convert 'th' to '\theta' for nicer latex


## how many unknowns are in expr?
def count_unknowns(unknowns, expr):  # BH 9/27/26:  compacted and cleaner
    return len(get_unknowns(unknowns, expr))

#return a list of unknown objects that exsits in a expression
def get_unknowns(unknowns, expr):
    us = []
    for u in unknowns:
        if(expr.has(u.symbol) and u.solved == False):
            us.append(u)
    return us

#return a list of unknown objects that which are dependencies of a solution
def get_deps(unknowns, expr):
    us = set()
    problem = False
    for u in unknowns:
        if expr.has(u.symbol):
            if u.solved:
                us.add(u)
            else:
                problem = True
    if problem:
        print(f'helpers:get_dep: {expr} has both solved and unsolved deps!')
        assert False, 'quitting'
    return us

# return a list of all variables in an expression which
#    belong to a list of variables.

def get_variables(variables, expr):
    vs = []
    for v in variables:
        if(expr.has(v.symbol)):
            vs.append(v)
    return vs

# get the varible(unknown) object by its symbol
def find_obj(th_sym, unknowns):
    for unk in unknowns:
        if unk.symbol == th_sym:
            return unk
    return None


def ik_lhs():  # generate a simple Left Hand side matrix
    m = sp.zeros(4)
    for i in [1,2,3]:
        for j in [1,2,3]:
            v = 'r_'+'{:1}{:1}'.format(i,j)
            m[i-1,j-1] = sp.var(v)

    m[0,3] = 'Px'
    m[1,3] = 'Py'
    m[2,3] = 'Pz'
    m[3,0] = 0
    m[3,1] = 0
    m[3,2] = 0
    m[3,3] = 1
    return m


#
#  Print progress as "xx% complete" lines.  lmax = your full job
#                         l = your current iteration
#   if l<0,  clear the bar.
#   default bar length = 25
#
def prog_bar(l, lmax, length=25,  msg = ''):
    if l<0:
        print('\n')   # clean up after
        sys.stdout.flush()
        return

    #  One flushed line each time another 5% is done, never a '\r' redraw:
    #  a redraw turns into one huge line in a log.  `length` is unused, kept
    #  for the callers.
    percent = int(100 * l / lmax)
    before = int(100 * (l - 1) / lmax)
    if l == 1 or percent // 5 != before // 5:
        print(f'   {msg}:  {percent:3d}% complete', flush=True)
    return



