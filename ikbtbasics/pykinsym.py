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
import sympy as sp
import numpy as np
import sys
import re
######################################################################
#
#   Symbolic Python symbols and utilties
#      Revision 1  4-Feb-2016
#      Revision 2  1-Apr-2016
#

#  Constants
deg = 6.28317531/360.0
rad2deg = 1.0/deg


# Special Types used for validating numerical evaluations etc.
#    These need to be converted before using numerical matrices but
#     tend to hang around some times.
stype_zero  = type(sp.S(sp.cos(sp.pi/2)))
stype_one   = type(sp.S(sp.sin(sp.pi/2)))
stype_float = type(sp.S(0.12345))
stype_int   = type(sp.S(5))
stype_m_one = type(sp.S(sp.sin(-sp.pi/2)))


# define a place for manipulator parameters
params = {}


#################################################################################################
#
#             Kinematics
#

# Homogeneous transform for link based on DH parameters
def Link_S(al, a, d, th):
  t = sp.Matrix ([
    [sp.cos(th),                -sp.sin(th),               0,                a],
    [sp.sin(th)*sp.cos(al),  sp.cos(th)*sp.cos(al), -sp.sin(al), -sp.sin(al)*d],
    [sp.sin(th)*sp.sin(al),  sp.cos(th)*sp.sin(al),  sp.cos(al),  sp.cos(al)*d],
    [0  ,0  ,0  ,1]
    ])
  return t

# Homogeneous transform for link based on DH parameters
def Link_N(al, a, d, th):
  t = np.matrix ([
    [np.cos(th),                -np.sin(th),               0,                a],
    [np.sin(th)*np.cos(al),  np.cos(th)*np.cos(al), -np.sin(al), -np.sin(al)*d],
    [np.sin(th)*np.sin(al),  np.cos(th)*np.sin(al),  np.cos(al),  np.cos(al)*d],
    [0  ,0  ,0  ,1]
    ])
  return t

########################################################################
#   Declare some symbols
#
# abbreviated symbols for the trig functions

sp.var('s_:7')
sp.var('c_:7')
del s_0 , c_0    # there is no joint 0!

#DH params for six Links
sp.var('al_:7')  # \alpha_N-1
sp.var('a_:7')   # a_N-1
sp.var('d_:7')   # d_N
sp.var('th_:7')  #\theta_N 


## symbols for sum-of-angles identities  
sp.var('c_12 s_12 c_23 s_23 c_34 s_34 c_45 s_45 c_56 s_56 c_13 s_13 ')

def notation_squeeze(T):
  '''For display only:  sin(th_i) -> s_i, cos(th_i) -> c_i, and
     sin(th_i + th_j) -> s_ij, cos(th_i + th_j) -> c_ij, for every joint
     angle th_<n> that appears in T (any n, so th_7 of a 7-joint arm too).'''
  n = sorted({int(m.group(1)) for x in T.free_symbols
              for m in [re.fullmatch(r'th_(\d+)', str(x))] if m})
  th = {i: sp.Symbol(f'th_{i}') for i in n}
  T = T.subs([(sp.sin(th[i]), sp.Symbol(f's_{i}')) for i in n])
  T = T.subs([(sp.cos(th[i]), sp.Symbol(f'c_{i}')) for i in n])
  #  sums of two angles;  a comma separates two-digit indices (s_{1,10})
  pairs = []
  for a in n:
    for b in n:
      if a < b:
        ij = f'{a}{b}' if a < 10 and b < 10 else f'{a},{b}'
        pairs += [(sp.cos(th[a] + th[b]), sp.Symbol(f'c_{ij}')),
                  (sp.sin(th[a] + th[b]), sp.Symbol(f's_{ij}'))]
  return T.subs(pairs)


###################### Symbolic functions


#   Get the inverse of a symbolic 4x4 Homogeneous transform
def H_inv_S(T):
  R = T[0:3,0:3].T
  P = -R * T[0:3,3]
  T1 = R.row_join(P)
  T1 = T1.col_join(sp.Matrix([0,0,0,1]).T)
  return T1


###################### Numerical functions


#  4x4 transforms which are pure rotations

def RotX4_N(t):
  return(np.matrix([
    [1,         0,           0,      0],
    [0, np.cos(t),  -np.sin(t),      0],
    [0, np.sin(t),   np.cos(t),      0],
    [0,0,0,1.0]
    ]))

def RotY4_N(t):
  return(np.matrix([
    [ np.cos(t),   0,      np.sin(t),    0],
    [0,            1,          0    ,    0],
    [-np.sin(t),   0,      np.cos(t),    0],
    [0,0,0,1]
    ]))


###############################################################################
#
#    Symbolic Jacobian Matrix
#
#   Params:  v = v_nn - expression for velocity of last frame 
#            w = w_nn -        angular velocity of last frame
#            x = vector of joint rates expressed as qd_i.  for 
#       a 5-DOF robot enter  [qd_1, qd_2,qd_3,qd_4,qd_5]  (qd_n are pre-defined)
#

def ManipJacobian_S(v, w, x):
  # compute two halves of J
  cols = len(x)
  A = sp.zeros(3,cols)
  B = sp.zeros(3,cols)
  a = v.jacobian(x)
  b = w.jacobian(x)
  for i in range(0,3):
    for j in range(cols):
      A[i,j] = sp.expand(a[i,j])
      B[i,j] = sp.expand(b[i,j])
  # put the halves together
  J = sp.Matrix([
    A[0,:],
    A[1,:],
    A[2,:],
    B[0,:],
    B[1,:],
    B[2,:]
    ])
  return J

