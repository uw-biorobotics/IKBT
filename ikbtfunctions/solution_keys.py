#!/usr/bin/python
#
#   solution_keys.py --  the ONE table of what an IK entry point returns
#
#   Every IK entry point returns a list of dictionaries, one per
#   joint-solution-vector (IKdocs/degeneracy_fix_plan.md §3.2);  in C++ a
#   std::vector<ikbt::IKSolution>, one member per key, of the same name.
#
#   This table defines the keys:  the generated docstrings and the report's
#   "Calling the IK" section are written from it, and TestSolver036 below
#   checks that Cpp_src/ikbt_types.h declares every member with this type,
#   so none of them can disagree.  One table for all three solution paths,
#   and for closest_<R> (the nearest end-effector-pose the arm reaches, in
#   IK_checked<R>.py):  the 'paths' column says which give a key a value of
#   its own.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os
import re
import unittest

#  In generated python, The COMMON keys (the first
#  eleven) are returned in every python dict, holding [] or False on when a
# solution method  does
#  not fill them.  Some keys only appear in certain methods (paths through the BT)
# and they are in dicts specific to the paths.
#  In generated C++, the struct has every member, holding its unset value (NaN, -1, empty)
#  where its path does not fill it.
ALL = ('symbolic', 'onevar', 'hybrid', 'closest')
SYM = ('symbolic',)
SYM_OV = ('symbolic', 'onevar')
#  (key, python type, C++ type, paths, meaning)
SOLUTION_KEYS = [
    ('q',          'np.ndarray',   'Eigen::VectorXd',              ALL,
     'the joint-solution-vector, JOINT_NAMES order;  NaN where undefined'),
    ('branch',     'int',          'int',                          ALL,
     'the row of the closed form it came from, 0 .. B-1 (one-variable:  of '
     "the conditional closed form, which several roots can share;  hybrid:  "
     "of the simplified arm's, -1 from refine_seed();  closest:  the branch "
     "whose real part seeded it, -1 from q_current or the multistart)"),
    ('exists',     'bool',         'bool',                         ALL,
     'False:  this branch does not exist at T (an arccosine or arcsine out '
     'of range, a negative square root);  q is all NaN'),
    ('undefined',  'list of str',  'std::vector<std::string>',     SYM,
     'joints that are NaN because their formula is undefined at T (a '
     'division by zero, atan2(0, 0));  [] if none'),
    ('source',     'str',          'std::string',                  ALL,
     "'symbolic' (the closed form's own value), 'repaired' (polished by "
     "damped least squares on the true arm), 'onevar', 'hybrid' or "
     "'closest'"),
    ('alternates', 'list of dict', 'std::vector<IKSolution>',      SYM,
     'repaired mode:  further valid joint-solution-vectors seeded from this '
     'branch, each a dict like this one'),
    ('fk_error',   'float',        'double',                       ALL,
     'sqrt(||dp||^2 + (W_ROT*theta)^2) between FK(q) and T;  NaN if q has '
     'NaN.  closest:  the distance that remains, 0 when T is reachable'),
    ('cond_J',     'float',        'double',                       ALL,
     'condition number of the Jacobian at q, rotation rows scaled by W_ROT'),
    ('degenerate', 'bool',         'bool',                         SYM_OV,
     'a watch value of this branch is below WATCH_TOL:  the formula is at '
     'or near a degenerate condition (one-variable:  the root was polished '
     'beside a break of the closed form)'),
    ('watch',      'list of dict', 'std::vector<Watch>',           SYM_OV,
     "the degenerate conditions that are near:  {'variable', 'form', "
     "'condition', 'value'} (one-variable:  the break it was polished beside)"),
    ('warnings',   'list of str',  'std::vector<std::string>',     ALL,
     '[] when clean;  one plain line per problem'),
    ('known_value', 'float',       'double',                       ('onevar',),
     'the value of the assumed variable at this root'),
    ('n_samples',  'int',          'int',                          ('onevar',),
     'the grid resolution the search settled at'),
    ('q_seed',     'np.ndarray',   'Eigen::VectorXd',              ('hybrid', 'closest'),
     'the joint-pose damped least squares started from'),
    ('iterations', 'int',          'int',                          ('hybrid', 'closest'),
     'damped-least-squares steps taken'),
]


N_COMMON = 11      # SOLUTION_KEYS[:N_COMMON] are in every python dict


def keys_for(path):
    '''(keys, empty):  the rows of SOLUTION_KEYS a python dict on path has,
       and the names of the common keys among them that path leaves empty.'''
    keys = [k for i, k in enumerate(SOLUTION_KEYS)
            if i < N_COMMON or path in k[3]]
    empty = [k[0] for k in keys if path not in k[3]]
    return keys, empty


def docstring_lines(indent='           ', path='symbolic'):
    '''The keys of a dict on path, as docstring lines, one per line.'''
    keys, empty = keys_for(path)
    w = max(len(k[0]) for k in keys)
    out = [f'{indent}{k[0]:<{w}}  {k[4]}' for k in keys if k[0] not in empty]
    if empty:
        out += ['', f'{indent}and, always [] or False on this path:  '
                    f'{", ".join(empty)}']
    return out


#####################################################################
#
#   Test code
#

class TestSolver036(unittest.TestCase):
    '''The table against the C++ struct it describes.'''

    def runTest(self):
        self.test_cpp_members()

    def test_cpp_members(self):
        '''Cpp_src/ikbt_types.h declares every key as an IKSolution member
           of the table's C++ type, and nothing else.'''
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        src = open(os.path.join(here, 'Cpp_src', 'ikbt_types.h')).read()
        body = re.search(r'struct IKSolution \{(.*?)\n\};', src, re.S).group(1)
        members = {}
        for line in body.split('\n'):
            m = re.match(r'\s*([\w:<>]+)\s+(\w+)\s*(=[^;]*)?;', line)
            if m:
                members[m.group(2)] = m.group(1)
        want = {k: cpp for k, _, cpp, _, _ in SOLUTION_KEYS}
        self.assertEqual(members, want)


def run_test():
    print('\n\n==========  Test the IK return-value key table  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver036)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
