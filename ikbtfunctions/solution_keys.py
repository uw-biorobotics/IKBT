#!/usr/bin/python
#
#   solution_keys.py --  the ONE table of what an IK entry point returns
#
#   Every IK entry point returns a list of dicts, one per
#   joint-solution-vector (IKdocs/degeneracy_fix_plan.md §3.2);  in C++ a
#   std::vector<ikbt::IKSolution>, one member per key, of the same name.
#   This table defines the keys:  the generated docstrings and the report's
#   "Calling the IK" section are written from it, and TestSolver036 below
#   checks that Cpp_src/ikbt_types.h declares every member with this type,
#   so none of them can disagree.  Stage S2 adds the keys the one-variable
#   and hybrid paths fill.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import os
import re
import unittest

#  (key, python type, C++ type, meaning)
SOLUTION_KEYS = [
    ('q',          'np.ndarray',   'Eigen::VectorXd',
     'the joint-solution-vector, JOINT_NAMES order;  NaN where undefined'),
    ('branch',     'int',          'int',
     'slot number = row of the closed form, 0 .. B-1'),
    ('exists',     'bool',         'bool',
     'False:  this branch does not exist at T (an arccosine or arcsine out '
     'of range, a negative square root);  q is all NaN'),
    ('undefined',  'list of str',  'std::vector<std::string>',
     'joints that are NaN because their formula is undefined at T (a '
     'division by zero, atan2(0, 0));  [] if none'),
    ('source',     'str',          'std::string',
     "'symbolic' (the closed form's own value) or 'repaired' (polished by "
     'damped least squares on the true arm)'),
    ('alternates', 'list of dict', 'std::vector<IKSolution>',
     'repaired mode:  further valid joint-solution-vectors seeded from this '
     'branch, each a dict like this one'),
    ('fk_error',   'float',        'double',
     '||dp|| + W_ROT*theta between FK(q) and T;  NaN if q has NaN'),
    ('cond_J',     'float',        'double',
     'condition number of the Jacobian at q, rotation rows scaled by W_ROT'),
    ('degenerate', 'bool',         'bool',
     'a watch value of this branch is below WATCH_TOL:  the formula is at '
     'or near a degenerate condition'),
    ('watch',      'list of dict', 'std::vector<Watch>',
     "the degenerate conditions that are near:  {'variable', 'form', "
     "'condition', 'value'}"),
    ('warnings',   'list of str',  'std::vector<std::string>',
     '[] when clean;  one plain line per problem'),
]


def docstring_lines(indent='           '):
    '''The key table as docstring lines, one key per line.'''
    w = max(len(k) for k, *_ in SOLUTION_KEYS)
    return [f'{indent}{k:<{w}}  {meaning}' for k, _, _, meaning in SOLUTION_KEYS]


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
        want = {k: cpp for k, _, cpp, _ in SOLUTION_KEYS}
        self.assertEqual(members, want)


def run_test():
    print('\n\n==========  Test the IK return-value key table  ============')
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver036)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == '__main__':
    run_test()
