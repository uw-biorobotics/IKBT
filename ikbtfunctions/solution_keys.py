#!/usr/bin/python
#
#   solution_keys.py --  the ONE table of what an IK entry point returns
#
#   Every IK entry point returns a list of dictionaries, one per
#   joint-solution-vector;  in C++ a
#   std::vector<ikbt::IKSolution>, one member per key, of the same name.
#
#   This table defines the keys:  the generated docstrings are written from
#   it, and TestSolver036 below checks that Cpp_src/ikbt_types.h declares
#   every member with this type, and that the USER_MANUAL -- where every
#   report's "Calling the IK" section sends its reader -- has a row for
#   every key and every warning code, so none of them can disagree.  One table for all three solution paths,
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
ALL = ('symbolic', 'onevar', 'hybrid', 'closest', 'redundant')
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
     "'symbolic' (the closed form's own value), 'repaired' (repaired mode: "
     "polished by damped least squares on the true arm), 'onevar', "
     "'hybrid', 'closest' or 'redundant'"),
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
     'beside a break of the closed form, or T is near a degenerate '
     'condition of T alone)'),
    ('watch',      'list of dict', 'std::vector<Watch>',           SYM_OV,
     "the degenerate conditions that are near:  {'variable', 'form', "
     "'condition', 'value'} (one-variable:  the break it was polished beside, "
     'and any condition of T alone that T is near)'),
    ('warnings',   'list of str',  'std::vector<std::string>',     ALL,
     '[] when clean;  otherwise warning codes, each at most once, from the '
     'table WARNING_CODES (the meanings are in WARNING_MEANING)'),
    ('known_value', 'float',       'double',                       ('onevar',),
     'the value of the assumed variable at this root'),
    ('n_samples',  'int',          'int',                          ('onevar',),
     'the grid resolution the search settled at'),
    ('q_seed',     'np.ndarray',   'Eigen::VectorXd',              ('hybrid', 'closest'),
     'the joint-pose damped least squares started from'),
    ('iterations', 'int',          'int',                          ('hybrid', 'closest'),
     'damped-least-squares steps taken'),
    ('psi',        'np.ndarray',   'Eigen::VectorXd',              ('redundant',),
     'the values of the free joints at this optimum, FREE_VARIABLES order'),
    ('merit',      'float',        'double',                       ('redundant',),
     'the merit maximized there:  manipulability, times the joint-limit '
     'merit when limits were given'),
    ('cond_Js',    'float',        'double',                       ('redundant',),
     'condition number of the solved joints\' block of the Jacobian:  large '
     'where the free joints stop being a good coordinate'),
]


N_COMMON = 11      # SOLUTION_KEYS[:N_COMMON] are in every python dict


#  THE ONLY STRINGS THAT GO IN `warnings`.  A code names the problem;  the
#  numbers behind it have keys of their own (cond_J, fk_error, watch,
#  undefined, n_samples), so a code carries none.  The generated modules
#  carry the rows for their path as WARNING_MEANING, C++ as
#  ikbt::warning_codes() in Cpp_src/ikbt_types.h, and the USER_MANUAL prints
#  them.  TestSolver036 holds
#  the C++ table, and every code either language emits, to this one.
#  'symbolic' is checked and repaired mode;  'closest' is closest_<R>.
#  (code, paths, meaning)
WARNING_CODES = [
    ('degenerate',            SYM,
     'a watch value of this branch is below WATCH_TOL:  the formula is at or '
     'near a degenerate condition, and watch says which'),
    ('undefined',             SYM,
     'a formula is undefined at T (a division by zero, atan2(0, 0)):  the '
     'joints named in undefined are NaN'),
    ('misses_target',         ('symbolic', 'hybrid'),
     'the forward kinematics of this branch misses T by more than the '
     'tolerance (symbolic:  ACCEPT_TOL, a branch of the closed form that '
     'never reaches T, or one a degenerate condition made wrong, which '
     'repaired mode replaces;  hybrid:  tol, the refinement got lost or the '
     'true arm does not reach T from this seed).  q is all NaN;  fk_error '
     'says by how much it missed'),
    ('repaired_wrong',        SYM,
     "q was found by repair:  the closed form's own vector for this branch "
     'failed the forward kinematics check'),
    ('repaired_undefined',    SYM,
     "q was found by repair:  the closed form's own vector for this branch "
     'was undefined'),
    ('repaired_alternate',    SYM,
     'in alternates:  a further joint-solution-vector that repair found from '
     'a seed of this branch'),
    ('arm_singular',          ('symbolic', 'onevar', 'closest', 'redundant'),
     'cond_J is above SINGULAR_COND:  the arm is singular at q, which is one '
     'of a continuum of joint-solution-vectors'),
    ('may_be_incomplete',     ('onevar', 'hybrid'),
     'set in every dict of the call:  every finite q reaches T, but a '
     'joint-solution-vector may be missing from the list (one-variable:  the '
     'search reached MAX_SAMPLES before two successive resolutions agreed, '
     'or T is near a degenerate condition;  hybrid:  a seed gave no q)'),
    ('degenerate_target',     ('onevar',),
     'T is near a degenerate condition of the closed form that is the same '
     'at every value of the assumed variable (watch says which):  the '
     'search loses precision there and can miss postures, so '
     'may_be_incomplete is set too (repair=True searches again just off T);  when nothing '
     'was found, this is the one dict, with exists False'),
    ('no_seed',               ('hybrid', 'closest'),
     'no finite seed for this branch at T (hybrid:  the simplified arm\'s '
     'branch does not exist there;  closest:  the closed form is undefined '
     'even in complex arithmetic):  exists is False and q is all NaN'),
    ('bad_seed',              ('hybrid',),
     'the seed could not be refined (it has the wrong number of joints, or '
     'refinement raised an error):  q is all NaN'),
    ('dls_stopped_short',     ('closest',),
     'damped least squares stopped at its iteration or damping limit before '
     'reaching a minimum:  fk_error is where it stopped'),
    ('duplicate',             ('closest',),
     'the same joint-solution-vector as an earlier dictionary in the list'),
]


def codes_for(paths):
    '''The rows of WARNING_CODES that any of paths can emit, in table order.'''
    return [c for c in WARNING_CODES if set(c[1]) & set(paths)]


def warning_block_py(paths):
    '''Generated python:  WARNING_MEANING for the codes these paths emit, and
       _warn(), the one way a code gets into a dict.'''
    L = ['#  The codes `warnings` can hold here, and what each means',
         '#  (ikbtfunctions/solution_keys.py, WARNING_CODES;  USER_MANUAL).',
         'WARNING_MEANING = {']
    L += [f'    {code!r}:\n        {meaning!r},' for code, _, meaning in codes_for(paths)]
    L += ['}', '', '',
          'def _warn(s, code):',
          "    '''Add a warning code to the dict s, once.'''",
          "    if code not in s['warnings']:",
          "        s['warnings'].append(code)", '', '']
    return '\n'.join(L)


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
        self.test_cpp_codes()
        self.test_emitted_codes()
        self.test_manual()

    def test_manual(self):
        '''The USER_MANUAL, where every report sends its reader, has a row
           for every key and every warning code:  \\code{name} in its
           Return values and Warning codes tables.'''
        src = self._src(['../LaTex_src/USER_MANUAL.tex'])
        keys = src[src.index('label{sec:keys}'):src.index('label{sec:warnings}')]
        codes = src[src.index('label{sec:warnings}'):]
        missing = [k for k, *_ in SOLUTION_KEYS if '\\code{' + k + '}' not in keys]
        missing += [c for c, *_ in WARNING_CODES if '\\code{' + c + '}' not in codes]
        self.assertEqual(missing, [], 'add them to LaTex_src/USER_MANUAL.tex')

    #  Where warning codes are written:  python generators emit them into
    #  the generated modules, the C++ ones and the headers into <Robot>.cpp.
    PY_PRODUCERS = ['output_checked_python.py', 'output_onevar_python.py',
                    'output_hybrid_python.py', 'output_redundant_python.py']
    CPP_PRODUCERS = ['../Cpp_src/ikbt_checked.h', 'output_cpp_onevar.py',
                     'output_cpp_hybrid.py']

    def _src(self, names):
        here = os.path.dirname(os.path.abspath(__file__))
        return '\n'.join(open(os.path.join(here, n)).read() for n in names)

    def test_cpp_codes(self):
        '''ikbt::warning_codes() in Cpp_src/ikbt_types.h is WARNING_CODES,
           code and meaning, row for row.'''
        src = self._src(['../Cpp_src/ikbt_types.h'])
        body = re.search(r'table = \{(.*?)\n    \};', src, re.S).group(1)
        rows = []
        for code, lits in re.findall(r'\{"(\w+)",\s*((?:"(?:[^"\\]|\\.)*"\s*)+)\}', body):
            rows.append((code, ''.join(re.findall(r'"((?:[^"\\]|\\.)*)"', lits))))
        self.assertEqual(rows, [(c, m) for c, _, m in WARNING_CODES])

    def test_emitted_codes(self):
        '''Every code either language emits is in the table, and every
           code in the table is written in both languages.'''
        codes = {c for c, _, _ in WARNING_CODES}
        for names, q, calls in (
                (self.PY_PRODUCERS, "'", [r"_warn\(\w+, '(\w+)'\)",
                                          r"_annotate\(\w+, '(\w+)'\)",
                                          r"'warnings': \['(\w+)'\]"]),
                (self.CPP_PRODUCERS, '"', [r'add_warning\(\w+, "(\w+)"\)',
                                           r'annotate\(A, \w+, "(\w+)"\)'])):
            src = self._src(names)
            used = {c for pat in calls for c in re.findall(pat, src)}
            self.assertTrue(used, names)
            self.assertEqual(used - codes, set(), f'{names}: not in WARNING_CODES')
            missing = [c for c in codes if q + c + q not in src]
            self.assertEqual(missing, [], f'{names}: never written')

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
