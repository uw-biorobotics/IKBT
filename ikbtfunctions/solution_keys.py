#!/usr/bin/python
#
#   solution_keys.py --  the ONE table of what an IK entry point returns
#
#   Every IK entry point returns a list of dicts, one per
#   joint-solution-vector (IKdocs/degeneracy_fix_plan.md §3.2).  This table
#   defines the keys:  the generated docstrings and the report's "Calling the
#   IK" section are written from it, so they cannot disagree with each other.
#   Stage S1c adds the C++ member types; stage S2 adds the keys the
#   one-variable and hybrid paths fill.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

#  (key, python type, meaning)
SOLUTION_KEYS = [
    ('q',          'np.ndarray',
     'the joint-solution-vector, JOINT_NAMES order;  NaN where undefined'),
    ('branch',     'int',
     'slot number = row of the closed form, 0 .. B-1'),
    ('exists',     'bool',
     'False:  this branch does not exist at T (an arccosine or arcsine out '
     'of range, a negative square root);  q is all NaN'),
    ('undefined',  'list of str',
     'joints that are NaN because their formula is undefined at T (a '
     'division by zero, atan2(0, 0));  [] if none'),
    ('source',     'str',
     "'symbolic' (the closed form's own value) or 'repaired' (polished by "
     'damped least squares on the true arm)'),
    ('alternates', 'list of dict',
     'repaired mode:  further valid joint-solution-vectors seeded from this '
     'branch, each a dict like this one'),
    ('fk_error',   'float',
     '||dp|| + W_ROT*theta between FK(q) and T;  NaN if q has NaN'),
    ('cond_J',     'float',
     'condition number of the Jacobian at q, rotation rows scaled by W_ROT'),
    ('degenerate', 'bool',
     'a watch value of this branch is below WATCH_TOL:  the formula is at '
     'or near a degenerate condition'),
    ('watch',      'list of dict',
     "the degenerate conditions that are near:  {'variable', 'form', "
     "'condition', 'value'}"),
    ('warnings',   'list of str',
     '[] when clean;  one plain line per problem'),
]


def docstring_lines(indent='           '):
    '''The key table as docstring lines, one key per line.'''
    w = max(len(k) for k, _, _ in SOLUTION_KEYS)
    return [f'{indent}{k:<{w}}  {meaning}' for k, _, meaning in SOLUTION_KEYS]
