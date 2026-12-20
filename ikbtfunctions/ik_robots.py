#!/usr/bin/python
#
#     Robot models:  Robot_Models/<name>.json  ->  robot_params(name)
#

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

'''EVERY ROBOT IS ONE FILE, Robot_Models/<name>.json.  To add a robot, add a
file;  there is no python to edit.  The format is below,
and every existing file is an example (Puma.json is a plain one).

    {
      "name":     "Puma",                 # must equal the file name
      "notes":    ["...", ...],           # provenance and warnings (JSON has no comments)
      "dh":       [["0", "0", "d_1", "th_1"], ...],   # alpha_{i-1}, a_{i-1}, d_i, theta_i
      "vv":       [1, 1, 1, 1, 1, 1],     # one entry per DH row
      "unknowns": ["th_1", ...],          # the joint variables, chain order
      "params":   ["d_1", "a_2", ...],    # the constant symbols in the DH table
      "pvals":    {"d_1": 0.6, ...},      # their values: a number, or a string like "pi*75/180"
      "joint_limits": null,               # or one [lo, hi] per unknown
      "length_note": "..."                # optional:  why an unusual total length is right
    }

LENGTHS ARE IN METERS, every a, d and prismatic value in every file.  The
loader cannot see a unit, so it checks plausibility instead:  the total arm
length (the sum of |a| and |d| over the constant DH cells, the arm stretched
out) should be between LENGTH_RANGE, 0.5 and 2.5 m.  Outside it, length_check()
says so, and names the reading -- cm, mm or inches -- that would bring it into
range;  ikSolver.py and fkOnly.py print that and wait for Enter when a person is
at the terminal.  A file whose unusual total is right says why in
"length_note" (MiniDD, 0.18 m;  textbook arms with lengths like 1, 2, 3), and is
then not questioned;  the report prints the note beside the DH parameters.

DH cells are STRINGS, read by sympy, because a cell can be an expression
(Wrist's "B + pi/2").  Only names, numbers, + - * / ** ( ) and spaces are
allowed in one.  Use a symbol and give it a value in pvals rather than a
number in an a or d cell:  an old sympy bug made numerical values in a DH
position misbehave.

An INVALID FILE STOPS THE RUN.  robot_params() raises RobotModelError listing
every problem it found, each with what to change, before any FK work.
ikSolver.py and fkOnly.py print it and exit 1;  a test run records the robot
as a crash and goes on.

A robot file describes the robot and nothing else.  Which tests run it is
decided by the TEST-ROBOT-SETS below (a test-robot-set is a list of robot
names), not by the file.  A parameter that is listed but unused, or that has no
pvals entry, is legal (code generation emits XXXXX for a missing value, on
purpose) and only printed as a note.
'''

import difflib
import json
import unittest
import os
import re

import sympy as sp
import numpy as np
from ikbtbasics.kin_cl import *
from ikbtfunctions.helperfunctions import *
from ikbtbasics.ik_classes import *     # special classes for Inverse kinematics in sympy

MODEL_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'Robot_Models')
REQUIRED = ('name', 'dh', 'vv', 'unknowns', 'params', 'pvals')
OPTIONAL = ('notes', 'source', 'joint_limits', 'length_note')

#  The plausible total arm length, in meters (see the docstring), and the
#  readings tried when a total falls outside it.
LENGTH_RANGE = (0.5, 2.5)
UNIT_READINGS = (('cm', 0.01), ('mm', 0.001), ('inches', 0.0254))


class RobotModelError(Exception):
    '''A robot that cannot be built:  an unknown name or an invalid file.
       The message is written for the user and says what to change.'''


#  A second folder of robots beside Robot_Models/:  the 100 generated test arms
#  (scripts/make_test100.py).  They load by name like any other robot;  a name
#  in Robot_Models/ wins if both folders have it.
EXTRA_MODEL_DIRS = ('Test100Robots',)


def _model_files():
    '''{robot name: path} for every .json in Robot_Models/ and the folders
       in EXTRA_MODEL_DIRS beside it.'''
    out = {}
    root = os.path.dirname(MODEL_DIR)
    for d in [os.path.join(root, e) for e in EXTRA_MODEL_DIRS] + [MODEL_DIR]:
        if os.path.isdir(d):
            out.update({f[:-5]: os.path.join(d, f)
                        for f in sorted(os.listdir(d)) if f.endswith('.json')})
    return dict(sorted(out.items()))


#  Every robot that has a file, in name order.  Any of them runs by name
#  (`python3 ikSolver.py Issue4`), whether or not a test-robot-set holds it.
ALL_ROBOTS = list(_model_files())

#  TEST-ROBOT-SETS.  A test-robot-set is a list of robot names, nothing more;
#  the comment above each says why those robots.  A robot can be in several
#  sets, or in none.  (The quick set, QUICK_ROBOTS, lives with its runner in
#  scripts/robot_tests.py, one robot per path through the tree.)
#
#  ROBOT_LIST:  the FULL test-robot-set, what `robot_tests --full` and the
#  other batch scripts run.  Every robot the tree is expected to handle today.
#  Not in it:  Issue4, whose run time varies 18x on identical code (97 s
#  to over 1790 s), which makes a timeout on it mean nothing;  the arms
#  with more than 6 joints,
#  which are in LONG_ROBOTS;  and RR7, which the tree cannot solve.  Planar4R
#  and Planar5R are redundant (rank 3, one and two free joints) and joined in
#  S5, when the tree learned to solve them.
ROBOT_LIST = [
    'ArmRobo', 'Arm_3', 'Axtman13', 'Bartell', 'Brad', 'C-Arm',
    'Chair_Helper', 'Craig417', 'DZhang', 'Frei13', 'ICP5p5_A21',
    'JennyGuoSp24', 'KR16', 'KawasakiRS007L', 'KawasakiRS05L', 'Khat6DOF',
    'KinovaLite', 'Mackler13', 'Minder13', 'MiniDD', 'Olson13', 'Palm13',
    'Panda', 'Parkman13', 'Puma', 'Raven-II', 'Sims11', 'Srisuan11',
    'Stanford', 'UR5', 'Wachtveitl', 'Wrist', 'Planar4R', 'Planar5R',
    '27W_5p3',      # Friedman et al. 2010's arm with joint 1 made rotary (2026-12-16)
]

#  LONG_ROBOTS:  the LONG test-robot-set, what `robot_tests --long` runs, with
#  its own checked-in record (tests/records/long_run.json).  Arms with more
#  than 6 joints (stage S6):  each solve takes 15 minutes or more (Panda7:  16
#  min, most of it simplifying invariants), too slow for the full test run.
#  Panda7:  7R, kr = 1.  RailPanda8:  a prismatic rail under Panda7, n = 8,
#  kr = 2.
LONG_ROBOTS = ['Panda7', 'RailPanda8']

#  REDUNDANT_ROBOTS:  every redundant test arm (n > m, stage S0b), solvable
#  or not;  the rank gate's unit test (TestSolver038) runs them.  Planar4R and
#  Planar5R (n <= 6) are also in ROBOT_LIST, Panda7 and RailPanda8 in
#  LONG_ROBOTS.  RR7 (7R, kr = 1, an offset at every joint) is in no other
#  set:  no closed form with any one joint free, so it waits for
#  `numeric_only`, after 4.0.
REDUNDANT_ROBOTS = ['Planar4R', 'Planar5R', 'Panda7', 'RR7', 'RailPanda8']

#  HYBRID-METHOD TEST ALIASES.  'Puma_HT' is Puma's DH table under another
#  name, for scripts/hybrid_test.py, which sends a robot that solves
#  symbolically down the hybrid branch on purpose (bt_assembly.
#  build_hybrid_test_bt).  Every artifact is named for the robot, so the alias
#  is what keeps that run's report, code and FK pickle apart from the real
#  Puma's.  Any name in ROBOT_LIST takes the suffix;  no alias is in a test-robot-set.
HYBRID_TEST_SUFFIX = '_HT'


def hybrid_test_base(name):
    '''The ROBOT_LIST name behind a hybrid-test alias, or None.'''
    if name.endswith(HYBRID_TEST_SUFFIX):
        base = name[:-len(HYBRID_TEST_SUFFIX)]
        if base in ROBOT_LIST:
            return base
    return None


def number_unknowns(variables):
    '''Give each unknown its 1-based position in the serial chain.

       MUST be called on any list of `unknown` objects built outside
       robot_params() -- get_variable_index() (ik_classes.py) treats `n == 0` as
       "uninitialized" and calls quit() in the middle of the sum-of-angles scan.
       Anything that constructs a robot programmatically (the hybrid method's
       derived arms, tests) has to come through here.'''

    for i, v in enumerate(variables, start=1):
        v.n = i
    return variables


def suggest(name, names=None):
    '''Up to three robot names close to `name`, best first.  A name that
       differs only in case comes first.'''
    names = sorted(_model_files()) if names is None else list(names)
    same = [n for n in names if n.lower() == name.lower()]
    close = difflib.get_close_matches(name, names, n=3, cutoff=0.5)
    lower = {n.lower(): n for n in names}
    close += [lower[c] for c in difflib.get_close_matches(name.lower(), list(lower), n=3, cutoff=0.5)]
    out = []
    for n in same + close:
        if n not in out:
            out.append(n)
    return out[:3]


_CELL_OK = re.compile(r'^[A-Za-z0-9_+\-*/(). ]+$')
_NAME = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')


def _expr(text):
    '''A DH cell or pvals string -> sympy expression, or raise ValueError.
       Every name becomes a plain Symbol except `pi`, so a name sympy would
       otherwise read as a constant or function (E, I, S, N, Q, ...) is still
       a symbol here.'''
    if isinstance(text, bool) or not isinstance(text, (str, int, float)):
        raise ValueError('must be a string such as "pi/2" or "th_1"')
    if not isinstance(text, str):
        return sp.sympify(text)
    if not text.strip() or not _CELL_OK.match(text):
        raise ValueError('only names, numbers, + - * / ** ( ) and spaces are allowed')
    ns = {n: sp.Symbol(n) for n in _NAME.findall(text) if n != 'pi'}
    ns['pi'] = sp.pi
    return sp.sympify(text, locals=ns)


def load_model(name):
    '''Read and validate Robot_Models/<name>.json.

       Returns (model dict, dh Matrix, vv, params, pvals, unknown symbols,
       notes).  Raises RobotModelError listing EVERY problem found.'''

    files = _model_files()
    if name not in files:
        near = suggest(name, files)
        msg = f'No robot named "{name}" (looked for {os.path.relpath(os.path.join(MODEL_DIR, name + ".json"))}).'
        if near:
            msg += '\n   Did you mean:  ' + ',  '.join(near) + ' ?'
        msg += '\n   "python3 ikSolver.py list" prints every robot.'
        raise RobotModelError(msg)

    path = files[name]
    where = os.path.relpath(path)
    try:
        with open(path) as f:
            model = json.load(f)
    except ValueError as e:
        raise RobotModelError(f'{where} is not valid JSON:  {e}') from None
    if not isinstance(model, dict):
        raise RobotModelError(f'{where} must hold one JSON object {{...}}.')

    errs = []

    def bad(field, what):
        errs.append(f'"{field}": {what}')

    for k in REQUIRED:
        if k not in model:
            bad(k, 'missing (required)')
    for k in model:
        if k not in REQUIRED + OPTIONAL:
            bad(k, f'not a known field (known: {", ".join(REQUIRED + OPTIONAL)})')
    if 'name' in model and model['name'] != name:
        bad('name', f'is "{model["name"]}", but the file is {name}.json; they must agree')

    #  the DH table
    rows = []
    dh_in = model.get('dh')
    if 'dh' in model and (not isinstance(dh_in, list) or not dh_in):
        bad('dh', 'must be a non-empty list of rows, each [alpha, a, d, theta]')
    elif isinstance(dh_in, list):
        for r, row in enumerate(dh_in, start=1):
            if not isinstance(row, list) or len(row) != 4:
                bad('dh', f'row {r} must have exactly 4 cells [alpha, a, d, theta]: {row}')
                continue
            cells = []
            for c, (col, text) in enumerate(zip(('alpha', 'a', 'd', 'theta'), row)):
                try:
                    cells.append(_expr(text))
                except (ValueError, TypeError, sp.SympifyError) as e:
                    bad('dh', f'row {r}, {col} cell {json.dumps(text)} does not parse: {e}')
                    cells.append(None)
            rows.append(cells)

    #  vv:  one per row
    vv = model.get('vv')
    if 'vv' in model:
        if not isinstance(vv, list) or not all(v in (0, 1) and not isinstance(v, bool) for v in vv):
            bad('vv', 'must be a list of 0s and 1s, one per DH row')
        elif isinstance(dh_in, list) and len(vv) != len(dh_in):
            bad('vv', f'has {len(vv)} entries for {len(dh_in)} DH rows; give one per row')

    #  names
    def names(field):
        v = model.get(field)
        if field in model and (not isinstance(v, list) or
                               not all(isinstance(s, str) and _NAME.fullmatch(s) for s in v)):
            bad(field, 'must be a list of symbol names, e.g. ["th_1", "d_2"]')
            return []
        return v or []

    unk_names = names('unknowns')
    par_names = names('params')
    for field, lst in (('unknowns', unk_names), ('params', par_names)):
        dup = sorted({s for s in lst if lst.count(s) > 1})
        if dup:
            bad(field, f'lists {", ".join(dup)} more than once')
    both = sorted(set(unk_names) & set(par_names))
    if both:
        bad('params', f'{", ".join(both)} is also an unknown; a symbol is one or the other')

    #  pvals
    pv_in = model.get('pvals')
    pvals = {}
    if 'pvals' in model and not isinstance(pv_in, dict):
        bad('pvals', 'must be an object {"name": value, ...}')
    elif isinstance(pv_in, dict):
        for k, v in pv_in.items():
            if k not in par_names:
                bad('pvals', f'gives a value for "{k}", which is not in "params"')
                continue
            try:
                val = v if isinstance(v, (int, float)) and not isinstance(v, bool) \
                    else float(_expr(v))
            except (ValueError, TypeError, sp.SympifyError) as e:
                bad('pvals', f'"{k}": {json.dumps(v)} is not a number or an expression like "pi*75/180" ({e})')
                continue
            pvals[sp.Symbol(k)] = val

    #  what the table uses
    used = set()
    for cells in rows:
        for e in cells:
            if e is not None:
                used |= {str(s) for s in e.free_symbols}
    if rows and all(e is not None for cells in rows for e in cells):
        for s in sorted(used - set(unk_names) - set(par_names)):
            bad('dh', f'uses "{s}", which is neither in "unknowns" nor in "params"; add it to one')
        for s in unk_names:
            if s not in used:
                bad('unknowns', f'"{s}" appears in no DH cell')

    #  joint limits (optional)
    jl = model.get('joint_limits')
    if jl is not None:
        ok = (isinstance(jl, list) and len(jl) == len(unk_names) and
              all(isinstance(p, list) and len(p) == 2 and
                  all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in p) and
                  p[0] < p[1] for p in jl))
        if not ok:
            bad('joint_limits', f'must be null, or {len(unk_names)} pairs [lo, hi] with lo < hi, '
                                'one per unknown')

    ln = model.get('length_note')
    if ln is not None and not (isinstance(ln, str) and ln.strip()):
        bad('length_note', 'must be a sentence saying why the total arm length is right')

    if errs:
        raise RobotModelError(
            f'{where} is invalid; fix the file and run again:\n' +
            '\n'.join('   - ' + e for e in errs))

    notes = [f'parameter "{p}" is listed but not used in the DH table'
             for p in par_names if p not in used]
    notes += [f'parameter "{p}" has no value in "pvals"'
              for p in par_names if sp.Symbol(p) not in pvals and p in used]

    dh = sp.Matrix(rows)
    return (model, dh, list(vv), [sp.Symbol(p) for p in par_names], pvals,
            [sp.Symbol(u) for u in unk_names], notes)


def robot_params(name):
    '''[dh, vv, params, pvals, unknowns] for a named robot, from
       Robot_Models/<name>.json.  Raises RobotModelError on an unknown name
       or an invalid file.

       A table with fewer than six rows is padded with fixed all-zero rows
       (vv 0) to six, so every arm of 6 joints or fewer has the same 21
       matrix equations;  one with more rows is returned as it is.'''

    name = hybrid_test_base(name) or name
    model, dh, vv, params, pvals, unks, notes = load_model(name)
    for n in notes:
        print(f'robot_params(): {name}: note: {n}')

    if dh.shape[0] < 6:
        pad = 6 - dh.shape[0]
        dh = dh.col_join(sp.zeros(pad, 4))
        vv = vv + [0] * pad

    variables = [unknown(u) for u in unks]
    number_unknowns(variables)
    return [dh, vv, params, pvals, variables]


def arm_length(dh, pvals, unknowns=None):
    '''The total arm length:  the sum of |a| and |d| over the DH cells
       that are constants, pvals substituted -- the arm stretched out
       (dh_analysis.stretched_length;  L_reach is half of it).  A cell
       holding a joint variable, or a parameter with no value, is skipped.'''
    from ikbtbasics.dh_analysis import stretched_length
    return stretched_length(dh, pvals)


def length_check(name):
    '''Is this robot's total arm length plausible in meters?  A dict:

           total     the total arm length (arm_length), in the file's numbers
           note      the file's length_note, or None
           concern   None, or a sentence for the user:  the total is outside
                     LENGTH_RANGE and the file gives no length_note;  it names
                     each unit reading that would bring it into range'''
    name = hybrid_test_base(name) or name
    model, dh, vv, params, pvals, unks, notes = load_model(name)
    total = arm_length(dh, pvals, unks)
    note = model.get('length_note')
    lo, hi = LENGTH_RANGE
    concern = None
    if total > 0 and not (lo <= total <= hi) and note is None:
        fits = [f'{u} ({total * f:.3g} m)' for u, f in UNIT_READINGS
                if lo <= total * f <= hi]
        concern = (f'{name}: the total arm length is {total:.4g} m, outside '
                   f'the usual {lo}-{hi} m.  IKBT takes every length in meters.')
        if fits:
            concern += ('  If the file is in ' + ' or '.join(fits) +
                        ', convert its lengths to meters.')
        concern += ('  If the length is right, say why in "length_note" in '
                    f'Robot_Models/{name}.json.')
    return {'total': total, 'note': note, 'concern': concern}


def confirm_lengths(name):
    '''For a front end (ikSolver.py, fkOnly.py):  print length_check()'s
       concern, if any, and wait for Enter when a person is at the terminal.
       Never waits in a test run, whose stdin is not a terminal.'''
    import sys
    c = length_check(name)['concern']
    if c is None:
        return
    print('\n  UNITS?  ' + c + '\n')
    if sys.stdin.isatty():
        input('  Press Enter to go on with these lengths, Ctrl-C to stop. ')


class TestSolver034(unittest.TestCase):
    """Robot models:  the JSON loader, its validation, and did-you-mean.

       Fabricated files in a temporary Robot_Models/:  milliseconds, no FK."""

    GOOD = {"name": "Toy", "notes": [],
            "dh": [["0", "0", "l_1", "th_1"], ["pi/2", "a_2", "0", "th_2"],
                   ["0", "0", "d_3", "0"]],
            "vv": [1, 1, 0], "unknowns": ["th_1", "th_2", "d_3"],
            "params": ["l_1", "a_2"], "pvals": {"l_1": 1, "a_2": "pi/4"},
            "joint_limits": None}

    def setUp(self):
        print('\n\n=======  Test robot models (Robot_Models/*.json)  =========')

    def runTest(self):
        self.test_rmA_every_file_loads_or_says_why()
        self.test_rmB_good_file()
        self.test_rmC_each_rule()
        self.test_rmD_all_problems_at_once()
        self.test_rmE_notes_do_not_stop()
        self.test_rmF_did_you_mean()
        self.test_rmG_rows()
        self.test_rmH_lengths_in_meters()

    def _dir(self, models):
        """A temporary Robot_Models/ holding `models` ({file stem: dict or raw text})."""
        import tempfile
        global MODEL_DIR
        self._old = MODEL_DIR
        self._tmp = tempfile.TemporaryDirectory()
        MODEL_DIR = self._tmp.name
        for stem, m in models.items():
            with open(os.path.join(MODEL_DIR, stem + '.json'), 'w') as f:
                f.write(m if isinstance(m, str) else json.dumps(m))

    def _undir(self):
        global MODEL_DIR
        MODEL_DIR = self._old
        self._tmp.cleanup()

    def _load(self, model, stem='Toy'):
        import contextlib, io
        self._dir({stem: model})
        try:
            with contextlib.redirect_stdout(io.StringIO()) as out:
                return robot_params(stem), out.getvalue()
        finally:
            self._undir()

    def _error(self, model, stem='Toy'):
        try:
            self._load(model, stem)
        except RobotModelError as e:
            return str(e)
        self.fail('no RobotModelError for %s' % json.dumps(model)[:80])

    def test_rmA_every_file_loads_or_says_why(self):
        """Every shipped file builds, or is refused with RobotModelError --
           never any other exception -- and every robot in a test-robot-set
           builds.  Puma, which unit tests elsewhere depend on, loads."""
        import contextlib, io
        refused = []
        for n in _model_files():
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    robot_params(n)
            except RobotModelError:
                refused.append(n)
        #  a robot in a test-robot-set must have a valid file
        in_sets = set(ROBOT_LIST) | set(LONG_ROBOTS) | set(REDUNDANT_ROBOTS)
        self.assertEqual([n for n in refused if n in in_sets], [])
        with contextlib.redirect_stdout(io.StringIO()):
            dh, vv, params, pvals, unks = robot_params('Puma')
        self.assertEqual(dh.shape, (6, 4))
        self.assertEqual([u.name for u in unks], ['th_%d' % i for i in range(1, 7)])
        self.assertEqual([u.n for u in unks], list(range(1, 7)))
        self.assertEqual(pvals[sp.Symbol('d_1')], 0.6)
        #  every name in a test-robot-set has a file
        files = set(_model_files())
        for s in (ROBOT_LIST, LONG_ROBOTS, REDUNDANT_ROBOTS):
            self.assertEqual([n for n in s if n not in files], [])

    def test_rmB_good_file(self):
        (dh, vv, params, pvals, unks), _ = self._load(self.GOOD)
        self.assertEqual(dh[1, 0], sp.pi / 2)
        self.assertEqual(params, [sp.Symbol('l_1'), sp.Symbol('a_2')])
        self.assertAlmostEqual(pvals[sp.Symbol('a_2')], np.pi / 4)     # a string, evaluated
        self.assertIsInstance(pvals[sp.Symbol('l_1')], int)

    def test_rmC_each_rule(self):
        def broken(**change):
            m = json.loads(json.dumps(self.GOOD))
            for k, v in change.items():
                if v is KeyError:
                    del m[k]
                else:
                    m[k] = v
            return m
        cases = [
            (broken(vv=KeyError), '"vv": missing'),
            (broken(vv=[1, 1]), 'has 2 entries for 3 DH rows'),
            (broken(dh=[["0", "0", "l_1"]] + self.GOOD['dh'][1:]), 'row 1 must have exactly 4 cells'),
            (broken(dh=[["0", "0", "l_1", "th_1; x"]] + self.GOOD['dh'][1:]), 'does not parse'),
            (broken(dh=[["0", "0", "l_9", "th_1"]] + self.GOOD['dh'][1:]), 'uses "l_9"'),
            (broken(unknowns=["th_1", "th_2", "d_3", "th_4"]), '"th_4" appears in no DH cell'),
            (broken(name="Other"), 'is "Other", but the file is Toy.json'),
            (broken(pvals={"l_7": 1}), 'which is not in "params"'),
            (broken(pvals={"l_1": "one"}), 'is not a number'),
            (broken(colour="red"), '"colour": not a known field'),
            (broken(joint_limits=[[0, 1]]), 'must be null, or 3 pairs'),
            ('{"name": "Toy", ', 'is not valid JSON'),
        ]
        for model, want in cases:
            self.assertIn(want, self._error(model), 'rule: ' + want)

    def test_rmD_all_problems_at_once(self):
        m = dict(self.GOOD, vv=[1], name="Other")
        msg = self._error(m)
        self.assertIn('"vv"', msg)
        self.assertIn('"name"', msg)
        self.assertIn('fix the file', msg)

    def test_rmE_notes_do_not_stop(self):
        """Unused parameters and missing values are legal (codegen emits XXXXX)."""
        m = dict(self.GOOD, params=["l_1", "a_2", "l_8"], pvals={"l_1": 1})
        _, out = self._load(m)
        self.assertIn('"l_8" is listed but not used', out)
        self.assertIn('"a_2" has no value', out)

    def test_rmF_did_you_mean(self):
        names = ['Puma', 'Panda', 'Stanford', 'Wrist']
        self.assertEqual(suggest('puma', names)[0], 'Puma')
        self.assertIn('Puma', suggest('Pumaa', names))
        self.assertEqual(suggest('Stanfrod', names)[0], 'Stanford')
        self.assertEqual(suggest('zzzzzz', names), [])
        self._dir({'Toy': self.GOOD})
        try:
            with self.assertRaises(RobotModelError) as cm:
                robot_params('toy')
        finally:
            self._undir()
        self.assertIn('Did you mean:  Toy', str(cm.exception))

    def test_rmG_rows(self):
        """Fewer than six rows are padded (vv 0);  more are returned as they are."""
        (dh, vv, _, _, _), _ = self._load(self.GOOD)
        self.assertEqual(dh.shape, (6, 4))
        self.assertEqual(vv, [1, 1, 0, 0, 0, 0])
        self.assertEqual(list(dh[3:, :]), [0] * 12)
        seven = dict(self.GOOD,
                     dh=[["0", "0", "0", "th_%d" % i] for i in range(1, 8)],
                     vv=[1] * 7, unknowns=["th_%d" % i for i in range(1, 8)],
                     params=[], pvals={})
        (dh, vv, _, _, unks), _ = self._load(seven)
        self.assertEqual(dh.shape, (7, 4))
        self.assertEqual(len(unks), 7)

    def test_rmH_lengths_in_meters(self):
        """A total arm length outside LENGTH_RANGE is queried, naming the
           unit reading that would fit;  a length_note settles it;  every
           shipped file is settled."""
        import contextlib, io

        def check(model):
            self._dir({'Toy': model})
            try:
                return length_check('Toy')
            finally:
                self._undir()

        c = check(self.GOOD)                  # l_1 = 1, a_2 = "pi/4", evaluated
        self.assertAlmostEqual(c['total'], 1 + np.pi / 4)
        self.assertIsNone(c['concern'])
        c = check(dict(self.GOOD, pvals={'l_1': 1000, 'a_2': 0}))
        self.assertIn('mm (1 m)', c['concern'])
        self.assertNotIn('inches', c['concern'])
        c = check(dict(self.GOOD, pvals={'l_1': 40, 'a_2': 0}))
        self.assertIn('inches (1.02 m)', c['concern'])
        c = check(dict(self.GOOD, pvals={'l_1': 40, 'a_2': 0},
                       length_note='A 40 m crane.'))
        self.assertEqual((c['concern'], c['note']), (None, 'A 40 m crane.'))
        self.assertIn('length_note', self._error(dict(self.GOOD, length_note='')))
        for n in _model_files():
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    c = length_check(n)
            except RobotModelError:
                continue                       # an invalid file:  see test_rmA
            self.assertIsNone(c['concern'], n)


if __name__ == '__main__':
    #  Validate every robot:  python3 -m ikbtfunctions.ik_robots
    #  (the unit test, TestSolver034, runs from tests/leavestest.py)
    import contextlib
    import io
    bad = 0
    for n in sorted(_model_files()):
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                robot_params(n)
            print(f'   ok        {n}')
        except RobotModelError as e:
            bad += 1
            print(f'   INVALID   {n}\n' + '\n'.join('             ' + l for l in str(e).split('\n')))
    print(f'{len(_model_files()) - bad} valid, {bad} invalid')
