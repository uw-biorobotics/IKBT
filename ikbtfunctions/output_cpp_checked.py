#!/usr/bin/python
#
#   output_cpp_checked.py --  the CHECKED and REPAIRED IK modes, in C++
#
#   The twin of output_checked_python.write_checked_module(), written from
#   the same guarded_closed_form(), so the two languages share one watch
#   catalog, index for index.  It emits a SECTION of the robot's <Robot>.cpp
#   (output_cpp_robot.py assembles the file):
#
#       ikin_dc(T, w)       the guarded copy of the closed form
#       checked_arm()       everything Cpp_src/ikbt_checked.h needs to know
#                           about this robot
#       solve(T)            checked mode
#       solve(T, true)      repaired mode
#
#   The check and the repair are generic and live in Cpp_src/ikbt_checked.h.
#   IKdocs/degeneracy_fix_plan.md §3.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import sympy as sp

from ikbtfunctions.output_checked_python import (ACCEPT_REL, CLOSEST_ITER,
                                                 WATCH_TOL, GUARD_CLASSES,
                                                 guarded_closed_form,
                                                 special_closed_forms)
from ikbtfunctions.output_cpp import section_banner
from ikbtfunctions.output_cpp_common import ALLOWED_FUNCS, pose_unpack_cpp

GUARD_NAMES = ('den_w', 'atan2_w', 'acos_w', 'asin_w', 'sqrt_w')


def guarded_cpp(e):
    '''C++ for one guarded right-hand side:  expr_cpp(), with the guards of
       Cpp_src/ikbt_checked.h allowed.  x / den_w(D) prints as the same
       division ikin() does.'''

    src = sp.cxxcode(e, standard='c++11',
                     user_functions={n: n for n in GUARD_NAMES})
    if 'Not supported' in src:
        raise ValueError(f'cannot express in C++: {str(e)[:120]}')
    for f in e.atoms(sp.Function):
        nm = type(f).__name__
        if nm not in ALLOWED_FUNCS and nm not in GUARD_NAMES:
            raise ValueError(f'generated C++ would need {nm}()')
    return src


COMPLEX_NAMES = {'den_w': 'den_c', 'atan2_w': 'atan2_c', 'acos_w': 'acos_c',
                 'asin_w': 'asin_c', 'sqrt_w': 'sqrt_c'}


def _floats(e):
    '''e with every integer written as a double, the guards' watch index
       excepted.  2*x, 1 + x and x - 1 do not compile when x is a
       std::complex<double> (no int overloads);  2.0*x does.'''
    if isinstance(e, GUARD_CLASSES):
        return type(e)(*[_floats(a) for a in e.args[:-2]], *e.args[-2:])
    if isinstance(e, sp.Integer):
        return sp.Float(e)
    if not e.args:
        return e
    return e.func(*[_floats(a) for a in e.args], evaluate=False)


def complex_cpp(e):
    '''C++ for one guarded right-hand side in COMPLEX arithmetic, for
       ikin_complex():  the guards renamed to their complex continuations
       (Cpp_src/ikbt_checked.h), integers written as doubles.'''

    src = sp.cxxcode(_floats(e), standard='c++11', user_functions=COMPLEX_NAMES)
    if 'Not supported' in src:
        raise ValueError(f'cannot express in C++: {str(e)[:120]}')
    return src


def _cstr(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"') + '"'


def write_special_cpp(specials, ndof, p):
    """Emit special_<i>(T) for each special case (special_closed_forms()):
       its rows in JOINT_NAMES order, NaN in place, guards on a NoWatch
       buffer.  Shared by the symbolic path's checked section and the
       one-variable section;  the twin of write_special_python()."""
    if specials:
        p('//  SPECIAL CASES:  the arm solved again on a clean degenerate condition')
        p('//  of the closed form above (redundancy_design.md §4.7).  Exact on the')
        p('//  condition, close to it nearby;  repaired mode polishes each row on')
        p('//  the true arm.')
    for i, sc in enumerate(specials):
        p('//  ' + ', '.join(f'{k} = {v}' for k, v in sc['subs'].items()) + ', for:  '
          + '; '.join(c[:80] for c in sc['conditions']))
        p(f'inline std::vector<Eigen::VectorXd> special_{i}(const Eigen::Matrix4d &T)')
        p('{')
        p(pose_unpack_cpp())
        p('    NoWatch _w;')
        p('    (void) _w;')
        if sc['joint']:
            p(f"    const double {sc['joint']} = {sc['value']!r};")
        lhs_s = [lhs for _, eqs in sc['body'] for lhs, _ in eqs]
        for v in lhs_s:
            p(f'    double {v} = std::numeric_limits<double>::quiet_NaN();')
        for var, eqs in sc['body']:
            p(f'    //  {var}')
            for lhs, g in eqs:
                p(f'    {lhs} = {guarded_cpp(g)};')
        if lhs_s:
            p('    ' + '; '.join(f'(void) {v}' for v in lhs_s) + ';')
        p('    std::vector<Eigen::VectorXd> rows;')
        for row in sc['slot_rows']:
            p(f'    {{ Eigen::VectorXd s({ndof}); s << {", ".join(row)}; rows.push_back(s); }}')
        p('    return rows;')
        p('}')
        p()


def write_checked_cpp(Robot, f):
    '''Emit the checked-and-repaired section of a robot's <Robot>.cpp into
       the open stream f.  Needs fk(), jacobian() and cond() earlier in the
       file, and the parameter constants of the ikin() section.'''

    G = guarded_closed_form(Robot)
    cat = G['cat']
    ndof, jnames = G['ndof'], G['jnames']
    B = len(G['slot_rows'])
    length = G['length']

    p = lambda s='': print(s, file=f)
    p(section_banner(f'checked and repaired modes   ({G["name"]})'))
    p('//  solve(T)         CHECKED mode:  ikin()\'s B branches, slot for slot,')
    p('//                   each an IKSolution saying how far to trust it')
    p('//  solve(T, true)   REPAIRED mode:  at a degenerate target, a wrong or')
    p('//                   undefined branch replaced by one polished on this arm')
    p('//')
    p('//  ikin() above is symbolic mode, the pure closed form.  ikin_dc()')
    p('//  below is its GUARDED copy, from the same expressions in the same')
    p('//  run:  every form that can degenerate goes through a guard of')
    p('//  Cpp_src/ikbt_checked.h, which records its WATCH VALUE.')
    p()

    #  The watch table, as IK_checked<R>.py has it.
    p('//  Every watch value:  {variable, form, condition, scale}.')
    p('inline const std::vector<WatchInfo> &watches()')
    p('{')
    p('    static const std::vector<WatchInfo> W = {')
    for e in cat.entries:
        p(f"        {{{_cstr(e['variable'])}, {_cstr(e['form'])},")
        p(f"         {_cstr(e['condition'])}, {float(e['scale'])!r}}},")
    p('    };')
    p('    return W;')
    p('}')
    p()

    #  The guarded closed form.
    p('//  The guarded closed form:  B rows in JOINT_NAMES order, NaN where a')
    p('//  guard found a formula undefined or a branch missing;  the watch')
    p('//  values land in w.')
    p('inline std::vector<Eigen::VectorXd> ikin_dc(const Eigen::Matrix4d &T, WatchBuf &_w)')
    p('{')
    p(pose_unpack_cpp())
    p('    (void) _w;')
    lhs_all = [lhs for _, eqs in G['body'] for lhs, _ in eqs]
    for v in lhs_all:
        p(f'    double {v} = std::numeric_limits<double>::quiet_NaN();')
    for var, eqs in G['body']:
        p(f'    //  {var}')
        for lhs, g in eqs:
            p(f'    {lhs} = {guarded_cpp(g)};')
    if lhs_all:
        p('    ' + '; '.join(f'(void) {v}' for v in lhs_all) + ';')
    p('    std::vector<Eigen::VectorXd> rows;')
    p(f'    rows.reserve({B});')
    for row in G['slot_rows']:
        p(f'    {{ Eigen::VectorXd s({ndof}); s << {", ".join(row)}; rows.push_back(s); }}')
    p('    return rows;')
    p('}')
    p()

    #  The same closed form in complex arithmetic, for closest().
    p('//  The same closed form in COMPLEX arithmetic, real parts returned:  a')
    p('//  branch that does not exist at T (an arccosine past +-1) still has a')
    p('//  real part, the seed closest() starts from.')
    p('inline std::vector<Eigen::VectorXd> ikin_complex(const Eigen::Matrix4d &T, WatchBuf &_w)')
    p('{')
    p(pose_unpack_cpp())
    p('    (void) _w;')
    for v in lhs_all:
        p(f'    Cplx {v}(std::numeric_limits<double>::quiet_NaN(), 0.0);')
    for var, eqs in G['body']:
        p(f'    //  {var}')
        for lhs, g in eqs:
            p(f'    {lhs} = {complex_cpp(g)};')
    if lhs_all:
        p('    ' + '; '.join(f'(void) {v}' for v in lhs_all) + ';')
    p('    std::vector<Eigen::VectorXd> rows;')
    p(f'    rows.reserve({B});')
    for row in G['slot_rows']:
        p(f'    {{ Eigen::VectorXd s({ndof}); s << {", ".join(f"std::real({v})" for v in row)};'
          ' rows.push_back(s); }')
    p('    return rows;')
    p('}')
    p()

    #  The special cases (redundancy_design.md §4.7), the twin of
    #  write_special_python():  the same guarded text, the NoWatch overloads.
    specials = special_closed_forms(Robot, G)
    write_special_cpp(specials, ndof, p)

    #  The robot, for the generic code.
    p('//  This robot, for Cpp_src/ikbt_checked.h.')
    p('inline const CheckedArm &checked_arm()')
    p('{')
    p('    static const CheckedArm A = [] {')
    p('        CheckedArm a;')
    p('        a.joint_names = {' + ', '.join(_cstr(j) for j in jnames) + '};')
    p(f'        a.B = {B};')
    p('        a.revolute = {' + ', '.join('true' if r else 'false'
                                           for r in G['revolute']) + '};')
    p(f'        a.length = {length!r};')
    p(f'        a.w_rot = {float(G["w_rot"])!r};')
    p(f'        a.accept_tol = {ACCEPT_REL * length!r};')
    p(f'        a.watch_tol = {WATCH_TOL!r};')
    p('        a.singular_cond = 1e8;')
    p('        a.perturb = 1e-7;')
    p(f'        a.polish_tol = {1e-12 * length!r};')
    p('        a.polish_iter = 30;')
    p('        a.multistart = 32;')
    p('        a.multistart_iter = 100;')
    p(f'        a.closest_iter = {CLOSEST_ITER};')
    p('        a.watches = watches();')
    p('        for (const WatchInfo &w : a.watches)')
    p('            a.scale.push_back(w.scale);')
    p('        a.slot_watches = {' + ', '.join(
        '{' + ', '.join(str(k) for k in ks) + '}' for ks in G['slot_watches']) + '};')
    p('        a.rows = ikin_dc;')
    p('        a.rows_re = ikin_complex;')
    for i, sc in enumerate(specials):
        p('        a.specials.push_back({{' + ', '.join(str(k) for k in sc['watch_ks'])
          + f'}}, special_{i}}});')
    p('        a.fk = [](const Eigen::VectorXd &q) { return fk(q); };')
    p('        a.jac = [](const Eigen::VectorXd &q) { return jacobian(q); };')
    p('        a.cond = [](const Eigen::VectorXd &q) { return cond(q); };')
    p('        return a;')
    p('    }();')
    p('    return A;')
    p('}')
    p()
    p('//  Target T -> B IKSolutions, one per branch of the closed form, in')
    p('//  branch order.  repair = false:  checked mode.  repair = true:')
    p('//  repaired mode.  See checked_solve() in Cpp_src/ikbt_checked.h.')
    p('inline std::vector<IKSolution> solve(const Eigen::Matrix4d &T, bool repair = false)')
    p('{')
    p('    return checked_solve(checked_arm(), T, repair);')
    p('}')
    p()
    p('//  Target T -> the joint-solution-vectors whose FK comes nearest T, for')
    p('//  a T the arm cannot reach;  fk_error is the distance left.  q_current')
    p('//  (if not empty) seeds one more search.  See checked_closest() in')
    p('//  Cpp_src/ikbt_checked.h.')
    p('inline std::vector<IKSolution> closest(const Eigen::Matrix4d &T,')
    p('                                       const Eigen::VectorXd &q_current = Eigen::VectorXd(),')
    p('                                       int multistart = -1)')
    p('{')
    p('    return checked_closest(checked_arm(), T, q_current, multistart);')
    p('}')
    return 'solve'
