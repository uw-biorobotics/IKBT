#!/usr/bin/python
#
#   output_cpp_onevar.py --  the one-variable method's C++ top level
#
#   The twin of output_onevar_python.write_onevar_top(), which writes three
#   python modules.  In C++ a one-variable solve is three SECTIONS of the one
#   file a robot gets -- CodeGen/Cpp/C-ArmCppCode/C-Arm.cpp -- and this emits
#   the last of them, the search:
#
#       the arm's FK and Jacobian          output_cpp_common.fk_body_cpp()
#       ikin_given(T, th_2), the closed    output_cpp.output_cpp_code()
#         form with th_2 an argument
#       solve(T), the 1-D search  <- THE   this module
#         entry point
#
#   ikin_given, never ikin:  the plain name would promise an unconditional
#   inverse kinematics, and these equations hold only where the assumed value
#   of th_2 is right.  The python twin makes the same distinction with its
#   file names, IK_conditional<Robot>.py rather than IK_equations<Robot>.py.
#
#   NOTHING ABOUT THE ROBOT IS APPROXIMATED.  The DH table, the FK and the
#   equations are the true arm's;  the only change was removing one entry from
#   the unknowns list.  That is what separates this from the hybrid path, and
#   why everything here carries the real robot's name.
#
#   THE SEARCH ITSELF IS IN Cpp_src/ikbt_search.h, not emitted here.  The
#   python twin has to emit ~470 lines per robot, because a generated python
#   module has only numpy to call;  in C++ Cpp_src/ is a library the generated
#   file can #include, so the algorithm is written once and this module
#   supplies only the two robot-specific callbacks it takes.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_cpp import section_banner
from ikbtfunctions.output_cpp_common import name_table_cpp
from ikbtfunctions.output_onevar_python import (search_domain, LOCATE_ITER,
                                                WATCH_NEAR, WATCH_ZERO,
                                                SEED_DEPTH, SEED_STRIDE,
                                                POLISH_REL, POLISH_ACCEPT_REL,
                                                POLISH_ITER,
                                                POLISH_FINISH, TARGET_PROBES,
                                                WATCH_TOL)


CORE_HEADERS = ['ikbt_types.h', 'ikbt_pose_error.h', 'ikbt_dls.h', 'ikbt_search.h']


def _cstr(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"') + '"'


def write_watch_given_cpp(R, known, M, f):
    '''Emit the conditional closed form's watch values -- watch_given(T,
       <known>) and its table -- and polish_config(), what the search's
       fourth mechanism needs (Cpp_src/ikbt_search.h).  The twin of
       output_checked_python.given_watch_section(), from the same
       guarded_closed_form().  A closed form that cannot be guarded gets an
       empty table and no watch callback:  the search runs without the
       mechanism, as the python does.'''

    from ikbtfunctions.output_checked_python import (guarded_closed_form, target_watches,
                                                     special_closed_forms)
    from ikbtfunctions.output_cpp_checked import write_special_cpp
    from ikbtfunctions.output_cpp_checked import guarded_cpp
    from ikbtfunctions.output_cpp_common import pose_unpack_cpp

    G, why = None, ''
    if R is not None:
        try:
            G = guarded_closed_form(R, known=known)
            body = [(lhs, guarded_cpp(g)) for _, eqs in G['body'] for lhs, g in eqs]
        except Exception as e:
            G, why = None, '%s: %s' % (type(e).__name__, str(e)[:100])
            print('output_cpp_onevar: no watch values for %s (%s)' % (R.name, why))
    entries = G['cat'].entries if G else []
    slots = G['slot_watches'] if G else []

    p = lambda s='': print(s, file=f)
    p('//  The conditional closed form\'s WATCH VALUES, as functions of %s:' % known)
    p('//  where a formula breaks -- a denominator vanishes, both arguments of an')
    p('//  atan2 do.  The search locates each break on its grid and polishes a')
    p('//  seed beside it on the true arm (Cpp_src/ikbt_search.h, the fourth')
    p('//  mechanism).  A denominator\'s value is SIGNED.')
    if not G:
        p('//  NONE HERE:  this closed form could not be guarded%s.' % (' (' + why + ')' if why else ''))
    p('inline const std::vector<double> &watch_scale()')
    p('{')
    p('    static const std::vector<double> S = {' + ', '.join(repr(float(e['scale'])) for e in entries) + '};')
    p('    return S;')
    p('}')
    p('inline const std::vector<std::string> &watch_forms()')
    p('{')
    p('    static const std::vector<std::string> F = {' + ', '.join(_cstr(e['form']) for e in entries) + '};')
    p('    return F;')
    p('}')
    p('inline const std::vector<std::string> &watch_variables()')
    p('{')
    p('    static const std::vector<std::string> V = {' + ', '.join(_cstr(e['variable']) for e in entries) + '};')
    p('    return V;')
    p('}')
    p('inline const std::vector<std::string> &watch_conditions()')
    p('{')
    p('    static const std::vector<std::string> C = {')
    for e in entries:
        p('        ' + _cstr(e['condition']) + ',')
    p('    };')
    p('    return C;')
    p('}')
    p('//  Which watch values each branch (row of ikin_given) depends on.')
    p('inline const std::vector<std::vector<int> > &watch_slots()')
    p('{')
    p('    static const std::vector<std::vector<int> > W = {'
      + ', '.join('{' + ', '.join(str(k) for k in ks) + '}' for ks in slots) + '};')
    p('    return W;')
    p('}')
    p()
    targets = target_watches(G, known) if G else []
    p(f'//  The watch values that do not move with {known}:  degenerate conditions')
    p('//  of T alone, the same at every value the search tries, so no grid')
    p('//  locates them.  solve() evaluates them at T and warns.')
    p('inline const std::vector<int> &watch_target()')
    p('{')
    p('    static const std::vector<int> K = {' + ', '.join(str(k) for k in targets) + '};')
    p('    return K;')
    p('}')
    p()
    p('//  Watch values at %s:  one list per branch, list b holding the values' % known)
    p('//  of watch_slots()[b] in that order.')
    p(f'inline std::vector<std::vector<double> > watch_given(const Eigen::Matrix4d &T, double {known})')
    p('{')
    if G:
        p(pose_unpack_cpp())
        p('    GivenWatch _w(watch_scale());')
        lhs_all = [lhs for lhs, _ in body]
        for v in lhs_all:
            p(f'    double {v} = std::numeric_limits<double>::quiet_NaN();')
        for lhs, g in body:
            p(f'    {lhs} = {g};')
        if lhs_all:
            p('    ' + '; '.join(f'(void) {v}' for v in lhs_all) + ';')
        p('    std::vector<std::vector<double> > out;')
        p('    for (const std::vector<int> &ks : watch_slots()) {')
        p('        std::vector<double> row;')
        p('        for (int k : ks)')
        p('            row.push_back(_w.v[k]);')
        p('        out.push_back(row);')
        p('    }')
        p('    return out;')
    else:
        p('    (void) T; (void) %s;' % known)
        p('    return std::vector<std::vector<double> >();')
    p('}')
    p()
    specials = special_closed_forms(R, G) if G else []
    write_special_cpp(specials, M.ndof, p)
    p('//  The special cases, for solve(T, repair):  each one\'s watch values and rows.')
    p('inline const std::vector<SpecialCase> &onevar_specials()')
    p('{')
    p('    static const std::vector<SpecialCase> S = {')
    for i, sc in enumerate(specials):
        p('        {{' + ', '.join(str(k) for k in sc['watch_ks']) + f'}}, special_{i}}},')
    p('    };')
    p('    return S;')
    p('}')
    p()
    p('//  What the search\'s fourth mechanism needs from this robot.')
    p('inline const PolishConfig &polish_config()')
    p('{')
    p('    static const PolishConfig P = [] {')
    p('        PolishConfig p;')
    if G:
        p('        p.watch = watch_given;')
    p('        p.forms = watch_forms();')
    p('        p.slots = watch_slots();')
    p('        p.fk = [](const Eigen::VectorXd &q) { return fk(q); };')
    p('        p.jac = [](const Eigen::VectorXd &q) { return jacobian(q); };')
    p('        p.w_rot = ONEVAR_W_ROT;')
    p(f'        p.polish_tol = {POLISH_REL * nik.L_reach(M)!r};')
    p(f'        p.polish_accept = {POLISH_ACCEPT_REL * nik.L_reach(M)!r};')
    p(f'        p.polish_iter = {POLISH_ITER};')
    p(f'        p.polish_finish = {POLISH_FINISH};')
    p(f'        p.locate_iter = {LOCATE_ITER};')
    p(f'        p.watch_near = {WATCH_NEAR!r};')
    p(f'        p.watch_zero = {WATCH_ZERO!r};')
    p(f'        p.seed_depth = {SEED_DEPTH};')
    p(f'        p.seed_stride = {SEED_STRIDE};')
    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    p('        p.revolute = {' + ', '.join('true' if M.vv[i] == 1 else 'false'
                                         for i in range(ndof)) + '};')
    p(f'        p.known_index = {jnames.index(known)};')
    p('        return p;')
    p('    }();')
    p('    return P;')
    p('}')
    p()


def write_onevar_top_cpp(M, name, known, f, n_samples=128, max_samples=4096,
                         R=None):
    '''Emit the 1-D search section of a robot's <Robot>.cpp.

       M            the TRUE arm's mechanism (nothing here is approximated)
       name         the robot the user asked about
       known        the variable the closed form assumes is known, e.g. 'th_2'
       f            the open stream of the robot file being assembled
       n_samples    where the resolution ladder starts
       max_samples  where it gives up looking for more
       R            the solved Robot, for the watch values of its closed form
                    (without it the search has no fourth mechanism)

       Returns the name of the entry point emitted.'''

    #  BOTH ROUNDED UP TO A POWER OF TWO, as in the python twin.  The
    #  resolution ladder re-uses the coarse grid's cached errors only when
    #  lo + span*(2k)/(2n) is the same double as lo + span*k/n, and that holds
    #  exactly when n is a power of two.
    n_samples = 1 << max(1, int(n_samples) - 1).bit_length()
    max_samples = max(n_samples, 1 << max(1, int(max_samples) - 1).bit_length())

    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    #  L_reach, never 0 (a pure wrist gets 1.0):  w_rot scales the acceptance
    #  tolerance, which at 0 would be a test no root can pass.
    w_rot = nik.L_reach(M)
    lo, hi, periodic = search_domain(M, known, ndof)

    print(section_banner('the 1-D search over %s   -- THE ENTRY POINT'
                         % known), file=f)
    print('''//
//   READ THIS FIRST.
//
//   %s could not be solved in closed form outright.  The section above
//   holds a closed form for every OTHER joint, given a value of %s.
//   It is exact for THIS arm -- no DH parameter was changed -- but only
//   at the values of %s that actually reach the goal pose.
//
//   solve(T) is the entry point.  It searches for those values and
//   returns complete joint vectors that reach T.  A joint vector taken
//   straight from the conditional closed form, at a value you picked
//   yourself, will NOT put the robot at the pose you asked for.
//
''' % (name, known, known), file=f)

    print('const char* const ROBOT          = "%s";' % name, file=f)
    print('const char* const KNOWN_VARIABLE = "%s";' % known, file=f)
    print('//  Chain order -- what a q vector is, and what comes back.', file=f)
    print(name_table_cpp(jnames, 'ONEVAR_JOINT_NAMES'), file=f)
    print('const int ONEVAR_NDOF = %d;' % ndof, file=f)
    print('', file=f)
    print('//  The weight that puts position error and orientation error', file=f)
    print('//  into comparable units:  one L_reach (half the arm stretched', file=f)
    print('//  out) per radian, in metres.', file=f)
    print('const double ONEVAR_W_ROT = %.17g;' % w_rot, file=f)
    print('', file=f)
    if periodic:
        print('//  %s is a revolute joint, so this is its WHOLE range:'
              % known, file=f)
        print('//  there is nothing outside it to search.', file=f)
    else:
        print('//  %s is PRISMATIC, and a DH table does not record how far'
              % known, file=f)
        print('//  a prismatic joint travels.  These bounds are therefore a', file=f)
        print('//  guess -- the sum of the arm\'s own lengths, which is past', file=f)
        print('//  anything it could reach.  Narrow them if you know the', file=f)
        print('//  real travel.', file=f)
    print('const double SEARCH_LO = %.17g;' % float(lo), file=f)
    print('const double SEARCH_HI = %.17g;' % float(hi), file=f)
    print('const bool   PERIODIC  = %s;' % ('true' if periodic else 'false'),
          file=f)
    print('', file=f)
    print('//  Where the resolution ladder starts, and where it gives up.', file=f)
    print('//  Both are powers of two, so that doubling the grid lands on', file=f)
    print('//  the coarser grid\'s points exactly and re-uses their errors.', file=f)
    print('const int N_SAMPLES   = %d;' % int(n_samples), file=f)
    print('const int MAX_SAMPLES = %d;' % int(max_samples), file=f)
    print('', file=f)
    print('//  A refined minimum counts as a SOLUTION only if it gets this', file=f)
    print('//  close to the goal pose:  a millionth of L_reach.', file=f)
    print('const double ACCEPT_TOL = %.17g;' % (1e-6 * float(w_rot)), file=f)
    print('//  Two solutions closer than this in every joint are one.', file=f)
    print('const double DEDUP_TOL  = 1e-6;', file=f)
    print('//  A watch value of T alone below WATCH_TOL:  the target is near a', file=f)
    print('//  degenerate condition no grid can locate;  read at TARGET_PROBES values.', file=f)
    print('const double WATCH_TOL  = %r;' % WATCH_TOL, file=f)
    print('const int TARGET_PROBES = %d;' % TARGET_PROBES, file=f)
    print('', file=f)

    write_watch_given_cpp(R, known, M, f)
    print(_BODY, file=f)

    return 'solve'


_BODY = '''
/////////////////////////////////////////////////////////////
//
//   The two robot-specific pieces the search takes as callbacks.
//
/////////////////////////////////////////////////////////////

//  Every closed-form branch at one assumed value.
//
//  -> joint vectors, ONEVAR_NDOF each, in ONEVAR_JOINT_NAMES order and
//  INCLUDING the assumed variable in its own chain position.  Empty when the
//  closed form reports the pose unreachable at that value, which is ordinary:
//  a branch is typically defined over part of the range, not all of it.
inline std::vector<Eigen::VectorXd> branches_at(const Eigen::Matrix4d &T, double value)
{
    //  Nothing is guarded here.  Where the closed form divides by zero or
    //  takes the root of a negative, IEEE arithmetic gives inf or NaN
    //  quietly;  that means the branch is undefined at this value, and
    //  errors() turns it into INF.
    return ikin_given(T, value);
}


//  Pose error of each branch at one assumed value;  INF where undefined.
//  This is the function the search minimises, one entry per branch.
inline std::vector<double> errors(const Eigen::Matrix4d &T, double value)
{
    const std::vector<Eigen::VectorXd> qs = branches_at(T, value);
    std::vector<double> out;
    out.reserve(qs.size());
    for (size_t i = 0; i < qs.size(); ++i) {
        if (!qs[i].allFinite()) {
            out.push_back(INF);
            continue;
        }
        const Eigen::Matrix4d Tq = fk(qs[i]);
        if (!Tq.allFinite()) {
            out.push_back(INF);
            continue;
        }
        out.push_back(pose_error(Tq, T, ONEVAR_W_ROT).metric);
    }
    return out;
}


inline SearchConfig search_config(int n_samples = N_SAMPLES)
{
    SearchConfig cfg;
    cfg.lo = SEARCH_LO;
    cfg.hi = SEARCH_HI;
    cfg.periodic = PERIODIC;
    cfg.n_samples = n_samples;
    cfg.max_samples = MAX_SAMPLES;
    cfg.accept_tol = ACCEPT_TOL;
    cfg.dedup_tol = DEDUP_TOL;
    cfg.refine_iters = 80;
    cfg.revolute = polish_config().revolute;
    return cfg;
}


/////////////////////////////////////////////////////////////
//
//   THE ENTRY POINT.
//
/////////////////////////////////////////////////////////////

//  Goal pose T -> every joint-solution-vector that reaches it, one
//  IKSolution (ikbt_types.h) per root found:  source "onevar", branch the
//  row of the conditional closed form the root lies on (several roots can
//  share one), known_value the assumed variable's value there, n_samples
//  the grid resolution the search settled at.  fk_error is RE-MEASURED from
//  the q returned.  A root found when the ladder reached MAX_SAMPLES
//  carries a warning:  the answer was still changing, so completeness is
//  unproven.  repair = true:  near a degenerate condition of T alone, the
//  rows of a SPECIAL CASE (redundancy_design.md §4.7) are polished on the
//  true arm and added where new, source "special".
inline std::vector<IKSolution> solve(const Eigen::Matrix4d &T,
                                     int n_samples = N_SAMPLES, bool repair = false)
{
    const std::vector<SearchRoot> roots =
        onevar_solve(T, branches_at, errors, search_config(n_samples), &polish_config());
    std::vector<IKSolution> out;
    for (const SearchRoot &r : roots) {
        IKSolution s;
        s.q = wrap_q(r.q, polish_config());      // revolute joints in [-pi, pi)
        s.branch = r.branch;
        s.source = "onevar";
        s.fk_error = pose_error(fk(s.q), T, ONEVAR_W_ROT).metric;
        s.cond_J = cond(s.q);
        s.known_value = r.known_value;
        s.n_samples = r.n_samples;
        if (!r.settled)
            add_warning(s, "completeness_unproven");
        //  A root polished beside a break of the closed form says which
        //  break, and is marked degenerate:  it sits near a condition where
        //  the formula, not necessarily the arm, fails.
        if (r.polished >= 0) {
            const int k = r.polished;
            Watch w;
            w.variable = watch_variables()[k];
            w.form = watch_forms()[k];
            w.condition = watch_conditions()[k];
            const std::vector<std::vector<double> > wv = watch_given(T, r.known_value);
            const std::vector<int> &ks = watch_slots()[r.branch];
            for (size_t j = 0; j < ks.size(); ++j)
                if (ks[j] == k && r.branch < (int) wv.size() && j < wv[r.branch].size())
                    w.value = wv[r.branch][j];
            s.watch.push_back(w);
            s.degenerate = true;
            if (s.cond_J > 1e8)
                add_warning(s, "arm_singular");
        }
        out.push_back(s);
    }

    //  NEAR A DEGENERATE CONDITION OF T ALONE (watch_target()):  the same at
    //  every value of the assumed variable, so no grid locates it, and the
    //  closed form loses precision at every value tried.  Read at
    //  TARGET_PROBES values, the smallest finite magnitude kept.  Every
    //  solution says so, and an empty answer becomes one with exists false,
    //  so an empty vector keeps meaning nothing found AND nothing near.
    std::vector<double> best(watch_scale().size(),
                             std::numeric_limits<double>::infinity());
    std::vector<bool> is_target(watch_scale().size(), false);
    for (int k : watch_target())
        is_target[k] = true;
    if (!watch_target().empty())
        for (int i = 0; i < TARGET_PROBES; ++i) {
            const double v = SEARCH_LO + (SEARCH_HI - SEARCH_LO) * (i + 0.5) / TARGET_PROBES;
            const std::vector<std::vector<double> > wv = watch_given(T, v);
            for (size_t b = 0; b < wv.size() && b < watch_slots().size(); ++b)
                for (size_t j = 0; j < wv[b].size(); ++j) {
                    const int k = watch_slots()[b][j];
                    const double x = std::fabs(wv[b][j]);
                    if (is_target[k] && x == x && x < best[k])
                        best[k] = x;
                }
        }
    std::vector<Watch> near;
    for (int k : watch_target())
        if (best[k] < WATCH_TOL) {
            Watch w;
            w.variable = watch_variables()[k];
            w.form = watch_forms()[k];
            w.condition = watch_conditions()[k];
            w.value = best[k];
            near.push_back(w);
        }

    //  REPAIRED MODE:  the special cases whose conditions T is on or near.
    //  The twin of _special_roots_<R>() in IK_onevar<R>.py.
    int added = 0;
    if (repair) {
        const PolishConfig &pc = polish_config();
        const bool settled = roots.empty() || roots[0].settled;
        const int n = roots.empty() ? n_samples : roots[0].n_samples;
        for (const SpecialCase &sc : onevar_specials()) {
            bool hit = false;
            for (int k : sc.watch_ks)
                hit = hit || best[k] < WATCH_TOL;
            if (!hit)
                continue;
            for (const Eigen::VectorXd &q0 : sc.rows(T)) {
                if (!q0.allFinite())
                    continue;
                const SolveResult r = solve_numeric(pc.fk, pc.jac, q0, T, pc.w_rot,
                                                    pc.polish_tol, pc.polish_finish);
                if (!(r.metric <= pc.polish_accept))
                    continue;
                const Eigen::VectorXd qq = wrap_q(r.q, pc);
                bool dup = false;
                for (const IKSolution &o : out) {
                    if (!o.exists)
                        continue;
                    double d = 0.0;
                    for (int i = 0; i < qq.size(); ++i) {
                        double x = qq[i] - o.q[i];
                        if (pc.revolute[i])
                            x = std::remainder(x, 2.0 * M_PI);
                        d = std::max(d, std::fabs(x));
                    }
                    dup = dup || d < DEDUP_TOL;
                }
                if (dup)
                    continue;
                IKSolution s;
                s.q = qq;
                s.branch = -1;
                s.source = "special";
                s.fk_error = pose_error(fk(qq), T, ONEVAR_W_ROT).metric;
                s.cond_J = cond(qq);
                s.known_value = qq[pc.known_index];
                s.n_samples = n;
                if (!settled)
                    add_warning(s, "completeness_unproven");
                add_warning(s, "special_case");
                out.push_back(s);
                ++added;
            }
        }
    }

    if (near.empty())
        return out;
    if (added > 0) {
        //  A special case supplied roots:  still degenerate, with the
        //  condition in watch, but neither the warning nor the placeholder.
        for (IKSolution &s : out) {
            s.degenerate = true;
            s.watch.insert(s.watch.end(), near.begin(), near.end());
        }
        return out;
    }
    if (out.empty()) {
        IKSolution s;
        s.q = Eigen::VectorXd::Constant(ONEVAR_NDOF, std::numeric_limits<double>::quiet_NaN());
        s.exists = false;
        s.source = "onevar";
        s.n_samples = n_samples;
        out.push_back(s);
    }
    for (IKSolution &s : out) {
        s.degenerate = true;
        s.watch.insert(s.watch.end(), near.begin(), near.end());
        add_warning(s, "degenerate_target");
    }
    return out;
}

//  solve(T, true):  repaired mode at the default resolution, as on the
//  symbolic path.
inline std::vector<IKSolution> solve(const Eigen::Matrix4d &T, bool repair)
{
    return solve(T, N_SAMPLES, repair);
}


//  The raw scan at ONE resolution:  for plotting the error curves, and for
//  understanding a pose that comes back unreachable.  solve() does not stop
//  at one resolution -- it climbs a ladder of them until the answer stops
//  changing.
inline void error_curves(const Eigen::Matrix4d &T, int n_samples,
                         std::vector<double> &values,
                         std::vector<std::vector<double> > &curves)
{
    ErrorCache cache;
    scan_curves(T, n_samples, cache, errors,
                search_config(n_samples), values, curves);
}
'''


MAIN = '''

/////////////////////////////////////////////////////////////
//
//   TEST CODE:  pick a pose the arm can reach, then search its way back.
//
//   THE POSE IS RANDOM AND THE SEED IS PRINTED.  What goes wrong here is
//   pose-dependent -- a pair of roots too close together for the starting
//   grid, a branch undefined over most of the range -- so a fixed seed would
//   exercise one pose forever.  Pass the printed seed back to get the same
//   pose again:
//
//       g++ -std=c++17 -O2 -DIKBT_MAIN <this file> -o ik_onevar -lm
//       ./ik_onevar <seed>
//
/////////////////////////////////////////////////////////////

#ifdef IKBT_MAIN

//  main() has to be at global scope, so the self-test reaches back into the
//  robot's namespace from outside it.
using namespace ikbt;
using namespace ikbt::**IDENT**;

int main(int argc, char **argv)
{
    //  std::rand rather than <random>:  all that is wanted is a pose that
    //  differs run to run and can be reproduced, and srand/rand is the same
    //  two lines in every version of C++.
    const unsigned seed = (argc > 1) ? (unsigned) std::strtoul(argv[1], 0, 10)
                                     : (unsigned) 12345u;
    std::srand(seed);

    Eigen::VectorXd q_true(ONEVAR_NDOF);
    for (int i = 0; i < ONEVAR_NDOF; ++i)
        q_true[i] = -1.0 + 2.0 * (std::rand() / (double) RAND_MAX);
    const Eigen::Matrix4d T = fk(q_true);

    std::printf("%s:  searching over %s in [%.3f, %.3f]   (seed %u)\\n",
                ROBOT, KNOWN_VARIABLE, SEARCH_LO, SEARCH_HI, seed);
    std::printf("  a reachable pose, from joints:\\n   ");
    for (int i = 0; i < ONEVAR_NDOF; ++i)
        std::printf(" %s=%.4f", ONEVAR_JOINT_NAMES[i], q_true[i]);
    std::printf("\\n");

    std::vector<IKSolution> all = solve(T), sols;
    for (const IKSolution &s : all) {
        for (const std::string &w : s.warnings)
            std::printf("  warning %s:  %s\\n", w.c_str(), warning_meaning(w).c_str());
        if (s.exists)
            sols.push_back(s);
    }
    std::printf("  %d solution(s) found, at %d samples:\\n",
                (int) sols.size(),
                sols.empty() ? N_SAMPLES : sols[0].n_samples);

    //  THE ERROR IS RE-MEASURED HERE, from the joint vector actually
    //  returned.  Reprinting the number the search accepted would test
    //  nothing.
    double worst = 0.0;
    for (size_t i = 0; i < sols.size(); ++i) {
        const double e = pose_error(fk(sols[i].q), T,
                                    ONEVAR_W_ROT).metric;
        worst = std::max(worst, e);
        std::printf("    %s = %8.4f   error %.3e\\n", KNOWN_VARIABLE,
                    sols[i].known_value, e);
        std::printf("      ");
        for (int j = 0; j < ONEVAR_NDOF; ++j)
            std::printf(" %s=%.4f", ONEVAR_JOINT_NAMES[j], sols[i].q[j]);
        std::printf("\\n");
    }

    if (sols.empty()) {
        std::printf("    none -- try a larger MAX_SAMPLES\\n");
        return 0;
    }

    std::printf("  worst round-trip error %.3e   (accept tolerance %.1e)\\n",
                worst, ACCEPT_TOL);

    //  the pose was built from q_true, so q_true had better be among them
    double nearest = INF;
    for (size_t i = 0; i < sols.size(); ++i)
        nearest = std::min(nearest, max_abs_diff(sols[i].q, q_true));
    if (nearest >= 1e-6)
        std::printf("  The random starting pose is MISSING -- the closest is "
                    "%.1e away\\n", nearest);
    return 0;
}

#endif   // IKBT_MAIN
'''
