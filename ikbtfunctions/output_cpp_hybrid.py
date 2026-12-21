#!/usr/bin/python
#
#   output_cpp_hybrid.py --  the hybrid method's C++ top level
#
#   The twin of output_hybrid_python.write_hybrid_top(), entry point for entry
#   point.  The python twin writes FOUR modules;  in C++ a hybrid solve is four
#   SECTIONS of the one file the true arm gets -- CodeGen/Cpp/XCppCode/X.cpp --
#   and this emits the last of them:
#
#       fk_X_d(q)                  derived arm, FK        fk_body_cpp()
#       ikin_X_d(T)                derived arm, closed    output_cpp_code()
#                                    form
#       fk(q), jacobian(q)         TRUE arm               fk_body_cpp()
#       ikin_approx / refine_seed  the two phases  <-     this module
#         / refine_all               THE ENTRY POINT
#
#   TWO ARMS IN ONE NAMESPACE, AND THE SUFFIX SAYS WHICH.  The true arm takes
#   the plain names, since the namespace is already its name;  the derived arm
#   keeps `_X_d`, so that `fk()` and `fk_X_d()` cannot be confused for one
#   another.
#
#   TWO ENTRY POINTS, BECAUSE A SEED IS A CHOICE.  Phase IIa refines one seed;
#   Phase II is a wrapper that refines them all.  The seeds are different
#   postures -- elbow up or down, wrist flipped -- and which one is wanted
#   depends on obstacles, joint limits and where the arm is now, none of which
#   is known here.  Damped least squares stays in the basin of the seed it is
#   given, so choosing the seed is how the caller chooses the posture.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_cpp import section_banner
from ikbtfunctions.output_cpp_common import cpp_identifier, name_table_cpp


#  The shared numerics, in dependency order.  ikbt_dls.h is the C++ copy of
#  ikbtbasics/numeric_ik.solve_numeric();  the two are checked against each
#  other by `python3 -m scripts.cpp_closed_loop_check --dls`.
CORE_HEADERS = ['ikbt_types.h', 'ikbt_pose_error.h', 'ikbt_dls.h']


#  Phase I needs a seed NEAR the answer:  the goal pose comes from the TRUE arm,
#  which the approximate arm often cannot quite reach.  So the approximate arm's
#  closed form, as written into the hybrid .cpp, calls these, which clamp
#  only while ikin_approx() has seed_clamping on (when no branch is finite).  (output_hybrid_python.SEED_CLAMPS_PY is the
#  python twin.)
SEED_CLAMPS_CPP = '''
//  Phase I wants a seed NEAR the answer:  the goal pose comes from the TRUE
//  arm, which the approximate arm often cannot quite reach.  When no branch is
//  finite, ikin_approx() solves again with seed_clamping on, and these three
//  clamp instead of returning NaN.  Off, they are std::acos, asin and sqrt.
//  (A flag shared by every caller:  not for use from several threads at once.)
inline bool seed_clamping = false;
inline double seed_acos(double x) { return std::acos(seed_clamping ? std::min(1.0, std::max(-1.0, x)) : x); }
inline double seed_asin(double x) { return std::asin(seed_clamping ? std::min(1.0, std::max(-1.0, x)) : x); }
inline double seed_sqrt(double x) { return std::sqrt(seed_clamping ? std::max(0.0, x) : x); }
'''


def seed_calls(body):
    '''The approximate arm's C++ closed form with acos, asin and sqrt sent to
       the clamped versions in SEED_CLAMPS_CPP.'''
    for fn in ('acos', 'asin', 'sqrt'):
        body = body.replace(f'std::{fn}(', f'seed_{fn}(')
    return body


def write_hybrid_top_cpp(M_true, true_name, derived_name, edits_text,
                         cost_text, f):
    '''Emit the two-phase section of the true arm's <Robot>.cpp.

       M_true        the TRUE arm's mechanism, for w_rot and the joint names
       true_name     the robot the user asked about
       derived_name  the simplified arm that was actually solved in closed form
       edits_text    human-readable list of the DH changes ('d_5: 57 -> 0')
       cost_text     the task-space cost of those changes, or ''
       f             the open stream of the robot file being assembled

       Returns the name of the operational entry point emitted.'''

    dident = cpp_identifier(derived_name)
    ndof = M_true.ndof
    jnames = [str(s) for s in nik.joint_symbols(M_true, ndof)]

    #  w_rot HAS NO CORRECT DEFAULT, so it is computed per robot and baked
    #  into the generated file:  one L_reach (half the arm stretched out)
    #  per radian, the same trade-off relative to size on any arm.
    w_rot = nik.L_reach(M_true)

    print(section_banner('the two phases   -- THE ENTRY POINT   (%s)'
                         % true_name), file=f)
    print('''//
//   READ THIS FIRST.
//
//   %s could not be solved in closed form.  What IS solved, in the
//   section above, is a SIMPLIFIED arm, %s, obtained by changing
//
//       %s%s
//
//   That closed form is exact for the simplified arm and only approximate
//   for %s.  Phase II corrects it by damped least squares against the true
//   arm's own forward kinematics.  A joint vector that has not been through
//   Phase II will not put the real robot at the pose you asked for.
//
''' % (true_name, derived_name, edits_text,
       ('   (%s)' % cost_text) if cost_text else '', true_name), file=f)

    print('const char* const TRUE_ROBOT      = "%s";' % true_name, file=f)
    print('const char* const APPROXIMATE_ARM = "%s";' % derived_name, file=f)
    print('const char* const DH_CHANGES      = "%s";'
          % edits_text.replace('"', '\\"'), file=f)
    print(name_table_cpp(jnames, 'HYBRID_JOINT_NAMES'), file=f)
    #  NO `const int NDOF` HERE:  the true arm's FK section already declares
    #  it, in this same namespace and from the same M_true.ndof.
    print('', file=f)
    print('//  The weight that puts position error and orientation error', file=f)
    print('//  into comparable units:  one L_reach (half the arm stretched', file=f)
    print('//  out) per radian, in meters.', file=f)
    print('const double W_ROT = %.17g;' % w_rot, file=f)
    print('', file=f)
    print('//  Phase II has converged when the TRUE arm reaches the goal pose', file=f)
    print('//  this closely, in the pose_error metric:  the default tol of', file=f)
    print('//  refine_seed() and refine_all().', file=f)
    print('const double REFINE_TOL = 1e-9;', file=f)
    print('', file=f)

    print(_PHASES.replace('**DIDENT**', dident), file=f)

    return 'refine_seed'


_PHASES = '''
/////////////////////////////////////////////////////////////
//
//   PHASE I -- every closed-form solution of the APPROXIMATE arm
//
/////////////////////////////////////////////////////////////

//  Goal pose T -> the approximate arm's B closed-form rows, NDOF each, in
//  HYBRID_JOINT_NAMES order.  Row b is branch b at every T:  a row with NaN
//  is a branch that does not exist at T, kept in place so that position
//  means branch.
//
//  THESE ARE SEEDS, NOT ANSWERS.  Pass the one you want to refine_seed(),
//  or call refine_all().
inline std::vector<Eigen::VectorXd> ikin_approx(const Eigen::Matrix4d &T)
{
    std::vector<Eigen::VectorXd> rows = ikin_**DIDENT**(T);
    for (const Eigen::VectorXd &r : rows)
        if (r.allFinite())
            return rows;
    //  T is just out of the approximate arm's reach:  clamp, for seeds
    seed_clamping = true;
    rows = ikin_**DIDENT**(T);
    seed_clamping = false;
    return rows;
}


/////////////////////////////////////////////////////////////
//
//   PHASE IIa -- refine ONE seed against the TRUE arm
//
//   This is the call to use in operation:  pick the posture you want --
//   normally the branch nearest where the arm is now -- and refine that seed.
//
/////////////////////////////////////////////////////////////

//  Correct one seed against the TRUE arm's FK, by damped least squares.
//
//      T       the goal pose, in the DH table's length units
//      q_seed  NDOF joint values to start from, in HYBRID_JOINT_NAMES order.
//              Normally one row of ikin_approx(T), but any joint vector
//              will do -- the arm's current joint-pose, for instance.
//
//  Returns an IKSolution (ikbt_types.h) with source "hybrid", q_seed and
//  iterations set, and branch -1:  the seed is the caller's, not a row of the
//  closed form (refine_all() sets it).  A seed with NaN is a branch that does
//  not exist at T:  exists is false and q is all NaN.
//
//  CONVERGED MEANS fk_error <= tol.  Otherwise q is all NaN and `warnings`
//  holds misses_target:  the search got lost, or the true arm does not reach
//  T from this seed.  fk_error still says how close it came.
//
//  Refinement stays in the basin of the seed it is given, which is why this
//  takes a seed rather than choosing one.
inline IKSolution refine_seed(const Eigen::Matrix4d &T, const Eigen::VectorXd &q_seed,
                              double tol = REFINE_TOL, int max_iter = 100)
{
    IKSolution s;
    s.source = "hybrid";
    s.q = Eigen::VectorXd::Constant(NDOF, std::numeric_limits<double>::quiet_NaN());
    s.q_seed = q_seed;
    s.iterations = 0;
    if ((int) q_seed.size() != NDOF) {
        add_warning(s, "bad_seed");
        return s;
    }
    if (!q_seed.allFinite()) {
        s.exists = false;
        add_warning(s, "no_seed");
        return s;
    }

    const SolveResult r = solve_numeric(fk, jacobian, q_seed, T, W_ROT, tol, max_iter);
    s.q = r.q;
    s.iterations = r.iterations;
    s.fk_error = pose_error(fk(s.q), T, W_ROT).metric;
    s.cond_J = cond(s.q);
    if (!(s.fk_error <= tol)) {
        //  lost:  NaN, like a branch that does not exist;  fk_error stays
        add_warning(s, "misses_target");
        s.q = Eigen::VectorXd::Constant(NDOF, std::numeric_limits<double>::quiet_NaN());
    }
    return s;
}


/////////////////////////////////////////////////////////////
//
//   PHASE II -- refine EVERY seed, to see which postures survive
//
//   A wrapper over Phase IIa, for learning which branches the true arm can
//   actually reach.  Run it once, then call refine_seed() on the posture you
//   want from then on.
//
/////////////////////////////////////////////////////////////

//  Entry b is refine_seed() from row b of ikin_approx(T), with branch = b.
//  If any entry has no q (no seed, or its refinement missed T), every entry
//  carries the warning may_be_incomplete:  the true arm may have a posture
//  that this list does not.
inline std::vector<IKSolution> refine_all(const Eigen::Matrix4d &T,
                                          double tol = REFINE_TOL,
                                          int max_iter = 100)
{
    const std::vector<Eigen::VectorXd> seeds = ikin_approx(T);
    std::vector<IKSolution> out;
    bool short_list = false;
    for (size_t b = 0; b < seeds.size(); ++b) {
        out.push_back(refine_seed(T, seeds[b], tol, max_iter));
        out.back().branch = (int) b;
        short_list = short_list || !out.back().q.allFinite();
    }
    if (short_list)
        for (IKSolution &s : out)
            add_warning(s, "may_be_incomplete");
    return out;
}
'''


MAIN = '''

/////////////////////////////////////////////////////////////
//
//   TEST CODE.  Build it with
//       g++ -std=c++17 -O2 -DIKBT_MAIN <this file> -o ik_hybrid -lm
//
/////////////////////////////////////////////////////////////

#ifdef IKBT_MAIN

//  main() has to be at global scope, so the self-test reaches back into the
//  robot's namespace from outside it.
using namespace ikbt;
using namespace ikbt::**IDENT**;

int main(void)
{
    //  A round trip:  pick joint values, build the pose they produce on the
    //  TRUE arm, and see whether the two phases recover them.
    const double q_all[6] = {0.4, -0.6, 0.7, 0.9, -0.5, 0.3};
    Eigen::VectorXd q_demo = Eigen::VectorXd::Zero(NDOF);
    for (int i = 0; i < NDOF && i < 6; ++i)
        q_demo[i] = q_all[i];
    const Eigen::Matrix4d T_goal = fk(q_demo);

    std::printf("\\n  %s -- hybrid IK via %s\\n", TRUE_ROBOT, APPROXIMATE_ARM);
    std::printf("  approximated by: %s\\n", DH_CHANGES);
    std::printf("  goal pose T_goal is FK(");
    for (int i = 0; i < NDOF; ++i)
        std::printf("%s%.2f", i ? " " : "", q_demo[i]);
    std::printf(") on the TRUE arm\\n\\n");

    std::vector<Eigen::VectorXd> seeds = ikin_approx(T_goal);
    std::printf("  PHASE I: %d branch(es) of the approximate arm, NaN where a branch\\n",
                (int) seeds.size());
    std::printf("           does not exist at T_goal\\n");
    std::printf("           joints: ");
    for (int j = 0; j < NDOF; ++j)
        std::printf("%s%s", j ? "  " : "", HYBRID_JOINT_NAMES[j]);
    std::printf("\\n");
    for (size_t i = 0; i < seeds.size(); ++i) {
        std::printf("     [%d] ", (int) i);
        for (int j = 0; j < NDOF; ++j)
            std::printf(" %8.4f", seeds[i][j]);
        std::printf("\\n");
    }

    std::printf("\\n  PHASE II: every seed scored against the true arm\\n");
    std::vector<IKSolution> all = refine_all(T_goal);
    for (size_t i = 0; i < all.size(); ++i) {
        if (!all[i].exists) {
            std::printf("     [%d]  does not exist at T_goal\\n", all[i].branch);
            continue;
        }
        std::printf("     [%d] ", all[i].branch);
        for (int j = 0; j < NDOF; ++j)
            std::printf(" %8.4f", all[i].q[j]);
        std::printf("   fk_error %.2e  %2d iters  %s\\n",
                    all[i].fk_error, all[i].iterations,
                    all[i].warnings.empty() ? "converged"
                                            : all[i].warnings[0].c_str());
    }

    for (size_t i = 0; i < seeds.size(); ++i) {
        if (!seeds[i].allFinite())
            continue;
        std::printf("\\n  PHASE IIa: refining the first finite seed on its own -- this is\\n");
        std::printf("             the call you use in operation, once you know which\\n");
        std::printf("             posture you want\\n");
        IKSolution r = refine_seed(T_goal, seeds[i]);
        std::printf("     q        ");
        for (int j = 0; j < NDOF; ++j)
            std::printf(" %8.4f", r.q[j]);
        std::printf("\\n     fk_error  %.3e   iterations %d\\n\\n",
                    r.fk_error, r.iterations);
        break;
    }
    return 0;
}

#endif   // IKBT_MAIN
'''
