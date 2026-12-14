#!/usr/bin/python
#
#   output_cpp_redundant.py --  a redundant arm's C++ top level (roadmap S7)
#
#   The twin of output_redundant_python.write_redundant_top().  In C++ a
#   redundant solve is three sections of the one file the robot gets,
#   CodeGen/Cpp/Planar4RCppCode/Planar4R.cpp:
#
#       the arm's FK and Jacobian          output_cpp_common.fk_body_cpp()
#       ikin_given(T, th_4), the closed    output_cpp.output_cpp_code(free=...)
#         form with the free joints as
#         arguments
#       solve(T), the best joint-poses     this module
#         by manipulability  <- THE ENTRY POINT
#
#   The search itself is generic and lives in Cpp_src/ikbt_redundant.h;  this
#   module emits the robot's constants and the callbacks the search takes.
#   solve() returns an ikbt::IKFamily, the python family dict member for key.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import ikbtbasics.numeric_ik as nik
from ikbtfunctions.output_cpp import section_banner
from ikbtfunctions.output_cpp_common import name_table_cpp
from ikbtfunctions.output_onevar_python import search_domain
from ikbtfunctions.output_redundant_python import N_GRID_1, N_GRID_2


CORE_HEADERS = ['ikbt_types.h', 'ikbt_pose_error.h', 'ikbt_dls.h', 'ikbt_redundant.h']


def _list(xs, fmt=repr):
    return '{' + ', '.join(fmt(x) for x in xs) + '}'


def _b(x):
    return 'true' if x else 'false'


def write_redundant_top_cpp(M, name, free, m_rank, f):
    '''Emit the search section of a redundant arm's <Robot>.cpp.

       M        the arm's mechanism
       name     the robot's name
       free     the free joints, e.g. ['th_4'] or ['d_1', 'th_8']
       m_rank   the Jacobian's generic rank m (the rank gate's)
       f        the open stream of the robot file being assembled

       The constants are computed exactly as write_redundant_top() computes
       its own, so the two languages search the same grid.'''

    ndof = M.ndof
    jnames = [str(s) for s in nik.joint_symbols(M, ndof)]
    free = list(free)
    free_index = [jnames.index(j) for j in free]
    kr = len(free)
    w_rot = float(nik.L_reach(M))
    lo, hi, periodic = zip(*[search_domain(M, j, ndof) for j in free])
    n_grid = N_GRID_1 if kr == 1 else N_GRID_2
    revolute = [bool(M.vv[i] == 1) for i in range(ndof)]

    p = lambda s='': print(s, file=f)
    p(section_banner('the search over the free joints   -- THE ENTRY POINT'))
    p(f'''//
//   READ THIS FIRST.
//
//   {name} is REDUNDANT:  {ndof} joints, but its hand can move in only
//   {m_rank} independent directions, so every end-effector-pose it can
//   reach is reached by infinitely many joint-poses.  ikin_given() above
//   gives every other joint in closed form in terms of the free joint(s)
//   {', '.join(free)};  any value of them gives an exact answer where a
//   branch exists.
//
//   solve(T) chooses the values:  it returns the joint-poses that reach T
//   with the best manipulability (times a joint-limit merit if you pass
//   limits), one per distinct optimum.  nullspace(q) says how to move the
//   joints without moving the hand.
//''')
    p(f'const char* const ROBOT = "{name}";')
    p('//  Chain order -- what a q vector is, and what comes back.')
    p(name_table_cpp(jnames, 'REDUNDANT_JOINT_NAMES'))
    p('//  The free joints, and their positions in REDUNDANT_JOINT_NAMES.')
    p(name_table_cpp(free, 'FREE_VARIABLES'))
    p(f'const int FREE_INDEX[] = {_list(free_index, str)};')
    p('//  The rank of the Jacobian:  how many directions the hand can move in.')
    p(f'const int M_RANK = {m_rank};')
    p(f'const bool REVOLUTE[] = {_list(revolute, _b)};')
    p()
    p('//  One L_reach (half the arm stretched out) per radian:  the weight')
    p('//  that puts position and orientation error in comparable units.')
    p(f'const double W_ROT = {w_rot!r};')
    p()
    p('//  The range searched for each free joint.  A revolute joint is')
    p('//  periodic:  its whole circle.  A prismatic one has no travel in the')
    p("//  DH table, so its range is a guess (the arm's own lengths);  narrow it")
    p('//  to the real travel if you know it.')
    p(f'const double SEARCH_LO[] = {_list([float(x) for x in lo])};')
    p(f'const double SEARCH_HI[] = {_list([float(x) for x in hi])};')
    p(f'const bool PERIODIC[] = {_list(periodic, _b)};')
    p('//  Samples per free joint (the grid is N_GRID to the power kr).')
    p(f'const int N_GRID = {n_grid};')
    p('//  A sample is an answer only if FK reproduces T this closely:')
    p('//  a millionth of L_reach.')
    p(f'const double ACCEPT_TOL = {1e-6 * w_rot!r};')
    p('//  Two joint-poses closer than this in every joint are one optimum')
    p('//  (radians;  a prismatic joint in units of L_reach).')
    p('const double DEDUP_TOL = 1e-5;')
    p('const double SINGULAR_COND = 1e8;')
    p('//  The joint-limit merit is flat over the middle (1 - 2 BETA) of each range.')
    p('const double BETA = 0.1;')
    args = ', '.join(f'psi({i})' for i in range(kr))
    p(_BODY.replace('**GIVEN_ARGS**', args))


_BODY = '''
/////////////////////////////////////////////////////////////
//
//   The robot-specific pieces the search takes.
//
/////////////////////////////////////////////////////////////

inline std::vector<bool> revolute_joints()
{
    return std::vector<bool>(REVOLUTE, REVOLUTE + NDOF);
}

inline std::vector<int> free_index()
{
    return std::vector<int>(FREE_INDEX, FREE_INDEX + N_FREE_VARIABLES);
}

//  Every branch of the closed form at the free-joint values psi
//  (FREE_VARIABLES order).
inline std::vector<Eigen::VectorXd> branches_at(const Eigen::Matrix4d &T,
                                                const Eigen::VectorXd &psi)
{
    return ikin_given(T, **GIVEN_ARGS**);
}

//  The Jacobian in the hand frame, rotation rows scaled by W_ROT.
inline Eigen::MatrixXd scaled_jacobian(const Eigen::VectorXd &q)
{
    Eigen::MatrixXd J = jacobian(q);
    J.bottomRows<3>() *= W_ROT;
    return J;
}

//  The analysis of one joint-pose q (ikbt_redundant.h, NullspaceInfo):  N,
//  NDOF x kr, with J N = 0;  cond_J, cond_Js and the manipulability.
inline NullspaceInfo nullspace(const Eigen::VectorXd &q)
{
    return nullspace_of(scaled_jacobian(q), M_RANK, free_index());
}

//  What solve() maximizes:  the manipulability at q, times, when limits is
//  not empty (NDOF x 2:  low, high per joint, REDUNDANT_JOINT_NAMES order),
//  a merit that is 1 while every joint is in the middle of its range and
//  falls smoothly to 0 at a limit.
inline double merit(const Eigen::VectorXd &q,
                    const Eigen::MatrixXd &limits = Eigen::MatrixXd())
{
    return manipulability_merit(scaled_jacobian(q), M_RANK, q, limits,
                                revolute_joints(), BETA);
}

inline RedundantConfig redundant_config(int n_grid = N_GRID)
{
    RedundantConfig cfg;
    cfg.lo.assign(SEARCH_LO, SEARCH_LO + N_FREE_VARIABLES);
    cfg.hi.assign(SEARCH_HI, SEARCH_HI + N_FREE_VARIABLES);
    cfg.periodic.assign(PERIODIC, PERIODIC + N_FREE_VARIABLES);
    cfg.n_grid = n_grid;
    cfg.accept_tol = ACCEPT_TOL;
    cfg.w_rot = W_ROT;
    cfg.revolute = revolute_joints();
    cfg.dedup_tol = DEDUP_TOL;
    return cfg;
}


/////////////////////////////////////////////////////////////
//
//   THE ENTRY POINT.
//
/////////////////////////////////////////////////////////////

//  Goal end-effector-pose T -> one IKFamily (ikbt_redundant.h):  optima
//  holds one IKSolution per distinct optimum, best merit first, each with
//  source "redundant", psi (the free joints' values), merit and cond_Js.
//  optima is empty when no sample of any branch reached T:  T is out of
//  reach, or off the M_RANK-dimensional set of poses the arm reaches.
//
//  Revolute joints come back in [-pi, pi), or, when limits is given, at the
//  turn merit() scored:  inside the limits when it can be.
inline IKFamily solve(const Eigen::Matrix4d &T,
                      const Eigen::MatrixXd &limits = Eigen::MatrixXd(),
                      int n_grid = N_GRID)
{
    const bool lim = limits.size() > 0;
    const std::vector<FamilyPoint> found = search_family(
        T, branches_at, [](const Eigen::VectorXd &q) { return fk(q); },
        [&](const Eigen::VectorXd &q) { return merit(q, limits); },
        redundant_config(n_grid));
    const Eigen::VectorXd low = lim ? Eigen::VectorXd(limits.col(0))
                                    : Eigen::VectorXd::Constant(NDOF, -M_PI);
    IKFamily fam;
    fam.m = M_RANK;
    fam.kr = N_FREE_VARIABLES;
    fam.free.assign(FREE_VARIABLES, FREE_VARIABLES + N_FREE_VARIABLES);
    fam.merit = lim ? "manipulability x joint limits" : "manipulability";
    for (const FamilyPoint &s : found) {
        const NullspaceInfo ns = nullspace(s.q);
        IKSolution d;
        d.q = wrap_from(s.q, low, revolute_joints());
        d.branch = s.branch;
        d.source = "redundant";
        d.fk_error = s.fk_error;
        d.cond_J = ns.cond_J;
        d.psi = s.psi;
        d.merit = s.merit;
        d.cond_Js = ns.cond_Js;
        if (d.cond_J > SINGULAR_COND)
            add_warning(d, "arm_singular");
        fam.optima.push_back(d);
    }
    return fam;
}
'''


MAIN = '''

/////////////////////////////////////////////////////////////
//
//   TEST CODE:  a random joint-pose, its T, and what solve() makes of it.
//   The seed is printed;  pass it back to get the same joint-pose again:
//
//       g++ -std=c++17 -O2 -DIKBT_MAIN <this file> -o ik_redundant -lm
//       ./ik_redundant <seed>
//
/////////////////////////////////////////////////////////////

#ifdef IKBT_MAIN

using namespace ikbt;
using namespace ikbt::**IDENT**;

int main(int argc, char **argv)
{
    const unsigned seed = (argc > 1) ? (unsigned) std::strtoul(argv[1], 0, 10)
                                     : (unsigned) 12345u;
    std::srand(seed);
    Eigen::VectorXd q0(NDOF);
    for (int i = 0; i < NDOF; ++i) {
        const double u = std::rand() / (double) RAND_MAX;
        q0[i] = REVOLUTE[i] ? -M_PI + 2.0 * M_PI * u : -0.5 + u;
    }
    const Eigen::Matrix4d T = fk(q0);
    std::printf("%s (seed %u):  joint-pose that made T:\\n   ", ROBOT, seed);
    for (int i = 0; i < NDOF; ++i)
        std::printf(" %s=%.4f", REDUNDANT_JOINT_NAMES[i], q0[i]);
    std::printf("\\n");

    const IKFamily fam = solve(T);
    std::printf("  %d optima, by %s\\n", (int) fam.optima.size(), fam.merit.c_str());
    for (const IKSolution &s : fam.optima) {
        //  The error is re-measured here, from the joint-pose returned.
        const double e = pose_error(fk(s.q), T, W_ROT).metric;
        std::printf("   ");
        for (int i = 0; i < NDOF; ++i)
            std::printf(" %s=%.4f", REDUNDANT_JOINT_NAMES[i], s.q[i]);
        std::printf("\\n      merit %.4g  fk_error %.1e  cond_Js %.3g\\n",
                    s.merit, e, s.cond_Js);
    }
    return 0;
}

#endif   // IKBT_MAIN
'''
