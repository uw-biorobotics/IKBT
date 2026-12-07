//
//  ikbt_types.h --  the types and constants every generated IKBT module uses
//
//  SOURCE, not a generated artifact.  Cpp_src/ is to CodeGen/Cpp/ what
//  LaTex_src/ is to LaTex/:  hand-written material that generated files
//  reach by a relative #include, so that a generated .cpp compiles with
//
//      g++ -std=c++17 -O2 <Robot>.cpp -o ik   (plus -lm)
//
//  and no -I.  It lives apart from CodeGen/Cpp/ so that wiping the artifacts
//  (CodeGen/cleanCodeGenOutput) cannot take the sources with it.
//
//  Each header here is ALSO independently compilable, which is the whole
//  reason they are files rather than python string literals: the numerics can
//  be unit-tested as C++ instead of only through a generated module.
//
//  THE TYPES ARE EIGEN'S.  An application that does anything with an IK answer
//  -- a norm, a comparison, an inverse, a product -- wants a real linear
//  algebra library, and hand-rolled types would mean re-writing one.  Eigen
//  is header-only, so it costs no link step, and a copy is VENDORED in
//  third_party/eigen3/ so a user installs nothing.  See VENDORED.md there.
//
//  C++17, not C++11:  a fixed-size Eigen type (Eigen::Matrix4d) inside a std::vector or
//  a struct needs over-aligned allocation, which C++17's operator new provides
//  and C++11 does not.  Under C++11 that is a crash waiting for the right
//  allocation;  under C++17 it simply works.
//
//  Copyright 2026 University of Washington
//
//  Developed by Blake Hannaford
//  BioRobotics Lab, University of Washington

#ifndef IKBT_TYPES_H
#define IKBT_TYPES_H

#if __cplusplus < 201703L
#error "IKBT's generated C++ needs C++17:  compile with -std=c++17"
#endif

#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

//  WHICH EIGEN.  One program must never hold two:  the module guards
//  (EIGEN_CORE_H, EIGEN_LU_MODULE_H, ...) are the same in every 3.x, so a
//  second copy included after a first is silently half-skipped, and the
//  program ends up with one version's Core under another's LU.  So the
//  APPLICATION's Eigen wins whenever there is one:
//
//    - IKBT_VENDORED_EIGEN       forces the copy shipped here
//    - IKBT_SYSTEM_EIGEN         forces <Eigen/Dense>
//    - EIGEN_WORLD_VERSION       Eigen is already included -- use that one
//    - __has_include(<Eigen/Dense>)   the build has an Eigen on its include
//                                path (ROS, or CMake's find_package(Eigen3))
//    - otherwise                 the vendored copy, by a path relative to
//                                THIS file, so a bare g++ needs no -I
//
//  A distribution's Eigen lives in /usr/include/eigen3/, which is not on the
//  default search path, so a bare `g++ -std=c++17 Robot.cpp` still gets the
//  vendored copy:  having Eigen installed is not the same as using it.
#if defined(IKBT_VENDORED_EIGEN)
#include "third_party/eigen3/Eigen/Dense"
#elif defined(IKBT_SYSTEM_EIGEN) || defined(EIGEN_WORLD_VERSION) \
      || __has_include(<Eigen/Dense>)
#include <Eigen/Dense>
#else
#include "third_party/eigen3/Eigen/Dense"
#endif

#if !EIGEN_VERSION_AT_LEAST(3, 3, 0)
#error "IKBT's generated C++ needs Eigen 3.3 or newer"
#endif

//  M_PI and friends are POSIX, not ISO C++, so -std=c++17 (as opposed to
//  -std=gnu++17) can leave them undefined.  sympy's C++ printer emits them for
//  pi, pi/2 and pi/4, so define what it can emit.
#ifndef M_PI
#define M_PI   3.14159265358979323846
#endif
#ifndef M_PI_2
#define M_PI_2 1.57079632679489661923
#endif
#ifndef M_PI_4
#define M_PI_4 0.78539816339744830962
#endif
#ifndef M_E
#define M_E    2.71828182845904523536
#endif

namespace ikbt {

//  NO TYPE ALIASES.  Every signature spells out the Eigen type, so a reader
//  sees at once that an answer is an Eigen object and needs no conversion:
//
//    Eigen::Matrix4d               an end-effector-pose.  T(row, col);
//                                  T(0, 3) is x, as in the numpy 4x4.
//                                  Column-major storage matters only to code
//                                  reading raw memory -- from_array() and
//                                  to_array() below do that properly.
//    Eigen::VectorXd               one joint-pose.  Dynamic size, so the
//                                  shared numerics work for any DOF.
//    std::vector<Eigen::VectorXd>  one joint-pose per solution branch, B of
//                                  them at every T;  a row with NaN is a
//                                  branch that does not exist there.
//    Eigen::MatrixXd               a Jacobian, 6 x NDOF.
//    Eigen::Matrix<double, 6, 1>   a pose residual [dp ; w_rot*theta*axis].

const double INF = std::numeric_limits<double>::infinity();


//  Interop with a plain row-major C array, for a caller holding a
//  double[4][4].  Element by element, so the storage order of Eigen::Matrix4d does not
//  matter.
inline Eigen::Matrix4d from_array(const double T[4][4])
{
    Eigen::Matrix4d M;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            M(i, j) = T[i][j];
    return M;
}


inline void to_array(const Eigen::Matrix4d &M, double T[4][4])
{
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            T[i][j] = M(i, j);
}


//  J_0 = blkdiag(R_06, R_06) . J_66 -- frame 6 into the base frame.
//
//  Here, not with the numerics, because every generated file's jacobian()
//  returns J_66 and every generated file includes this header:  so the
//  rotation is callable whichever solution path wrote the file.
inline Eigen::MatrixXd jacobian_base(const Eigen::Matrix4d &T, const Eigen::MatrixXd &J66)
{
    const Eigen::Matrix3d R = T.topLeftCorner<3, 3>();
    Eigen::MatrixXd J(6, J66.cols());
    J.topRows<3>() = R * J66.topRows<3>();
    J.bottomRows<3>() = R * J66.bottomRows<3>();
    return J;
}


//  One degenerate condition that is near, at one target
//  (IKdocs/degeneracy_fix_plan.md §3.2):  which variable's formula, which
//  form ("denominator", "atan2", "acos", "asin", "sqrt"), the condition
//  written out, and the watch value here.
struct Watch {
    std::string variable;
    std::string form;
    std::string condition;
    double value = std::numeric_limits<double>::quiet_NaN();
};


//  What every IK entry point returns, one per joint-solution-vector:  the
//  python dict of ikbtfunctions/solution_keys.py, key for member, the same
//  names, on all three solution paths.  A member a path does not fill holds
//  its unset value (NaN, -1, empty);  the table says which path fills which.
struct IKSolution {
    Eigen::VectorXd q;                       // JOINT_NAMES order;  NaN where undefined
    int branch = -1;                         // row of the closed form it came from, 0 .. B-1
    bool exists = true;                      // false:  no such branch at T, q all NaN
    std::vector<std::string> undefined;      // joints NaN because a formula is undefined
    std::string source = "symbolic";         // "symbolic", "repaired", "special", "onevar", "hybrid", "closest"
    std::vector<IKSolution> alternates;      // repaired mode:  more valid vectors from this branch
    double fk_error = std::numeric_limits<double>::quiet_NaN();   // sqrt(||dp||^2 + (W_ROT*theta)^2)
    double cond_J = std::numeric_limits<double>::quiet_NaN();     // cond(J), rotation rows scaled
    bool degenerate = false;                 // a watch value of this branch is below WATCH_TOL
    std::vector<Watch> watch;                // the degenerate conditions that are near
    std::vector<std::string> warnings;       // empty when clean;  else codes, each once:  warning_codes()
    double known_value = std::numeric_limits<double>::quiet_NaN();  // one-variable:  the assumed value
    int n_samples = -1;                      // one-variable:  the grid resolution it settled at
    Eigen::VectorXd q_seed;                  // hybrid:  where damped least squares started
    int iterations = -1;                     // hybrid:  damped-least-squares steps taken
};


//  THE ONLY STRINGS THAT GO IN IKSolution::warnings, and what each means:
//  ikbtfunctions/solution_keys.py WARNING_CODES, which TestSolver036 holds
//  this table to, row for row.  A code carries no numbers;  the members
//  behind it (cond_J, fk_error, watch, undefined, n_samples) do.
inline const std::vector<std::pair<std::string, std::string> > &warning_codes()
{
    static const std::vector<std::pair<std::string, std::string> > table = {
        {"degenerate",
         "a watch value of this branch is below WATCH_TOL:  the formula is "
         "at or near a degenerate condition, and watch says which"},
        {"undefined",
         "a formula is undefined at T (a division by zero, atan2(0, 0)):  "
         "the joints named in undefined are NaN"},
        {"fk_check_failed",
         "q is finite, but its forward kinematics misses T by more than "
         "ACCEPT_TOL:  a branch that never reaches T, or one a degenerate "
         "condition made wrong (repaired mode replaces it there)"},
        {"repaired_wrong",
         "q was found by repair:  the closed form's own vector for this "
         "branch failed the forward kinematics check"},
        {"repaired_undefined",
         "q was found by repair:  the closed form's own vector for this "
         "branch was undefined"},
        {"special_case",
         "q comes from a special case:  the arm solved again on the "
         "degenerate condition in watch, then polished on the arm (repaired "
         "mode;  in alternates, a further one;  one-variable:  a root the "
         "search had not found)"},
        {"repaired_alternate",
         "in alternates:  a further joint-solution-vector that repair found "
         "from a seed of this branch"},
        {"arm_singular",
         "cond_J is above SINGULAR_COND:  the arm is singular at q, which is"
         " one of a continuum of joint-solution-vectors"},
        {"completeness_unproven",
         "the search reached MAX_SAMPLES before two successive resolutions "
         "agreed:  every root returned reaches T, but one may be missing"},
        {"degenerate_target",
         "T is near a degenerate condition of the closed form that is the "
         "same at every value of the assumed variable (watch says which):  "
         "the search loses precision there and can miss postures, so the "
         "list may be incomplete;  when nothing was found, this is the one "
         "dict, with exists False"},
        {"no_seed",
         "no finite seed for this branch at T (hybrid:  the simplified arm's"
         " branch does not exist there;  closest:  the closed form is "
         "undefined even in complex arithmetic):  exists is False and q is "
         "all NaN"},
        {"bad_seed",
         "the seed could not be refined (it has the wrong number of joints, "
         "or refinement raised an error):  q is all NaN"},
        {"not_converged",
         "damped least squares stopped with fk_error above tol:  the true "
         "arm may not reach T from this seed, or at all"},
        {"dls_stopped_short",
         "damped least squares stopped at its iteration or damping limit "
         "before reaching a minimum:  fk_error is where it stopped"},
        {"duplicate",
         "the same joint-solution-vector as an earlier dictionary in the "
         "list"},
    };
    return table;
}

//  The guards inside a SPECIAL CASE (redundancy_design.md §4.7):  the same
//  functions, NaN at an exact fault, recording nothing.  A special case's
//  own degenerate conditions are left to the polish.  Chosen by the buffer
//  type, so the generator prints the same guarded text.  Here, not in
//  ikbt_checked.h, because both the symbolic and the one-variable path use it.
struct NoWatch {};

inline double den_w(double D, NoWatch &, int) { return D != 0.0 ? D : std::numeric_limits<double>::quiet_NaN(); }
inline double atan2_w(double y, double x, NoWatch &, int)
{
    return (y != 0.0 || x != 0.0) ? std::atan2(y, x) : std::numeric_limits<double>::quiet_NaN();
}
inline double acos_w(double a, NoWatch &, int) { return (-1.0 <= a && a <= 1.0) ? std::acos(a) : std::numeric_limits<double>::quiet_NaN(); }
inline double asin_w(double a, NoWatch &, int) { return (-1.0 <= a && a <= 1.0) ? std::asin(a) : std::numeric_limits<double>::quiet_NaN(); }
inline double sqrt_w(double u, NoWatch &, int) { return u >= 0.0 ? std::sqrt(u) : std::numeric_limits<double>::quiet_NaN(); }


using SpecialRowsFn = std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &)>;

//  One special case:  the arm solved again on a clean degenerate condition
//  (redundancy_design.md §4.7).  Repaired mode -- symbolic and one-variable
//  -- uses its rows where a watch value in watch_ks is below the watch
//  tolerance.
struct SpecialCase {
    std::vector<int> watch_ks;               // the watch values whose conditions it solves
    SpecialRowsFn rows;                      // its rows, JOINT_NAMES order, NaN in place
};


//  The meaning of one warning code;  empty if it is not one.
inline std::string warning_meaning(const std::string &code)
{
    for (const auto &c : warning_codes())
        if (c.first == code)
            return c.second;
    return std::string();
}

//  Add a warning code to s, once:  the one way a code gets into a solution.
inline void add_warning(IKSolution &s, const std::string &code)
{
    for (const std::string &w : s.warnings)
        if (w == code)
            return;
    s.warnings.push_back(code);
}

}   // namespace ikbt

#endif   // IKBT_TYPES_H
