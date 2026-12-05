//
//  ikbt_checked.h --  the CHECKED and REPAIRED IK modes, for any symbolic
//                     solve  (IKdocs/degeneracy_fix_plan.md §3)
//
//      checked_solve(arm, T)         checked mode:  the closed form's own B
//                                    branches, each an IKSolution saying how
//                                    far to trust it
//      checked_solve(arm, T, true)   repaired mode:  at a degenerate target,
//                                    wrong or undefined branches replaced by
//                                    perturb-and-polish on the true arm
//
//  The C++ twin of SOLVE_CORE in ikbtfunctions/output_checked_python.py,
//  function for function.  Everything robot-specific -- the guarded closed
//  form, the watch table, fk(), jacobian(), cond() -- comes in through a
//  CheckedArm that the generated <Robot>.cpp fills;  this file is the same
//  for every robot.
//
//  THE GUARDS are here too.  The generated guarded closed form calls them in
//  place of x / D, atan2, acos, asin and sqrt.  Each computes its function and
//  records in w.v[k] how far its argument is from the degenerate condition,
//  relative to the scale fixed at codegen.  An exact zero gives NaN (the
//  formula is undefined there) where ikin() gives atan2(0, 0) = 0 or inf.
//
//  Random numbers:  std::mt19937 seeded 0 on every call, so a call is
//  deterministic, as in python.  The two languages draw different numbers, so
//  repaired mode agrees with python in what it finds, not bit for bit;
//  checked mode agrees value for value.
//
//  SOURCE, not generated -- see Cpp_src/ikbt_types.h.
//
//  Copyright 2026 University of Washington
//
//  Developed by Blake Hannaford
//  BioRobotics Lab, University of Washington

#ifndef IKBT_CHECKED_H
#define IKBT_CHECKED_H

#include <algorithm>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "ikbt_types.h"
#include "ikbt_pose_error.h"
#include "ikbt_dls.h"

namespace ikbt {

const double NaN = std::numeric_limits<double>::quiet_NaN();


/////////////////////////////////////////////////////////////
//
//   The guards
//
/////////////////////////////////////////////////////////////

//  The watch values of one call of the guarded closed form.
struct WatchBuf {
    std::vector<double> v;
    const std::vector<double> &scale;
    explicit WatchBuf(const std::vector<double> &s) : v(s.size(), NaN), scale(s) {}
};

//  D itself, as a denominator:  x / den_w(D) is the same division ikin()
//  does, so the two modes agree to the last bit.
inline double den_w(double D, WatchBuf &w, int k)
{
    w.v[k] = std::fabs(D) / w.scale[k];
    return D != 0.0 ? D : NaN;
}

inline double atan2_w(double y, double x, WatchBuf &w, int k)
{
    w.v[k] = std::hypot(y, x) / w.scale[k];
    return (y != 0.0 || x != 0.0) ? std::atan2(y, x) : NaN;
}

//  1 - a^2 negative:  out of range, no such branch.
inline double acos_w(double a, WatchBuf &w, int k)
{
    w.v[k] = 1.0 - a * a;
    return (-1.0 <= a && a <= 1.0) ? std::acos(a) : NaN;
}

inline double asin_w(double a, WatchBuf &w, int k)
{
    w.v[k] = 1.0 - a * a;
    return (-1.0 <= a && a <= 1.0) ? std::asin(a) : NaN;
}

//  u negative:  no such branch.
inline double sqrt_w(double u, WatchBuf &w, int k)
{
    w.v[k] = u / w.scale[k];
    return u >= 0.0 ? std::sqrt(u) : NaN;
}


/////////////////////////////////////////////////////////////
//
//   What a generated <Robot>.cpp hands in
//
/////////////////////////////////////////////////////////////

//  One watch value:  which variable, which form, the condition, its scale.
struct WatchInfo {
    std::string variable;
    std::string form;
    std::string condition;
    double scale;
};

using RowsFn = std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &, WatchBuf &)>;
using CondFn = std::function<double(const Eigen::VectorXd &)>;

struct CheckedArm {
    std::vector<std::string> joint_names;
    int B;                                   // branches:  every call returns B
    std::vector<bool> revolute;
    double length;                           // the arm's length scale L
    double w_rot;                            // one L per radian
    double accept_tol;                       // fk_error below this is right
    double watch_tol;                        // a watch value below this is degenerate
    double singular_cond;                    // cond_J above this:  the arm is singular
    double perturb;                          // how far repair moves a target or a joint-pose
    double polish_tol;
    int polish_iter;
    int multistart;
    int multistart_iter;
    std::vector<WatchInfo> watches;
    std::vector<double> scale;               // watches[k].scale, as WatchBuf wants it
    std::vector<std::vector<int>> slot_watches;   // which watch values each branch uses
    RowsFn rows;                             // the guarded closed form
    FkFn fk;
    JacFn jac;
    CondFn cond;
};


/////////////////////////////////////////////////////////////
//
//   Checked mode
//
/////////////////////////////////////////////////////////////

namespace checked_detail {

inline bool finite(const Eigen::VectorXd &q) { return q.size() > 0 && q.allFinite(); }

//  Revolute differences into [-pi, pi);  prismatic ones as they are.
inline Eigen::VectorXd wrap(const CheckedArm &A, const Eigen::VectorXd &d)
{
    Eigen::VectorXd out = d;
    for (int i = 0; i < d.size(); ++i)
        if (A.revolute[i])
            out(i) = d(i) - 2.0 * M_PI * std::floor((d(i) + M_PI) / (2.0 * M_PI));
    return out;
}

inline double wrapped_max(const CheckedArm &A, const Eigen::VectorXd &a, const Eigen::VectorXd &b)
{
    return wrap(A, a - b).cwiseAbs().maxCoeff();
}

inline bool same(const CheckedArm &A, const Eigen::VectorXd &a, const Eigen::VectorXd &b,
                 double tol = 1e-6)
{
    return wrapped_max(A, a, b) < tol;
}

inline double fk_error(const CheckedArm &A, const Eigen::VectorXd &q, const Eigen::Matrix4d &T)
{
    if (!finite(q))
        return NaN;
    const Eigen::Matrix4d Tq = A.fk(q);
    if (!Tq.allFinite())
        return NaN;
    return pose_error(Tq, T, A.w_rot).metric;
}

inline bool ok(const CheckedArm &A, const Eigen::VectorXd &q, const Eigen::Matrix4d &T)
{
    const double e = fk_error(A, q, T);
    return e == e && e < A.accept_tol;
}

inline double cond(const CheckedArm &A, const Eigen::VectorXd &q)
{
    return finite(q) ? A.cond(q) : NaN;
}

inline std::string fmt(const char *f, double x)
{
    char buf[64];
    std::snprintf(buf, sizeof buf, f, x);
    return buf;
}

//  The plain-language warnings of one IKSolution, from its other members.
inline void annotate(const CheckedArm &A, IKSolution &s,
                     const std::vector<std::string> &repair_note = {})
{
    std::vector<std::string> warn = repair_note;
    for (const Watch &x : s.watch) {
        const std::string c = x.condition.size() <= 100 ? x.condition
                                                         : x.condition.substr(0, 97) + "...";
        warn.push_back(x.variable + ": " + x.form + " near its degenerate condition, "
                       "watch value " + fmt("%.1e", x.value) + " (" + c + ")");
    }
    if (!s.undefined.empty()) {
        std::string u = "undefined at this end-effector-pose: ";
        for (size_t i = 0; i < s.undefined.size(); ++i)
            u += (i ? ", " : "") + s.undefined[i];
        warn.push_back(u);
    }
    if (s.exists && s.undefined.empty() && !(s.fk_error < A.accept_tol))
        warn.push_back("FK check failed: fk_error " + fmt("%.1e", s.fk_error));
    if (s.cond_J > A.singular_cond)
        warn.push_back("arm singular: cond_J " + fmt("%.0e", s.cond_J)
                       + ", q is one of a continuum of joint-solution-vectors");
    s.warnings = warn;
}

//  One branch of the guarded closed form, as an IKSolution.
inline IKSolution slot(const CheckedArm &A, const Eigen::Matrix4d &T, int b,
                       const Eigen::VectorXd &q_in, const WatchBuf &w)
{
    IKSolution s;
    s.branch = b;
    s.q = q_in;
    for (int k : A.slot_watches[b]) {
        const std::string &form = A.watches[k].form;
        if ((form == "acos" || form == "asin" || form == "sqrt") && w.v[k] < 0.0)
            s.exists = false;
    }
    if (!s.exists)
        s.q = Eigen::VectorXd::Constant(A.joint_names.size(), NaN);
    for (int k : A.slot_watches[b]) {
        const double v = w.v[k];
        if (v == v && std::fabs(v) < A.watch_tol)
            s.watch.push_back({A.watches[k].variable, A.watches[k].form,
                               A.watches[k].condition, v});
    }
    if (s.exists)
        for (int i = 0; i < s.q.size(); ++i)
            if (!std::isfinite(s.q(i)))
                s.undefined.push_back(A.joint_names[i]);
    s.fk_error = fk_error(A, s.q, T);
    s.cond_J = cond(A, s.q);
    s.degenerate = !s.watch.empty();
    annotate(A, s);
    return s;
}


/////////////////////////////////////////////////////////////
//
//   Repaired mode:  perturb-and-polish (degeneracy_fix_plan.md §2.2)
//
/////////////////////////////////////////////////////////////

struct Found {
    Eigen::VectorXd q;
    int branch;
    int iterations;
};

struct Seed {
    Eigen::VectorXd q;
    int branch;
};

inline Eigen::Vector3d unit_normal3(std::mt19937 &rng)
{
    std::normal_distribution<double> n(0.0, 1.0);
    Eigen::Vector3d a(n(rng), n(rng), n(rng));
    return a / a.norm();
}

inline Eigen::Matrix4d perturb_T(const Eigen::Matrix4d &T, std::mt19937 &rng, double eps)
{
    const Eigen::Vector3d a = unit_normal3(rng);
    Eigen::Matrix3d K;
    K << 0, -a(2), a(1), a(2), 0, -a(0), -a(1), a(0), 0;
    const Eigen::Matrix3d Rp = Eigen::Matrix3d::Identity() + std::sin(eps) * K
                               + (1 - std::cos(eps)) * K * K;
    Eigen::Matrix4d Tp = T;
    Tp.topLeftCorner<3, 3>() = Rp * T.topLeftCorner<3, 3>();
    Tp.block<3, 1>(0, 3) += eps * unit_normal3(rng);
    return Tp;
}

inline std::vector<Eigen::VectorXd> rows_at(const CheckedArm &A, const Eigen::Matrix4d &T)
{
    WatchBuf w(A.scale);
    return A.rows(T, w);
}

inline Eigen::VectorXd random_q(const CheckedArm &A, std::mt19937 &rng)
{
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    Eigen::VectorXd q(A.joint_names.size());
    for (int i = 0; i < q.size(); ++i)
        q(i) = u(rng) * (A.revolute[i] ? M_PI : A.length);
    return q;
}

//  Every valid joint-solution-vector the seeds polish to, each with the
//  branch that seeded it.
inline std::vector<Found> repair(const CheckedArm &A, const Eigen::Matrix4d &T,
                                 const std::vector<IKSolution> &slots)
{
    std::mt19937 rng(0);
    std::vector<Found> found;

    auto known = [&](const Eigen::VectorXd &q, double tol) {
        for (const Found &f : found)
            if (same(A, q, f.q, tol))
                return true;
        return false;
    };
    auto polish = [&](const std::vector<Seed> &seeds, int iters) {
        int added = 0;
        for (const Seed &s : seeds) {
            if (!finite(s.q))
                continue;
            //  A seed next to a vector already found polishes onto it.
            if (known(s.q, 1e-4))
                continue;
            const SolveResult r = solve_numeric(A.fk, A.jac, s.q, T, A.w_rot,
                                                A.polish_tol, iters);
            if (ok(A, r.q, T) && !known(r.q, 1e-6)) {
                found.push_back({r.q, s.branch, r.iterations});
                ++added;
            }
        }
        return added;
    };

    //  1. every finite vector at T, wrong ones included;  2. the closed form
    //  at three targets moved PERTURB off T, where the condition no longer
    //  holds.
    std::vector<Seed> seeds;
    for (const IKSolution &s : slots)
        seeds.push_back({s.q, s.branch});
    for (int k = 0; k < 3; ++k) {
        const std::vector<Eigen::VectorXd> rr = rows_at(A, perturb_T(T, rng, A.perturb));
        for (int b = 0; b < (int) rr.size(); ++b)
            seeds.push_back({rr[b], b});
    }
    polish(seeds, A.polish_iter);

    //  The fallback:  a DLS multistart on the true arm, when the call at T
    //  was in trouble.  A find is credited to the branch of the nearest seed.
    bool trouble = false;
    int n_ok = 0;
    for (const IKSolution &s : slots) {
        const bool good = ok(A, s.q, T);
        trouble = trouble || (s.exists && !good);
        n_ok += good;
    }
    trouble = trouble || n_ok < A.B;
    if (trouble || found.empty()) {
        for (int k = 0; k < A.multistart; ++k) {
            const SolveResult r = solve_numeric(A.fk, A.jac, random_q(A, rng), T, A.w_rot,
                                                A.polish_tol, A.multistart_iter);
            if (ok(A, r.q, T) && !known(r.q, 1e-6)) {
                double best = INF;
                int bb = 0;
                for (const Seed &s : seeds) {
                    const double d = finite(s.q) ? wrapped_max(A, r.q, s.q) : INF;
                    if (d < best) {
                        best = d;
                        bb = s.branch;
                    }
                }
                found.push_back({r.q, bb, r.iterations});
            }
        }
    }

    //  3. around every regular vector found, at T' = FK(q + PERTURB r),
    //  reachable by construction:  where two branches meet at T, a moved
    //  TARGET can land where one does not exist;  a moved JOINT-POSE cannot.
    std::normal_distribution<double> n(0.0, 1.0);
    size_t done = 0;
    for (int pass = 0; pass < 3; ++pass) {
        std::vector<Seed> more;
        const size_t upto = found.size();
        for (size_t i = done; i < upto; ++i) {
            if (!(cond(A, found[i].q) < A.singular_cond))
                continue;
            Eigen::VectorXd dq(found[i].q.size());
            for (int j = 0; j < dq.size(); ++j)
                dq(j) = n(rng);
            const std::vector<Eigen::VectorXd> rr = rows_at(A, A.fk(found[i].q + A.perturb * dq));
            for (int b = 0; b < (int) rr.size(); ++b)
                more.push_back({rr[b], b});
        }
        done = upto;
        if (more.empty() || !polish(more, A.polish_iter))
            break;
    }
    return found;
}

//  Each polished vector into the slot of the branch that seeded it:  the
//  best replaces a slot whose own vector is wrong or undefined, the rest go
//  into that slot's alternates.
inline void place(const CheckedArm &A, const Eigen::Matrix4d &T,
                  std::vector<IKSolution> &slots, const std::vector<Found> &found)
{
    for (IKSolution &s : slots) {
        std::vector<Found> mine;
        for (const Found &f : found)
            if (f.branch == s.branch)
                mine.push_back(f);
        const bool keep = ok(A, s.q, T);
        if (!keep && !mine.empty()) {
            const Eigen::VectorXd ref = s.q;
            const bool was_finite = finite(ref);
            if (was_finite)
                std::stable_sort(mine.begin(), mine.end(), [&](const Found &a, const Found &b) {
                    return wrapped_max(A, a.q, ref) < wrapped_max(A, b.q, ref);
                });
            const Found f = mine.front();
            mine.erase(mine.begin());
            s.q = f.q;
            s.exists = true;
            s.undefined.clear();
            s.source = "repaired";
            s.fk_error = fk_error(A, f.q, T);
            s.cond_J = cond(A, f.q);
            annotate(A, s, {"repaired from branch " + std::to_string(s.branch)
                            + ", whose closed-form vector was "
                            + (was_finite ? "wrong" : "undefined") + " here (DLS, "
                            + std::to_string(f.iterations) + " iterations)"});
        }
        for (const Found &f : mine) {
            if (keep && same(A, f.q, s.q))
                continue;
            IKSolution a;
            a.q = f.q;
            a.branch = s.branch;
            a.source = "repaired";
            a.fk_error = fk_error(A, f.q, T);
            a.cond_J = cond(A, f.q);
            annotate(A, a, {"seeded from branch " + std::to_string(s.branch) + " (DLS, "
                            + std::to_string(f.iterations) + " iterations)"});
            s.alternates.push_back(a);
        }
    }
}

}   // namespace checked_detail


//  Target T -> B IKSolutions, one per branch of the closed form, in branch
//  order.
//
//    repair = false   CHECKED mode.  Slot b holds the closed form's own
//                     vector b, NaN only where a guard found it undefined or
//                     its branch does not exist, with how far to trust it.
//    repair = true    REPAIRED mode.  At a degenerate target (a watch value
//                     below watch_tol), or where no branch is right, a wrong
//                     or undefined slot is replaced by a polished vector that
//                     passes the FK check.  A branch that is wrong away from
//                     any degenerate condition (a spurious branch of the
//                     closed form) is left alone, with its warning.
inline std::vector<IKSolution> checked_solve(const CheckedArm &A, const Eigen::Matrix4d &T,
                                             bool repair = false)
{
    using namespace checked_detail;
    WatchBuf w(A.scale);
    const std::vector<Eigen::VectorXd> rr = A.rows(T, w);
    std::vector<IKSolution> slots;
    for (int b = 0; b < (int) rr.size(); ++b)
        slots.push_back(slot(A, T, b, rr[b], w));
    if (repair) {
        bool degenerate = false, any_ok = false;
        for (const IKSolution &s : slots) {
            degenerate = degenerate || s.degenerate;
            any_ok = any_ok || ok(A, s.q, T);
        }
        if (degenerate || !any_ok)
            place(A, T, slots, checked_detail::repair(A, T, slots));
    }
    return slots;
}

}   // namespace ikbt

#endif   // IKBT_CHECKED_H
