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
//      checked_closest(arm, T)       the nearest end-effector-pose the arm
//                                    reaches, for a T it cannot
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
#include <complex>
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


//  The guards inside a SPECIAL CASE (redundancy_design.md §4.7):  the same
//  functions, NaN at an exact fault, recording nothing.  A special case's
//  own degenerate conditions are left to the polish.  Chosen by the buffer
//  type, so the generator prints the same guarded text.
struct NoWatch {};

inline double den_w(double D, NoWatch &, int) { return D != 0.0 ? D : NaN; }
inline double atan2_w(double y, double x, NoWatch &, int)
{
    return (y != 0.0 || x != 0.0) ? std::atan2(y, x) : NaN;
}
inline double acos_w(double a, NoWatch &, int) { return (-1.0 <= a && a <= 1.0) ? std::acos(a) : NaN; }
inline double asin_w(double a, NoWatch &, int) { return (-1.0 <= a && a <= 1.0) ? std::asin(a) : NaN; }
inline double sqrt_w(double u, NoWatch &, int) { return u >= 0.0 ? std::sqrt(u) : NaN; }


//  The guards continued to COMPLEX arguments, for ikin_complex(), the
//  closed form closest() seeds from:  no watch value, and no NaN for an
//  argument out of the real domain -- an arccosine past +-1 has a real part,
//  and that is the seed.  A zero divisor is still NaN.
using Cplx = std::complex<double>;

//  atan2 continued to complex arguments:  -i log((x + iy) / sqrt(x^2 + y^2)),
//  which IS atan2(y, x) for real ones.
inline Cplx catan2(Cplx y, Cplx x)
{
    if (y.imag() == 0.0 && x.imag() == 0.0)
        return (y.real() != 0.0 || x.real() != 0.0) ? Cplx(std::atan2(y.real(), x.real()), 0.0)
                                                     : Cplx(NaN, 0.0);
    const Cplx r = std::sqrt(x * x + y * y);
    if (r == 0.0)
        return Cplx(NaN, 0.0);
    return Cplx(0.0, -1.0) * std::log((x + Cplx(0.0, 1.0) * y) / r);
}

inline Cplx den_c(Cplx D, WatchBuf &, int) { return D != 0.0 ? D : Cplx(NaN, 0.0); }
inline Cplx atan2_c(Cplx y, Cplx x, WatchBuf &, int) { return catan2(y, x); }
inline Cplx acos_c(Cplx a, WatchBuf &, int) { return std::acos(a); }
inline Cplx asin_c(Cplx a, WatchBuf &, int) { return std::asin(a); }
inline Cplx sqrt_c(Cplx u, WatchBuf &, int) { return std::sqrt(u); }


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
using SpecialRowsFn = std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &)>;

//  One special case:  the arm solved again on a clean degenerate condition
//  (redundancy_design.md §4.7).  Repaired mode seeds from its rows where a
//  watch value in watch_ks is below watch_tol.
struct SpecialCase {
    std::vector<int> watch_ks;               // the watch values whose conditions it solves
    SpecialRowsFn rows;                      // its rows, JOINT_NAMES order, NaN in place
};
using CondFn = std::function<double(const Eigen::VectorXd &)>;

struct CheckedArm {
    std::vector<std::string> joint_names;
    int B;                                   // branches:  every call returns B
    std::vector<bool> revolute;
    double length;                           // L_reach:  half the arm stretched out
    double w_rot;                            // one L_reach per radian
    double accept_tol;                       // fk_error below this is right
    double watch_tol;                        // a watch value below this is degenerate
    double singular_cond;                    // cond_J above this:  the arm is singular
    double perturb;                          // how far repair moves a target or a joint-pose
    double polish_tol;
    int polish_iter;
    int multistart;
    int multistart_iter;
    int closest_iter;                        // DLS budget of a closest() seed
    std::vector<WatchInfo> watches;
    std::vector<double> scale;               // watches[k].scale, as WatchBuf wants it
    std::vector<std::vector<int>> slot_watches;   // which watch values each branch uses
    RowsFn rows;                             // the guarded closed form
    RowsFn rows_re;                          // real parts of it in complex arithmetic
    std::vector<SpecialCase> specials;       // repaired mode's first seeds;  may be empty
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

//  The warning codes of one IKSolution, from its other members;  repair is
//  the code saying how repair found q, if it did.
inline void annotate(const CheckedArm &A, IKSolution &s, const char *repair = nullptr)
{
    s.warnings.clear();
    if (repair)
        add_warning(s, repair);
    if (!s.watch.empty())
        add_warning(s, "degenerate");
    if (!s.undefined.empty())
        add_warning(s, "undefined");
    if (s.exists && s.undefined.empty() && !(s.fk_error < A.accept_tol))
        add_warning(s, "fk_check_failed");
    if (s.cond_J > A.singular_cond)
        add_warning(s, "arm_singular");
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
    bool special;                            // from a special case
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

//  Seeds from every special case whose conditions T is on or near (a watch
//  value in its list below watch_tol).  A SPECIAL ROW FILLS A SLOT ITS
//  CONDITION BROKE:  one whose watch value for that condition is below
//  watch_tol and whose own vector fails the FK check.  Rows and broken
//  slots are paired one to one, nearest first, by the slot's rows at the
//  moved targets and its own vector;  a row left over goes to the nearest
//  broken slot, as an alternate.  The twin of _special_seeds() in
//  IK_checked<R>.py.
inline std::vector<Seed> special_seeds(const CheckedArm &A, const Eigen::Matrix4d &T,
                                       const std::vector<IKSolution> &slots,
                                       const WatchBuf &w, const std::vector<Seed> &moved)
{
    std::vector<Seed> seeds;
    for (const SpecialCase &sc : A.specials) {
        std::vector<int> near;
        for (int k : sc.watch_ks)
            if (w.v[k] == w.v[k] && std::fabs(w.v[k]) < A.watch_tol)
                near.push_back(k);
        if (near.empty())
            continue;
        std::vector<int> broken;
        for (const IKSolution &s : slots) {
            bool hit = false;
            for (int k : A.slot_watches[s.branch])
                for (int j : near)
                    hit = hit || k == j;
            if (hit && !ok(A, s.q, T))
                broken.push_back(s.branch);
        }
        if (broken.empty())
            continue;
        std::vector<Eigen::VectorXd> rows;
        for (const Eigen::VectorXd &q : sc.rows(T))
            if (finite(q))
                rows.push_back(q);
        auto dist = [&](const Eigen::VectorXd &q, int b) {
            double d = INF;
            for (const Seed &m : moved)
                if (m.branch == b && finite(m.q))
                    d = std::min(d, wrapped_max(A, q, m.q));
            for (const IKSolution &s : slots)
                if (s.branch == b && finite(s.q))
                    d = std::min(d, wrapped_max(A, q, s.q));
            return d;
        };
        struct Pair { double d; int i, b; };
        std::vector<Pair> pairs;
        for (int i = 0; i < (int) rows.size(); ++i)
            for (int b : broken)
                pairs.push_back({dist(rows[i], b), i, b});
        std::stable_sort(pairs.begin(), pairs.end(), [](const Pair &x, const Pair &y) {
            if (x.d != y.d) return x.d < y.d;
            if (x.i != y.i) return x.i < y.i;
            return x.b < y.b;
        });
        std::vector<bool> used_r(rows.size(), false);
        std::vector<int> used_b;
        for (const Pair &pr : pairs) {
            if (used_r[pr.i] || std::find(used_b.begin(), used_b.end(), pr.b) != used_b.end())
                continue;
            seeds.push_back({rows[pr.i], pr.b});
            used_r[pr.i] = true;
            used_b.push_back(pr.b);
        }
        for (int i = 0; i < (int) rows.size(); ++i) {
            if (used_r[i])
                continue;
            int bb = broken[0];
            double best = INF;
            for (int b : broken) {
                const double d = dist(rows[i], b);
                if (d < best) {
                    best = d;
                    bb = b;
                }
            }
            seeds.push_back({rows[i], bb});
        }
    }
    return seeds;
}

//  Every valid joint-solution-vector the seeds polish to, each with the
//  branch that seeded it and whether it came from a special case.  The
//  special cases' rows go first.
inline std::vector<Found> repair(const CheckedArm &A, const Eigen::Matrix4d &T,
                                 const std::vector<IKSolution> &slots, const WatchBuf &w)
{
    std::mt19937 rng(0);
    std::vector<Found> found;

    auto known = [&](const Eigen::VectorXd &q, double tol) {
        for (const Found &f : found)
            if (same(A, q, f.q, tol))
                return true;
        return false;
    };
    auto polish = [&](const std::vector<Seed> &seeds, int iters, bool special) {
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
                found.push_back({r.q, s.branch, r.iterations, special});
                ++added;
            }
        }
        return added;
    };

    //  The closed form at three targets moved PERTURB off T, where the
    //  condition no longer holds:  seeds, and what says which branch a
    //  special case's row is.
    std::vector<Seed> moved;
    for (int k = 0; k < 3; ++k) {
        const std::vector<Eigen::VectorXd> rr = rows_at(A, perturb_T(T, rng, A.perturb));
        for (int b = 0; b < (int) rr.size(); ++b)
            moved.push_back({rr[b], b});
    }

    //  0. the special cases, exact on their conditions
    polish(special_seeds(A, T, slots, w, moved), A.polish_iter, true);

    //  1. every finite vector at T, wrong ones included;  2. the moved rows.
    std::vector<Seed> seeds;
    for (const IKSolution &s : slots)
        seeds.push_back({s.q, s.branch});
    seeds.insert(seeds.end(), moved.begin(), moved.end());
    polish(seeds, A.polish_iter, false);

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
                found.push_back({r.q, bb, r.iterations, false});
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
        if (more.empty() || !polish(more, A.polish_iter, false))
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
            s.source = f.special ? "special" : "repaired";
            s.fk_error = fk_error(A, f.q, T);
            s.cond_J = cond(A, f.q);
            annotate(A, s, f.special ? "special_case"
                           : was_finite ? "repaired_wrong" : "repaired_undefined");
        }
        for (const Found &f : mine) {
            if (keep && same(A, f.q, s.q))
                continue;
            IKSolution a;
            a.q = f.q;
            a.branch = s.branch;
            a.source = f.special ? "special" : "repaired";
            a.fk_error = fk_error(A, f.q, T);
            a.cond_J = cond(A, f.q);
            annotate(A, a, f.special ? "special_case" : "repaired_alternate");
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
//                     passes the FK check, seeded first from a special case
//                     where T is on or near its condition (source "special").
//                     A branch that is wrong away from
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
            place(A, T, slots, checked_detail::repair(A, T, slots, w));
    }
    return slots;
}

/////////////////////////////////////////////////////////////
//
//   The closest end-effector-pose the arm reaches
//
//   The twin of CLOSEST_CORE in ikbtfunctions/output_checked_python.py.
//   For a target T the arm cannot reach -- off its subspace (fewer than six
//   joints), or out of reach -- the joint-solution-vectors whose FK comes
//   nearest T:  damped least squares from the real part of each branch of
//   the closed form (ikin_complex), a local minimum each, then q_current
//   and a multistart.  Where T is reachable, the closed form's own vectors
//   at distance 0.
//
/////////////////////////////////////////////////////////////

namespace checked_detail {

inline IKSolution closest_solution(const CheckedArm &A, const Eigen::Matrix4d &T, int b,
                                   const Eigen::VectorXd &q_seed, const SolveResult &r)
{
    IKSolution s;
    s.q = wrap(A, r.q);                  // revolute joints into [-pi, pi)
    s.branch = b;
    s.source = "closest";
    s.fk_error = fk_error(A, r.q, T);
    s.cond_J = cond(A, r.q);
    s.q_seed = q_seed;
    s.iterations = r.iterations;
    const std::string why = r.reason;
    if (why != "converged" && why != "stationary")
        add_warning(s, "dls_stopped_short");
    if (s.cond_J > A.singular_cond)
        add_warning(s, "arm_singular");
    return s;
}

}   // namespace checked_detail


//  Target T -> the joint-solution-vectors whose FK comes nearest T;
//  fk_error is the distance that remains, 0 (below accept_tol) where T is
//  reachable.  The first B, in branch order, are damped least squares from
//  the real part of each branch;  two branches can lead to one minimum, and
//  the second says so.  Then, nearest first, a minimum from q_current (if
//  not empty) that no branch found, and any from `multistart` random
//  joint-poses (-1:  the arm's default) nearer than everything before it.
inline std::vector<IKSolution> checked_closest(const CheckedArm &A, const Eigen::Matrix4d &T,
                                               const Eigen::VectorXd &q_current = Eigen::VectorXd(),
                                               int multistart = -1)
{
    using namespace checked_detail;
    const int n = (int) A.joint_names.size();
    WatchBuf w(A.scale);
    const std::vector<Eigen::VectorXd> seeds = A.rows_re(T, w);
    std::vector<IKSolution> out;
    for (int b = 0; b < (int) seeds.size(); ++b) {
        if (!finite(seeds[b])) {
            IKSolution s;
            s.q = Eigen::VectorXd::Constant(n, NaN);
            s.branch = b;
            s.exists = false;
            s.source = "closest";
            s.q_seed = seeds[b];
            s.iterations = 0;
            add_warning(s, "no_seed");
            out.push_back(s);
            continue;
        }
        const SolveResult r = solve_numeric(A.fk, A.jac, seeds[b], T, A.w_rot,
                                            A.polish_tol, A.closest_iter);
        IKSolution s = closest_solution(A, T, b, seeds[b], r);
        for (const IKSolution &o : out)
            if (o.exists && same(A, o.q, s.q)) {
                add_warning(s, "duplicate");
                break;
            }
        out.push_back(s);
    }

    double best = INF;
    for (const IKSolution &s : out)
        if (s.fk_error == s.fk_error)
            best = std::min(best, s.fk_error);
    std::mt19937 rng(0);
    const int ms = multistart < 0 ? A.multistart : multistart;
    std::vector<IKSolution> extra;
    for (int i = (q_current.size() ? -1 : 0); i < ms; ++i) {
        const bool mine = (i < 0);
        const Eigen::VectorXd q0 = mine ? q_current : random_q(A, rng);
        SolveResult r = solve_numeric(A.fk, A.jac, q0, T, A.w_rot, A.polish_tol,
                                      mine ? A.closest_iter : A.multistart_iter);
        if (!mine && !(r.metric < best - A.accept_tol))
            continue;
        const std::string why = r.reason;
        if (why != "converged" && why != "stationary") {
            const int it = r.iterations;
            r = solve_numeric(A.fk, A.jac, r.q, T, A.w_rot, A.polish_tol, A.closest_iter);
            r.iterations += it;
        }
        const double e = fk_error(A, r.q, T);
        bool dup = !(e == e);
        for (const IKSolution &s : out)
            dup = dup || (s.exists && same(A, r.q, s.q));
        for (const IKSolution &s : extra)
            dup = dup || (s.exists && same(A, r.q, s.q));
        if (dup || (!mine && !(e < best - A.accept_tol)))
            continue;
        extra.push_back(closest_solution(A, T, -1, q0, r));
        best = std::min(best, e);
    }
    std::stable_sort(extra.begin(), extra.end(),
                     [](const IKSolution &a, const IKSolution &b) { return a.fk_error < b.fk_error; });
    out.insert(out.end(), extra.begin(), extra.end());
    return out;
}

}   // namespace ikbt

#endif   // IKBT_CHECKED_H
