//
//  ikbt_redundant.h --  the search over a redundant arm's free joints
//
//  The C++ twin of output_redundant_python.REDUNDANT_CORE, step for step, so
//  that the two languages return the same optima at the same target.
//
//  WHAT IT IS FOR.  A redundant arm (n joints, Jacobian rank m < n) reaches
//  each end-effector-pose with infinitely many joint-poses.  IKBT declares
//  kr = n - m joints FREE and solves every other joint in closed form in
//  terms of them:  ikin_given(T, psi) in the robot's generated file, one row
//  per branch.  Every value of the free joints psi where a branch exists is
//  an exact answer, so the question is which values to return.  This search
//  returns the BEST ones by a merit (manipulability, times a joint-limit
//  merit when limits are given), one per distinct optimum:
//
//    1. sample psi on a grid (one free joint:  256 values;  two:  64 x 64),
//       evaluating every branch of the closed form at each sample;
//    2. keep the samples where a branch exists and reproduces T, and split
//       them into connected PIECES per branch (a revolute free joint wraps
//       around at +-pi);
//    3. from the best sample of each piece, climb the merit by compass search
//       in psi;  every point visited is still an exact answer;
//    4. remove duplicates:  two pieces that reach the same joint-pose are one
//       optimum.
//
//  GENERIC.  The closed form, the FK and the merit come in as callbacks;  the
//  robot's generated file supplies them (output_cpp_redundant.py).
//
//  SOURCE, not generated -- see Cpp_src/ikbt_types.h.
//
//  Copyright 2026 University of Washington
//
//  Developed by Blake Hannaford
//  BioRobotics Lab, University of Washington

#ifndef IKBT_REDUNDANT_H
#define IKBT_REDUNDANT_H

#include <algorithm>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "ikbt_types.h"
#include "ikbt_pose_error.h"
#include "ikbt_dls.h"

namespace ikbt {

//  What a redundant arm's solve() returns:  the python family dict, key for
//  member.  The python dict also carries the closed form and the null-space
//  function as callables;  in C++ they are the functions ikin_given() and
//  nullspace() in the robot's namespace.
struct IKFamily {
    std::string source = "redundant";
    int m = -1;                          // the Jacobian's rank
    int kr = -1;                         // the number of free joints, n - m
    std::vector<std::string> free;       // their names, chain order
    std::string merit;                   // "manipulability" or "manipulability x joint limits"
    std::vector<IKSolution> optima;      // one per distinct optimum, best merit first
    std::vector<std::string> warnings;   // codes for the family as a whole (none yet)
};


//  Every branch of the closed form at free-joint values psi:  one joint
//  vector per branch, in a fixed position, NaN where the branch does not exist.
using PsiBranchesFn = std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &,
                                                                 const Eigen::VectorXd &)>;
//  The number to maximize at a joint-pose.
using MeritFn = std::function<double(const Eigen::VectorXd &)>;


struct RedundantConfig {
    std::vector<double> lo, hi;     // the range searched, per free joint
    std::vector<bool> periodic;     // true:  a revolute free joint, the whole circle
    int n_grid = 256;               // samples per free joint
    double accept_tol = 1e-6;       // a sample is an answer if FK is this close to T
    double w_rot = 1.0;             // L_reach, meters per radian
    std::vector<bool> revolute;     // per joint of the arm
    double dedup_tol = 1e-6;        // radians;  prismatic joints in units of w_rot
};


//  One optimum, as the search keeps it.
struct FamilyPoint {
    Eigen::VectorXd q;
    int branch;
    Eigen::VectorXd psi;
    double merit;
    double fk_error;
};


//  x modulo m with python's sign rule (the result has the sign of m), so the
//  wrap of a periodic free joint is the same double as in the python.
inline double py_mod(double x, double m)
{
    double r = std::fmod(x, m);
    if (r != 0.0 && ((r < 0.0) != (m < 0.0)))
        r += m;
    return r;
}


//  n sample values of one free joint.  A periodic joint gets n values spaced
//  around the whole circle;  a bounded one, n values from lo to hi inclusive
//  (numpy's linspace, last point exactly hi).
inline std::vector<double> grid_values(double lo, double hi, bool periodic, int n)
{
    std::vector<double> v(n);
    if (periodic) {
        for (int k = 0; k < n; ++k)
            v[k] = lo + ((hi - lo) * k) / n;
        return v;
    }
    const double step = n > 1 ? (hi - lo) / (n - 1) : 0.0;
    for (int k = 0; k < n; ++k)
        v[k] = lo + k * step;
    if (n > 1)
        v[n - 1] = hi;
    return v;
}


//  The connected groups of true cells of a grid of `shape` (flattened in C
//  order, last axis fastest), neighbours along each axis, wrapping around on
//  a periodic axis.  Cells are visited in the same order as the python, so a
//  tie for the best sample of a piece is broken the same way.
inline std::vector<std::vector<int> > grid_pieces(const std::vector<bool> &ok,
                                                  const std::vector<int> &shape,
                                                  const std::vector<bool> &periodic)
{
    const int nd = (int) shape.size();
    std::vector<int> stride(nd, 1);
    for (int a = nd - 2; a >= 0; --a)
        stride[a] = stride[a + 1] * shape[a + 1];
    std::vector<bool> seen(ok.size(), false);
    std::vector<std::vector<int> > out;
    for (int start = 0; start < (int) ok.size(); ++start) {
        if (!ok[start] || seen[start])
            continue;
        seen[start] = true;
        std::vector<int> stack(1, start), piece;
        while (!stack.empty()) {
            const int c = stack.back();
            stack.pop_back();
            piece.push_back(c);
            for (int ax = 0; ax < nd; ++ax) {
                const int i = (c / stride[ax]) % shape[ax];
                for (int d = -1; d <= 1; d += 2) {
                    int k = i + d;
                    if (periodic[ax])
                        k = ((k % shape[ax]) + shape[ax]) % shape[ax];
                    else if (k < 0 || k >= shape[ax])
                        continue;
                    const int nb = c + (k - i) * stride[ax];
                    if (ok[nb] && !seen[nb]) {
                        seen[nb] = true;
                        stack.push_back(nb);
                    }
                }
            }
        }
        out.push_back(piece);
    }
    return out;
}


//  Maximize f over psi by compass search:  try +-step along each free joint,
//  move to any improvement, halve the step when none, stop below xtol.  f is
//  -inf where the branch does not exist or misses T, so the climb never
//  leaves the set of exact answers.
inline Eigen::VectorXd climb(const std::function<double(const Eigen::VectorXd &)> &f,
                             Eigen::VectorXd psi, Eigen::VectorXd step,
                             const RedundantConfig &cfg, double xtol, double &best,
                             int max_iter = 400)
{
    best = f(psi);
    const int kr = (int) psi.size();
    for (int it = 0; it < max_iter; ++it) {
        if ((step.array() < xtol).all())
            break;
        bool moved = false;
        for (int ax = 0; ax < kr; ++ax)
            for (int s = 0; s < 2; ++s) {
                const double d = s == 0 ? 1.0 : -1.0;
                Eigen::VectorXd p = psi;
                p[ax] += d * step[ax];
                if (cfg.periodic[ax])
                    p[ax] = cfg.lo[ax] + py_mod(p[ax] - cfg.lo[ax], cfg.hi[ax] - cfg.lo[ax]);
                else if (!(cfg.lo[ax] <= p[ax] && p[ax] <= cfg.hi[ax]))
                    continue;
                const double v = f(p);
                if (v > best) {
                    psi = p;
                    best = v;
                    moved = true;
                }
            }
        if (!moved)
            step = step / 2.0;
    }
    return psi;
}


//  Each revolute joint moved by a whole number of turns into
//  [low, low + 2 pi);  prismatic joints unchanged.  The closed form builds
//  joints from sums (th_1 = th_123 - th_2 - th_3), so its raw angles can be
//  several radians outside any limit while the arm is well inside it.
inline Eigen::VectorXd wrap_from(const Eigen::VectorXd &q, const Eigen::VectorXd &low,
                                 const std::vector<bool> &revolute)
{
    Eigen::VectorXd out = q;
    for (int i = 0; i < q.size(); ++i)
        if (revolute[i])
            out[i] = low[i] + py_mod(q[i] - low[i], 2.0 * M_PI);
    return out;
}


//  True when a and b differ by less than tol in every joint:  radians for a
//  revolute joint (modulo 2 pi), units of w_rot for a prismatic one.
inline bool same_q(const Eigen::VectorXd &a, const Eigen::VectorXd &b,
                   const std::vector<bool> &revolute, double tol, double w_rot)
{
    double worst = 0.0;
    for (int i = 0; i < a.size(); ++i) {
        double d = a[i] - b[i];
        d = revolute[i] ? py_mod(d + M_PI, 2.0 * M_PI) - M_PI : d / w_rot;
        worst = std::max(worst, std::fabs(d));
    }
    return worst < tol;
}


//  The optima of merit over the joint-solution-vectors that reach T, best
//  merit first;  n_feasible, if given, gets the number of grid samples (all
//  branches) that reached T.
inline std::vector<FamilyPoint> search_family(const Eigen::Matrix4d &T,
                                              const PsiBranchesFn &branches,
                                              const FkFn &fk, const MeritFn &merit,
                                              const RedundantConfig &cfg,
                                              int *n_feasible = nullptr)
{
    const int kr = (int) cfg.lo.size();
    std::vector<std::vector<double> > axes;
    std::vector<int> shape;
    for (int i = 0; i < kr; ++i) {
        axes.push_back(grid_values(cfg.lo[i], cfg.hi[i], cfg.periodic[i], cfg.n_grid));
        shape.push_back((int) axes.back().size());
    }
    int total = 1;
    for (int s : shape)
        total *= s;

    //  One entry per branch:  ok says whether the branch exists here and
    //  reproduces T;  if so, q and its error.
    struct Row {
        bool ok = false;
        Eigen::VectorXd q;
        double e = INF;
    };
    auto evaluate = [&](const Eigen::VectorXd &psi) {
        std::vector<Row> out;
        for (const Eigen::VectorXd &q : branches(T, psi)) {
            Row r;
            if (q.allFinite()) {
                const double e = pose_error(fk(q), T, cfg.w_rot).metric;
                if (e < cfg.accept_tol) {
                    r.ok = true;
                    r.q = q;
                    r.e = e;
                }
            }
            out.push_back(r);
        }
        return out;
    };
    auto psi_at = [&](int flat) {
        Eigen::VectorXd psi(kr);
        for (int i = kr - 1; i >= 0; --i) {
            psi[i] = axes[i][flat % shape[i]];
            flat /= shape[i];
        }
        return psi;
    };

    //  1-2.  The grid, and which samples are exact answers, per branch.
    std::vector<Eigen::VectorXd> psis(total);
    std::vector<std::vector<Row> > rows(total);
    size_t B = 0;
    for (int k = 0; k < total; ++k) {
        psis[k] = psi_at(k);
        rows[k] = evaluate(psis[k]);
        B = std::max(B, rows[k].size());
    }

    std::vector<FamilyPoint> found;
    int feasible = 0;
    double span = 0.0;
    for (int i = 0; i < kr; ++i)
        span = std::max(span, cfg.hi[i] - cfg.lo[i]);
    for (size_t b = 0; b < B; ++b) {
        std::vector<bool> ok(total, false);
        for (int k = 0; k < total; ++k)
            ok[k] = b < rows[k].size() && rows[k][b].ok;
        feasible += (int) std::count(ok.begin(), ok.end(), true);

        auto f = [&](const Eigen::VectorXd &psi) {
            const std::vector<Row> r = evaluate(psi);
            if (b >= r.size() || !r[b].ok)
                return -INF;
            return merit(r[b].q);
        };

        //  3.  Climb from the best sample of each piece (the first, on a tie).
        for (const std::vector<int> &piece : grid_pieces(ok, shape, cfg.periodic)) {
            int start = piece[0];
            double mstart = merit(rows[start][b].q);
            for (size_t j = 1; j < piece.size(); ++j) {
                const double mj = merit(rows[piece[j]][b].q);
                if (mj > mstart) {
                    start = piece[j];
                    mstart = mj;
                }
            }
            Eigen::VectorXd step(kr);
            for (int i = 0; i < kr; ++i)
                step[i] = (cfg.hi[i] - cfg.lo[i]) / shape[i];
            double m = -INF;
            const Eigen::VectorXd psi = climb(f, psis[start], step, cfg, 1e-9 * span, m);
            const std::vector<Row> r = evaluate(psi);
            if (b < r.size() && r[b].ok)
                found.push_back({r[b].q, (int) b, psi, m, r[b].e});
        }
    }
    if (n_feasible)
        *n_feasible = feasible;

    //  4.  One entry per distinct joint-pose, best merit first.
    std::stable_sort(found.begin(), found.end(),
                     [](const FamilyPoint &a, const FamilyPoint &c) { return a.merit > c.merit; });
    std::vector<FamilyPoint> optima;
    for (const FamilyPoint &s : found) {
        bool dup = false;
        for (const FamilyPoint &o : optima)
            if (same_q(s.q, o.q, cfg.revolute, cfg.dedup_tol, cfg.w_rot)) {
                dup = true;
                break;
            }
        if (!dup)
            optima.push_back(s);
    }
    return optima;
}


//  The analysis of one joint-pose, from its Jacobian with the rotation rows
//  already scaled by w_rot (the python nullspace_<R>):
//
//    N               dq/dpsi, n x kr:  moving the free joints by dpsi and every
//                    other joint by N dpsi keeps the hand where it is (J N = 0).
//                    NaN where the free joints are not a usable coordinate.
//    cond_J          is the ARM near a singularity:  condition number of its m
//                    independent directions
//    cond_Js         are the free joints a good COORDINATE here:  condition
//                    number of the solved joints' block
//    manipulability  Yoshikawa's w, the product of the m singular values
//  Every SVD here uses the FullPivHouseholderQR preconditioner, as the
//  generated cond() does:  Eigen's default one trips a GCC
//  -Wmaybe-uninitialized false positive inside Eigen under -Wall -Wextra.
typedef Eigen::JacobiSVD<Eigen::MatrixXd, Eigen::FullPivHouseholderQRPreconditioner> RedundantSVD;

struct NullspaceInfo {
    Eigen::MatrixXd N;
    double cond_J;
    double cond_Js;
    double manipulability;
};

inline NullspaceInfo nullspace_of(const Eigen::MatrixXd &J, int m_rank,
                                  const std::vector<int> &free_index)
{
    const int n = (int) J.cols();
    const int kr = (int) free_index.size();
    RedundantSVD svd(J, Eigen::ComputeFullU);
    const Eigen::VectorXd S = svd.singularValues();
    const Eigen::MatrixXd Jm = svd.matrixU().leftCols(m_rank).transpose() * J;
    std::vector<int> solved;
    for (int i = 0; i < n; ++i)
        if (std::find(free_index.begin(), free_index.end(), i) == free_index.end())
            solved.push_back(i);
    Eigen::MatrixXd Js(m_rank, (int) solved.size()), Jf(m_rank, kr);
    for (size_t j = 0; j < solved.size(); ++j)
        Js.col(j) = Jm.col(solved[j]);
    for (int j = 0; j < kr; ++j)
        Jf.col(j) = Jm.col(free_index[j]);

    NullspaceInfo out;
    out.N = Eigen::MatrixXd::Zero(n, kr);
    for (int j = 0; j < kr; ++j)
        out.N(free_index[j], j) = 1.0;
    const Eigen::VectorXd ss = RedundantSVD(Js).singularValues();
    const double s_min = ss.size() ? ss(ss.size() - 1) : 0.0;
    if (Js.rows() == Js.cols() && s_min > 0) {
        const Eigen::MatrixXd Ns = -Js.partialPivLu().solve(Jf);
        for (size_t j = 0; j < solved.size(); ++j)
            out.N.row(solved[j]) = Ns.row(j);
    } else {
        out.N.setConstant(std::numeric_limits<double>::quiet_NaN());
    }
    out.cond_J = S(m_rank - 1) > 0 ? S(0) / S(m_rank - 1) : INF;
    out.cond_Js = s_min > 0 ? ss(0) / s_min : INF;
    out.manipulability = S.head(m_rank).prod();
    return out;
}


//  Ken Perlin's smootherstep:  0 at t <= 0, 1 at t >= 1, flat at both ends.
inline double smootherstep(double t)
{
    t = std::min(1.0, std::max(0.0, t));
    return t * t * t * (t * (6 * t - 15) + 10);
}


//  What solve() maximizes:  the manipulability at q (J scaled as above),
//  times, when limits is not empty (n x 2, low and high per joint), a merit
//  that is 1 while every joint is in the middle (1 - 2 beta) of its range
//  and falls smoothly to 0 at a limit.  A revolute joint is scored at the
//  turn of its angle that starts at its low limit.
inline double manipulability_merit(const Eigen::MatrixXd &J, int m_rank,
                                   const Eigen::VectorXd &q, const Eigen::MatrixXd &limits,
                                   const std::vector<bool> &revolute, double beta)
{
    const Eigen::VectorXd S = RedundantSVD(J).singularValues();
    const double w = S.head(m_rank).prod();
    if (limits.size() == 0)
        return w;
    const Eigen::VectorXd low = limits.col(0);
    const Eigen::VectorXd qw = wrap_from(q, low, revolute);
    double mu = 1.0;
    for (int i = 0; i < q.size(); ++i) {
        const double u = (qw[i] - limits(i, 0)) / (limits(i, 1) - limits(i, 0));
        mu *= std::min(smootherstep(u / beta), smootherstep((1 - u) / beta));
    }
    return w * mu;
}

}   // namespace ikbt

#endif   // IKBT_REDUNDANT_H
