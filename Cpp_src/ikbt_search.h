//
//  ikbt_search.h --  the 1-D search over the assumed variable
//
//  The C++ twin of output_onevar_python.SEARCH_CORE, mechanism for mechanism.
//
//  GENERIC, WHERE THE PYTHON IS EMITTED PER ROBOT.  The python search has the
//  robot's name in every function because a generated python module stands on
//  numpy alone and has no library to call;  here Cpp_src/ IS that library, so
//  the algorithm is written once and takes the two robot-specific pieces --
//  "what does the closed form give at this value" and "how wrong is it" -- as
//  callbacks.  That is the same code doing the same thing, and it means the
//  search can be unit-tested against a toy whose roots are known, which is
//  how TestSolver029 tests the python one.
//
//  WHAT IT IS FOR.  The conditional closed form solves every OTHER joint
//  given a value for the assumed variable.  Feed it the wrong value and it
//  still returns joint vectors -- they just do not reach the goal pose.  So
//  the pose error is a function of one variable and the true arm's solutions
//  are its ZEROS.
//
//  THE RESOLUTION IS REACHED, NOT ASSUMED, and roots hide in FOUR ways, so
//  there are four mechanisms.  Each finds cases the others cannot:
//
//    - a DOUBLING LADDER: scan at n, then 2n, 4n, ... stopping when two
//      successive resolutions agree about the whole set of postures.  Doubling
//      a uniform grid re-uses every coarse point exactly (n is a power of two,
//      so lo + span*(2k)/(2n) is the SAME double as lo + span*k/n) and every
//      sample's error is cached, so the ladder costs little more than its
//      finest rung.  It is the general mechanism and it is NOT proof: two
//      successive grids can step over the same pair.
//
//    - a LOCAL TWIN HUNT: a root a grid hides is BY DEFINITION within one grid
//      step of a root the grid found, so every accepted root gets its
//      neighbourhood re-scanned at 16x the resolution, and anything new found
//      there re-scanned 16x finer again.  Cost goes with the number of roots,
//      not the size of the domain.
//
//    - a DOMAIN-EDGE PROBE: a basin can be narrower than any affordable grid,
//      and when it is, it is pressed against the edge of the branch's domain,
//      because that edge is where the closed form's denominators vanish and
//      its arcsines leave range -- so it is where the pose error moves
//      fastest.  Approaching from inside, the curve RISES first, so the
//      nearest sample is a local MAXIMUM and the ordinary scan never brackets
//      it at any resolution.  So: bisect every finite/infinite transition down
//      to the edge, then walk back inward in HALVING steps.  A geometric
//      ladder resolves a feature at any scale for the price of its logarithm.
//
//    - LOCATE, SEED, POLISH: a root beside a POLE of the closed form sits in
//      a basin about delta^2 wide, delta its distance from the pole, and the
//      pole is finite at every sample, so neither of the above sees it.  The
//      pole is found on the closed form's own watch values, which are smooth,
//      and samples beside it seed damped least squares on the true arm.
//
//  ONE ERROR CURVE PER BRANCH.  The branches are separate functions of the
//  assumed variable with separate zeros and separate domains;  mixing them
//  would bracket minima no single branch has.
//
//  ACCEPTED ONLY IF IT REACHES ZERO.  This is root finding wearing
//  minimisation's clothes: a local minimum that stops above accept_tol is a
//  feature of the curve, not a solution, and returning it is worse than
//  returning nothing.
//
//  SOURCE, not generated -- see Cpp_src/ikbt_types.h.
//
//  Copyright 2026 University of Washington
//
//  Developed by Blake Hannaford
//  BioRobotics Lab, University of Washington

#ifndef IKBT_SEARCH_H
#define IKBT_SEARCH_H

#include <algorithm>
#include <functional>
#include <limits>
#include <map>
#include <string>

#include "ikbt_types.h"
#include "ikbt_pose_error.h"
#include "ikbt_dls.h"

namespace ikbt {

//  One root the search accepted, as the search itself keeps it.  The
//  generated solve() turns each into an ikbt::IKSolution (ikbt_types.h),
//  the type every IK entry point returns;  this one stays inside the search.
struct SearchRoot {
    Eigen::VectorXd q;      // NDOF floats, JOINT_NAMES order, ready for FK
    double known_value;     // the value of the assumed variable it sits at
    int branch;             // which branch of the closed form it came from
    double error;           // the pose_error metric -- what accept_tol measures
    int n_samples;          // the resolution the answer settled at
    bool settled;           // false:  n_samples reached max_samples first
    int polished = -1;      // the watch value whose break it was polished beside, or -1
    bool repaired = false;  // found by onevar_repair()
};


struct SearchConfig {
    double lo;
    double hi;
    bool periodic;
    int n_samples;          // where the ladder STARTS
    int max_samples;        // ... and where it gives up
    double accept_tol;
    double dedup_tol;
    int refine_iters;
    std::vector<bool> revolute;   // compared modulo 2*pi when de-duplicating;  empty:  none

    SearchConfig()
        : lo(-M_PI), hi(M_PI), periodic(true), n_samples(128),
          max_samples(4096), accept_tol(1e-6), dedup_tol(1e-6),
          refine_iters(80) {}
};


//  The two robot-specific pieces.
using BranchesFn = std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &, double)>;
using ErrorsFn   = std::function<std::vector<double>(const Eigen::Matrix4d &, double)>;

typedef std::map<double, std::vector<double> > ErrorCache;


//  n evenly spaced values of the assumed variable, ASCENDING.
//
//  On a periodic domain the two ends are the same point, so the top one is
//  left off and there are exactly n;  on a finite range both ends are wanted,
//  so there are n + 1.
//
//  Written as lo + span * (k / n) rather than by accumulating a step: for n a
//  power of two, k/n is exact in binary and (2k)/(2n) is the SAME double,
//  which is what lets the ladder re-use the coarse grid's cached errors.
inline std::vector<double> sample_values(const SearchConfig &cfg, int n)
{
    const double span = cfg.hi - cfg.lo;
    const int top = cfg.periodic ? n : n + 1;
    std::vector<double> out;
    out.reserve(top);
    for (int k = 0; k < top; ++k)
        out.push_back(cfg.lo + span * (k / (double) n));
    return out;
}


//  A value back into [lo, hi) on a periodic domain.
inline double wrap_value(double t, const SearchConfig &cfg)
{
    if (!cfg.periodic)
        return t;
    const double span = cfg.hi - cfg.lo;
    double r = std::fmod(t - cfg.lo, span);
    if (r < 0.0)
        r += span;               // C's fmod keeps the sign, python's % does not
    return cfg.lo + r;
}


//  errors() memoised on the sample value.  The ladder revisits every coarse
//  sample at every finer resolution, and a sample costs one closed-form solve
//  plus one FK per branch.  Keyed on the double itself, which is exact across
//  a doubling -- see sample_values().
inline const std::vector<double> &cached_errors(const Eigen::Matrix4d &T, double value,
                                                ErrorCache &cache,
                                                const ErrorsFn &errors)
{
    ErrorCache::iterator it = cache.find(value);
    if (it == cache.end())
        it = cache.insert(std::make_pair(value, errors(T, value))).first;
    return it->second;
}


inline double error_of(const Eigen::Matrix4d &T, double t, int b, ErrorCache &cache,
                       const ErrorsFn &errors, const SearchConfig &cfg)
{
    const std::vector<double> &e = cached_errors(T, wrap_value(t, cfg),
                                                 cache, errors);
    return (b < (int) e.size()) ? e[b] : INF;
}


//  (values, curves) at one resolution;  curves[branch][i] is the error.
//
//  EVERY REAL SAMPLE GETS TWO NEIGHBOURS, so every one can be the middle of a
//  bracket.  On a periodic domain that is a wrap: the last sample is repeated
//  below lo and the first above hi, without which a root at either end is a
//  minimum with only one neighbour and is never found -- a whole posture
//  missing, silently.  On a finite (prismatic) range there is nothing to wrap
//  to, so the grid is extended by one step past each end instead: the closed
//  form is as evaluable there as anywhere, and a root found just outside a
//  GUESSED range is worth more than a root not found.
inline void scan_curves(const Eigen::Matrix4d &T, int n, ErrorCache &cache,
                        const ErrorsFn &errors, const SearchConfig &cfg,
                        std::vector<double> &values,
                        std::vector<std::vector<double> > &curves)
{
    values = sample_values(cfg, n);
    curves.clear();
    if (values.empty())
        return;

    std::vector<std::vector<double> > cols;
    cols.reserve(values.size());
    for (size_t i = 0; i < values.size(); ++i)
        cols.push_back(cached_errors(T, values[i], cache, errors));

    if (cfg.periodic) {
        const double span = cfg.hi - cfg.lo;
        values.insert(values.begin(), values.back() - span);
        values.push_back(values[1] + span);
        cols.insert(cols.begin(), cols.back());
        cols.push_back(cols[1]);
    } else {
        const double step = (cfg.hi - cfg.lo) / (double) n;
        const double lo_x = values.front() - step;
        const double hi_x = values.back() + step;
        const std::vector<double> e_lo = cached_errors(T, lo_x, cache, errors);
        const std::vector<double> e_hi = cached_errors(T, hi_x, cache, errors);
        values.insert(values.begin(), lo_x);
        values.push_back(hi_x);
        cols.insert(cols.begin(), e_lo);
        cols.push_back(e_hi);
    }

    size_t nb = 0;
    for (size_t i = 0; i < cols.size(); ++i)
        nb = std::max(nb, cols[i].size());

    curves.assign(nb, std::vector<double>(cols.size(), INF));
    for (size_t b = 0; b < nb; ++b)
        for (size_t i = 0; i < cols.size(); ++i)
            curves[b][i] = (b < cols[i].size()) ? cols[i][b] : INF;
}


//  Minimise f on [a, b] by golden section.  -> x, with fx set to f(x).
//
//  Golden section and not a derivative method: near a solution the error is a
//  V, not a parabola -- it is a norm going to zero -- so its slope jumps sign
//  and nothing based on curvature behaves.  Unimodality on the bracket is all
//  this needs.
//
//  It stops when the bracket reaches float resolution rather than always
//  walking `iters` passes:  0.618^80 is far below it, so the tail was
//  deciding between two doubles that are equal, and the ladder calls this
//  many times per resolution.
inline double golden(const std::function<double(double)> &f, double a,
                     double b, int iters, double &fx, double xtol = 1e-15)
{
    const double invphi = (std::sqrt(5.0) - 1.0) / 2.0;
    const double invphi2 = (3.0 - std::sqrt(5.0)) / 2.0;
    double h = b - a;
    double c = a + invphi2 * h;
    double d = a + invphi * h;
    double fc = f(c);
    double fd = f(d);

    for (int i = 0; i < iters; ++i) {
        if (h <= xtol * (1.0 + std::fabs(a) + std::fabs(b)))
            break;
        if (fc < fd) {
            b = d;  d = c;  fd = fc;
            h *= invphi;
            c = a + invphi2 * h;
            fc = f(c);
        } else {
            a = c;  c = d;  fc = fd;
            h *= invphi;
            d = a + invphi * h;
            fd = f(d);
        }
    }
    if (fc < fd) { fx = fc; return c; }
    fx = fd;
    return d;
}


//  Indices i where the curve dips:  curve[i] < curve[i-1] and <= curve[i+1].
//
//  A neighbour of INF is allowed and is often where a real solution is: INF
//  means the branch is undefined there, so the curve falls off a cliff at the
//  edge of that branch's domain and the minimum sits against it.
//
//  Index 0 and the last index are never candidates and do not need to be:
//  scan_curves() has already given every real sample two neighbours.
inline std::vector<size_t> local_minima(const std::vector<double> &curve)
{
    std::vector<size_t> out;
    for (size_t i = 1; i + 1 < curve.size(); ++i) {
        if (!std::isfinite(curve[i]))
            continue;
        if (curve[i] < curve[i - 1] && curve[i] <= curve[i + 1])
            out.push_back(i);
    }
    return out;
}


inline double max_abs_diff(const Eigen::VectorXd &a, const Eigen::VectorXd &b)
{
    if (a.size() != b.size())
        return INF;
    if (a.size() == 0)
        return 0.0;                 // maxCoeff() of nothing is undefined
    return (a - b).cwiseAbs().maxCoeff();
}


//  The same, with revolute joints compared modulo 2*pi:  the closed form can
//  return an angle outside [-pi, pi), and a polished root is wrapped into it,
//  so one posture can come back as two that differ by 2*pi.
inline double posture_diff(const Eigen::VectorXd &a, const Eigen::VectorXd &b,
                           const SearchConfig &cfg)
{
    if (a.size() != b.size())
        return INF;
    if (a.size() == 0)
        return 0.0;
    Eigen::VectorXd d = a - b;
    for (int i = 0; i < d.size() && i < (int) cfg.revolute.size(); ++i)
        if (cfg.revolute[i])
            d(i) -= 2.0 * M_PI * std::floor((d(i) + M_PI) / (2.0 * M_PI));
    return d.cwiseAbs().maxCoeff();
}


//  One entry per posture, keeping the most accurate of each.
//
//  Two branches can converge on the same posture -- IKBT enumerates version
//  combinations without discarding duplicates, and a bracket found from
//  either side lands in the same place.
inline std::vector<SearchRoot> dedup(std::vector<SearchRoot> found,
                                     const SearchConfig &cfg)
{
    const double dedup_tol = cfg.dedup_tol;
    std::stable_sort(found.begin(), found.end(),
                     [](const SearchRoot &x, const SearchRoot &y) {
                         return x.error < y.error;
                     });
    std::vector<SearchRoot> unique;
    for (size_t i = 0; i < found.size(); ++i) {
        bool seen = false;
        for (size_t j = 0; j < unique.size() && !seen; ++j)
            seen = (posture_diff(found[i].q, unique[j].q, cfg) < dedup_tol);
        if (!seen)
            unique.push_back(found[i]);
    }
    return unique;
}


//  Bracket every dip in one branch's sampled curve and refine it.
inline std::vector<SearchRoot>
roots_in(const Eigen::Matrix4d &T, const std::vector<double> &values,
         const std::vector<double> &curve, int b, ErrorCache &cache,
         const BranchesFn &branches, const ErrorsFn &errors,
         const SearchConfig &cfg)
{
    std::function<double(double)> err_at = [&](double t) {
        return error_of(T, t, b, cache, errors, cfg);
    };

    std::vector<SearchRoot> out;
    const std::vector<size_t> mins = local_minima(curve);
    for (size_t k = 0; k < mins.size(); ++k) {
        const size_t i = mins[k];
        double e_star = INF;
        double t_star = golden(err_at, values[i - 1], values[i + 1],
                               cfg.refine_iters, e_star);
        if (e_star > cfg.accept_tol)
            continue;                   // a dip, not a root -- see the header
        t_star = wrap_value(t_star, cfg);
        const std::vector<Eigen::VectorXd> qs = branches(T, t_star);
        if (b >= (int) qs.size())
            continue;
        SearchRoot s;
        s.q = qs[b];
        s.known_value = t_star;
        s.branch = b;
        s.error = e_star;
        s.n_samples = 0;
        s.settled = false;
        out.push_back(s);
    }
    return out;
}


//  Look again, finely, in a window one grid step wide around each root.
inline std::vector<SearchRoot>
hunt_near(const Eigen::Matrix4d &T, const std::vector<SearchRoot> &found, double h,
          ErrorCache &cache, const BranchesFn &branches,
          const ErrorsFn &errors, const SearchConfig &cfg,
          int fanout = 16, int rounds = 3)
{
    std::vector<SearchRoot> known = found;
    std::vector<SearchRoot> frontier = found;

    for (int r = 0; r < rounds; ++r) {
        std::vector<SearchRoot> fresh;
        for (size_t s = 0; s < frontier.size(); ++s) {
            const int b = frontier[s].branch;
            const double t0 = frontier[s].known_value;

            std::vector<double> vals;
            std::vector<double> curve;
            vals.reserve(fanout + 1);
            curve.reserve(fanout + 1);
            for (int k = 0; k <= fanout; ++k) {
                const double t = t0 - h + 2.0 * h * (k / (double) fanout);
                vals.push_back(t);
                curve.push_back(error_of(T, t, b, cache, errors, cfg));
            }

            const std::vector<SearchRoot> got =
                roots_in(T, vals, curve, b, cache, branches, errors, cfg);
            for (size_t g = 0; g < got.size(); ++g) {
                bool seen = false;
                for (size_t u = 0; u < known.size() && !seen; ++u)
                    seen = (posture_diff(got[g].q, known[u].q, cfg) < cfg.dedup_tol);
                for (size_t u = 0; u < fresh.size() && !seen; ++u)
                    seen = (posture_diff(got[g].q, fresh[u].q, cfg) < cfg.dedup_tol);
                if (!seen)
                    fresh.push_back(got[g]);
            }
        }
        if (fresh.empty())
            break;
        known.insert(known.end(), fresh.begin(), fresh.end());
        frontier = fresh;
        h = h / (double) fanout;
    }
    return dedup(known, cfg);
}


//  Adjacent index pairs where one sample is defined and the next is not.
//  INF means the closed form had no answer there -- an arcsine out of range,
//  a division by zero -- so a finite/infinite pair straddles the edge of this
//  branch's domain.
inline std::vector<std::pair<size_t, size_t> >
domain_edges(const std::vector<double> &curve)
{
    std::vector<std::pair<size_t, size_t> > out;
    for (size_t i = 0; i + 1 < curve.size(); ++i)
        if (std::isfinite(curve[i]) != std::isfinite(curve[i + 1]))
            out.push_back(std::make_pair(i, i + 1));
    return out;
}


//  Probe inward from every edge of this branch's domain, in halving steps.
inline std::vector<SearchRoot>
hunt_edges(const Eigen::Matrix4d &T, const std::vector<double> &values,
           const std::vector<double> &curve, int b, ErrorCache &cache,
           const BranchesFn &branches, const ErrorsFn &errors,
           const SearchConfig &cfg, int bisect = 40, int depth = 40)
{
    std::function<double(double)> err_at = [&](double t) {
        return error_of(T, t, b, cache, errors, cfg);
    };

    std::vector<SearchRoot> out;
    const std::vector<std::pair<size_t, size_t> > edges = domain_edges(curve);
    for (size_t k = 0; k < edges.size(); ++k) {
        const size_t i = edges[k].first, j = edges[k].second;
        double inside, outside;
        if (std::isfinite(curve[i])) { inside = values[i]; outside = values[j]; }
        else                         { inside = values[j]; outside = values[i]; }
        const double step = std::fabs(outside - inside);
        if (step == 0.0)
            continue;

        //  the edge itself, to a part in 2^bisect of one grid step
        double near = inside, far = outside;
        for (int t = 0; t < bisect; ++t) {
            const double mid = 0.5 * (near + far);
            if (std::isfinite(err_at(mid)))
                near = mid;
            else
                far = mid;
        }

        const double inward = (inside > outside) ? 1.0 : -1.0;
        std::vector<double> probes;
        probes.reserve(depth);
        for (int t = 0; t < depth; ++t)
            probes.push_back(near + inward * step * std::pow(0.5, t));
        std::sort(probes.begin(), probes.end());

        std::vector<double> pcurve;
        pcurve.reserve(probes.size());
        for (size_t t = 0; t < probes.size(); ++t)
            pcurve.push_back(err_at(probes[t]));

        const std::vector<SearchRoot> got =
            roots_in(T, probes, pcurve, b, cache, branches, errors, cfg);
        out.insert(out.end(), got.begin(), got.end());
    }
    return out;
}


/////////////////////////////////////////////////////////////
//
//   The fourth mechanism:  locate, seed, polish
//   (IKdocs/redundancy_design.md section 4.6)
//
//   The twin of the same section of output_onevar_python.SEARCH_CORE.  A
//   root beside a pole of the closed form is a spike no grid resolves, so
//   the search looks for the POLE, on the closed form's own watch values
//   (the generated watch_given()), which are smooth:  a denominator's sign
//   change, bisected, or an atan2's hypot dipping to zero, golden-sectioned.
//   Then samples of the branch on a halving ladder either side of the break
//   seed damped least squares on the TRUE arm (ikbt_dls.h), accepted only at
//   accept_tol.  The polished q carries its own value of the assumed
//   variable.
//
/////////////////////////////////////////////////////////////

//  The buffer the generated watch_given() writes into.  The guards below are
//  overloads of checked mode's (ikbt_checked.h), chosen by this buffer type,
//  so the generator prints the same guarded text for both;  the one
//  difference is that a denominator's watch value is SIGNED here, D / scale,
//  because the search bisects its sign change.
struct GivenWatch {
    std::vector<double> v;
    const std::vector<double> &scale;
    explicit GivenWatch(const std::vector<double> &s)
        : v(s.size(), std::numeric_limits<double>::quiet_NaN()), scale(s) {}
};

inline double den_w(double D, GivenWatch &w, int k)
{
    w.v[k] = D / w.scale[k];                 // signed:  the search bisects it
    return D != 0.0 ? D : std::numeric_limits<double>::quiet_NaN();
}

inline double atan2_w(double y, double x, GivenWatch &w, int k)
{
    w.v[k] = std::hypot(y, x) / w.scale[k];
    return (y != 0.0 || x != 0.0) ? std::atan2(y, x)
                                  : std::numeric_limits<double>::quiet_NaN();
}

inline double acos_w(double a, GivenWatch &w, int k)
{
    w.v[k] = 1.0 - a * a;
    return (-1.0 <= a && a <= 1.0) ? std::acos(a)
                                   : std::numeric_limits<double>::quiet_NaN();
}

inline double asin_w(double a, GivenWatch &w, int k)
{
    w.v[k] = 1.0 - a * a;
    return (-1.0 <= a && a <= 1.0) ? std::asin(a)
                                   : std::numeric_limits<double>::quiet_NaN();
}

inline double sqrt_w(double u, GivenWatch &w, int k)
{
    w.v[k] = u / w.scale[k];
    return u >= 0.0 ? std::sqrt(u) : std::numeric_limits<double>::quiet_NaN();
}


//  Watch values at one assumed value:  one list per branch, list b holding
//  the values of slots[b] in that order.  Empty where there are none.
using WatchFn = std::function<std::vector<std::vector<double> >(const Eigen::Matrix4d &, double)>;

//  What the fourth mechanism needs from the robot.  A default-constructed
//  one (no watch) switches the mechanism off.
struct PolishConfig {
    WatchFn watch;
    std::vector<std::string> forms;              // forms[k]:  "denominator", "atan2", ...
    std::vector<std::vector<int> > slots;        // slots[b]:  the watch indices of branch b
    FkFn fk;
    JacFn jac;
    double w_rot = 1.0;
    double polish_tol = 1e-12;
    double polish_accept = 1e-9;                 // a polished root is kept only below this
    int polish_iter = 50;
    int polish_finish = 50;
    int locate_iter = 60;
    double watch_near = 0.25;
    double watch_zero = 1e-2;
    int seed_depth = 40;
    int seed_stride = 3;
    std::vector<bool> revolute;
    int known_index = 0;
};

typedef std::map<double, std::vector<std::vector<double> > > WatchCache;
//  The polished roots of each break, and the breaks of each branch, kept
//  across the rungs of the doubling ladder:  a break is the same pole at
//  every resolution, so it is located once (on the first grid) and polished
//  once.
struct PolishCache {
    std::map<std::pair<int, long long>, std::vector<SearchRoot> > roots;
    std::map<int, std::vector<std::pair<int, double> > > breaks;
};


inline const std::vector<std::vector<double> > &
cached_watch(const Eigen::Matrix4d &T, double value, WatchCache &cache,
             const PolishConfig &pc)
{
    WatchCache::iterator it = cache.find(value);
    if (it == cache.end())
        it = cache.insert(std::make_pair(value, pc.watch(T, value))).first;
    return it->second;
}


//  (k, t*) for every break of branch b this grid brackets.
inline std::vector<std::pair<int, double> >
watch_breaks(const Eigen::Matrix4d &T, const std::vector<double> &values, int b,
             WatchCache &wc, const PolishConfig &pc, const SearchConfig &cfg)
{
    std::vector<std::pair<int, double> > out;
    if (b >= (int) pc.slots.size())
        return out;
    auto w_at = [&](double t, size_t j) {
        const std::vector<std::vector<double> > &w =
            cached_watch(T, wrap_value(t, cfg), wc, pc);
        if (b >= (int) w.size() || j >= w[b].size())
            return std::numeric_limits<double>::quiet_NaN();
        return w[b][j];
    };

    for (size_t j = 0; j < pc.slots[b].size(); ++j) {
        const int k = pc.slots[b][j];
        const std::string &form = pc.forms[k];
        std::vector<double> col(values.size());
        for (size_t i = 0; i < values.size(); ++i)
            col[i] = w_at(values[i], j);

        if (form == "denominator") {
            for (size_t i = 0; i + 1 < col.size(); ++i) {
                const double a = col[i], c = col[i + 1];
                if (!(std::isfinite(a) && std::isfinite(c)) || a * c > 0.0)
                    continue;
                double lo = values[i], hi = values[i + 1], f_lo = a;
                for (int it = 0; it < pc.locate_iter; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const double f_mid = w_at(mid, j);
                    if (!std::isfinite(f_mid) || f_mid == 0.0) {
                        lo = hi = mid;
                        break;
                    }
                    if ((f_mid < 0) == (f_lo < 0)) { lo = mid; f_lo = f_mid; }
                    else                            hi = mid;
                }
                out.push_back(std::make_pair(k, 0.5 * (lo + hi)));
            }
        } else if (form == "atan2") {
            std::function<double(double)> f = [&](double t) {
                const double v = w_at(t, j);
                return std::isfinite(v) ? v : INF;
            };
            const std::vector<size_t> mins = local_minima(col);
            for (size_t m = 0; m < mins.size(); ++m) {
                const size_t i = mins[m];
                if (!(col[i] < pc.watch_near))
                    continue;
                double v = INF;
                const double t_star = golden(f, values[i - 1], values[i + 1], 80, v);
                if (v < pc.watch_zero)
                    out.push_back(std::make_pair(k, t_star));
            }
        }
    }
    return out;
}


//  Revolute joints into [-pi, pi);  prismatic ones as they are.
inline Eigen::VectorXd wrap_q(const Eigen::VectorXd &q, const PolishConfig &pc)
{
    Eigen::VectorXd out = q;
    for (int i = 0; i < q.size() && i < (int) pc.revolute.size(); ++i)
        if (pc.revolute[i])
            out(i) = q(i) - 2.0 * M_PI * std::floor((q(i) + M_PI) / (2.0 * M_PI));
    return out;
}


//  One seed polished on the true arm.  Finished from the WRAPPED joints:
//  a seed beside a pole can throw the revolute joints out to tens of
//  thousands of radians, where sin and cos are good to only ~1e-11.
inline bool polish_one(const Eigen::Matrix4d &T, const Eigen::VectorXd &seed, int b,
                       int k, const PolishConfig &pc, const SearchConfig &cfg,
                       SearchRoot &out)
{
    SolveResult r = solve_numeric(pc.fk, pc.jac, seed, T, pc.w_rot, pc.polish_tol,
                                  pc.polish_iter);
    if (cfg.accept_tol >= r.metric && r.metric > pc.polish_tol)
        r = solve_numeric(pc.fk, pc.jac, wrap_q(r.q, pc), T, pc.w_rot,
                          pc.polish_tol, pc.polish_finish);
    const Eigen::VectorXd q = wrap_q(r.q, pc);
    const Eigen::Matrix4d Tq = pc.fk(q);
    if (!Tq.allFinite())
        return false;
    //  A POLISHED ROOT MUST CONVERGE:  one that stops short is at or near an
    //  arm singularity, where damped least squares stops at points that are
    //  not solutions, each passing accept_tol.
    const double e = pose_error(Tq, T, pc.w_rot).metric;
    if (!(e <= std::min(cfg.accept_tol, pc.polish_accept)))
        return false;
    out.q = q;
    out.known_value = wrap_value(q(pc.known_index), cfg);
    out.branch = b;
    out.error = e;
    out.n_samples = 0;
    out.settled = false;
    out.polished = k;
    return true;
}


//  The roots beside one break:  every seed_stride-th sample of the halving
//  ladder on each side, and every local minimum of the error along it.
//  The error shows no dip near a root delta from a pole (its basin is about
//  delta^2 wide), but damped least squares reaches the root from a wide run
//  of ladder samples, because every joint but the one with the pole is
//  already right there.
inline std::vector<SearchRoot>
polish_near(const Eigen::Matrix4d &T, int b, int k, double t_star, double step,
            ErrorCache &cache, const BranchesFn &branches, const ErrorsFn &errors,
            const PolishConfig &pc, const SearchConfig &cfg)
{
    std::vector<SearchRoot> found;
    for (double side : {-1.0, 1.0}) {
        std::vector<double> ts(pc.seed_depth), es(pc.seed_depth);
        for (int m = 0; m < pc.seed_depth; ++m) {
            ts[m] = wrap_value(t_star + side * step * std::pow(0.5, m), cfg);
            es[m] = error_of(T, ts[m], b, cache, errors, cfg);
        }
        std::vector<bool> pick(pc.seed_depth, false);
        for (int m = 0; m < pc.seed_depth; m += pc.seed_stride)
            pick[m] = true;
        for (int m = 0; m < pc.seed_depth; ++m) {
            const double left = m > 0 ? es[m - 1] : INF;
            const double right = m + 1 < pc.seed_depth ? es[m + 1] : INF;
            if (std::isfinite(es[m]) && es[m] < left && es[m] <= right)
                pick[m] = true;
        }
        for (int m = 0; m < pc.seed_depth; ++m) {
            if (!pick[m] || !std::isfinite(es[m]))
                continue;
            const std::vector<Eigen::VectorXd> qs = branches(T, ts[m]);
            if (b >= (int) qs.size())
                continue;
            SearchRoot r;
            if (!polish_one(T, qs[b], b, k, pc, cfg, r))
                continue;
            bool seen = false;
            for (size_t u = 0; u < found.size() && !seen; ++u)
                seen = posture_diff(r.q, found[u].q, cfg) < cfg.dedup_tol;
            if (!seen)
                found.push_back(r);
        }
    }
    return found;
}


//  Every root beside a break of branch b.  One pole often shows in several
//  watch values (C-Arm:  th_3's and d_1's denominators are both cos(th_2)),
//  so breaks within 1e-9 are one;  and a break is the same pole at every
//  resolution of the ladder, so it is located once and polished once.
inline std::vector<SearchRoot>
polish_breaks(const Eigen::Matrix4d &T, const std::vector<double> &values, int b,
              double step, ErrorCache &cache, WatchCache &wc, PolishCache &pcache,
              const BranchesFn &branches, const ErrorsFn &errors,
              const PolishConfig &pc, const SearchConfig &cfg)
{
    if (pcache.breaks.find(b) == pcache.breaks.end()) {
        std::vector<std::pair<int, double> > breaks;
        for (const auto &kt : watch_breaks(T, values, b, wc, pc, cfg)) {
            bool seen = false;
            for (size_t i = 0; i < breaks.size() && !seen; ++i)
                seen = std::fabs(kt.second - breaks[i].second) < 1e-9;
            if (!seen)
                breaks.push_back(kt);
        }
        pcache.breaks[b] = breaks;
    }
    std::vector<SearchRoot> out;
    for (const auto &kt : pcache.breaks[b]) {
        const std::pair<int, long long> key(b, std::llround(kt.second * 1e9));
        auto it = pcache.roots.find(key);
        if (it == pcache.roots.end())
            it = pcache.roots.insert(std::make_pair(key, polish_near(
                T, b, kt.first, kt.second, step, cache, branches, errors, pc, cfg))).first;
        out.insert(out.end(), it->second.begin(), it->second.end());
    }
    return out;
}


//  Every root found at ONE global resolution.
//
//  Four passes, because roots hide in four ways.  The GRID finds the
//  ordinary ones.  The DOMAIN EDGES are probed geometrically, because a spike
//  too narrow for the grid is pressed against one of them.  The BREAKS of the
//  closed form (its watch values, when pc has them) are located and a seed
//  beside each polished on the true arm, because a spike beside a pole is
//  narrower still and pressed against nothing the curve shows.  And then the
//  neighbourhood of everything found so far is re-scanned, because a root the
//  grid stepped over is within one step of a root it did not.
inline std::vector<SearchRoot>
solve_at(const Eigen::Matrix4d &T, int n, ErrorCache &cache, const BranchesFn &branches,
         const ErrorsFn &errors, const SearchConfig &cfg,
         const PolishConfig *pc = nullptr, WatchCache *wc = nullptr,
         PolishCache *pcache = nullptr)
{
    std::vector<double> values;
    std::vector<std::vector<double> > curves;
    scan_curves(T, n, cache, errors, cfg, values, curves);
    const double step = (cfg.hi - cfg.lo) / (double) n;

    std::vector<SearchRoot> found;
    for (size_t b = 0; b < curves.size(); ++b) {
        const std::vector<SearchRoot> a =
            roots_in(T, values, curves[b], (int) b, cache, branches, errors, cfg);
        found.insert(found.end(), a.begin(), a.end());
        const std::vector<SearchRoot> e =
            hunt_edges(T, values, curves[b], (int) b, cache, branches, errors, cfg);
        found.insert(found.end(), e.begin(), e.end());
        if (pc && pc->watch && wc && pcache) {
            const std::vector<SearchRoot> p =
                polish_breaks(T, values, (int) b, step, cache, *wc, *pcache,
                              branches, errors, *pc, cfg);
            found.insert(found.end(), p.begin(), p.end());
        }
    }

    return hunt_near(T, dedup(found, cfg), step, cache, branches,
                     errors, cfg);
}


inline bool same_postures(const std::vector<SearchRoot> &a,
                          const std::vector<SearchRoot> &b, const SearchConfig &cfg)
{
    const double tol = cfg.dedup_tol;
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i) {
        bool seen = false;
        for (size_t j = 0; j < b.size() && !seen; ++j)
            seen = (posture_diff(a[i].q, b[j].q, cfg) < tol);
        if (!seen)
            return false;
    }
    return true;
}


//  Goal pose T -> every joint vector that reaches it.
//
//  THE RESOLUTION IS NOT ASSUMED, IT IS REACHED.  The scan runs at n_samples,
//  then 2*n_samples, and on up, returning as soon as two successive
//  resolutions agree about the whole set of postures.  max_samples is where
//  the checking gives up: the solutions returned there are still SOUND --
//  every one reaches T to within accept_tol -- but their completeness is once
//  again unproven, and every root's `settled` is false to say so.
//
//  An empty result means no solution was FOUND, which is not quite
//  "unreachable".
inline std::vector<SearchRoot>
onevar_solve(const Eigen::Matrix4d &T, const BranchesFn &branches, const ErrorsFn &errors,
             const SearchConfig &cfg, const PolishConfig *pc = nullptr)
{
    ErrorCache cache;
    WatchCache wc;
    PolishCache pcache;
    int n = std::max(2, cfg.n_samples);
    std::vector<SearchRoot> prev;
    bool have_prev = false;

    for (;;) {
        std::vector<SearchRoot> sols =
            solve_at(T, n, cache, branches, errors, cfg, pc, &wc, &pcache);
        const bool settled = have_prev && same_postures(prev, sols, cfg);
        for (size_t i = 0; i < sols.size(); ++i) {
            sols[i].n_samples = n;
            sols[i].settled = settled;
        }
        if (settled || 2 * n > cfg.max_samples)
            return sols;
        prev = sols;
        have_prev = true;
        n *= 2;
    }
}


//  Repaired mode, near a degenerate condition of T alone:  search again at
//  a target moved `perturb` off T, where the closed form is regular, and
//  polish each root found there on the true arm against T;  the search's
//  own roots at T (`own`) are polished too, since the closed form is
//  imprecise there.  -> the polished roots, de-duplicated, and every root
//  of `own` that did not polish, as it was.  The same perturb-and-polish as
//  the symbolic path's repaired mode (ikbt_checked.h).  The move is drawn
//  again (up to 8 times) while `near(Tp)` says the moved target is still
//  near the condition.  Deterministic:  the random numbers restart each call.
inline std::vector<SearchRoot>
onevar_repair(const Eigen::Matrix4d &T, const std::vector<SearchRoot> &own,
              const BranchesFn &branches, const ErrorsFn &errors,
              const SearchConfig &cfg, const PolishConfig &pc, double perturb,
              const std::function<bool(const Eigen::Matrix4d &)> &near)
{
    std::mt19937 rng(0);
    Eigen::Matrix4d Tp = T;
    for (int i = 0; i < 8; ++i) {
        Tp = perturb_T(T, rng, perturb);
        if (!near(Tp))
            break;
    }
    std::vector<SearchRoot> seeds = own;
    for (const SearchRoot &s : onevar_solve(Tp, branches, errors, cfg, &pc))
        seeds.push_back(s);
    std::vector<SearchRoot> out;
    for (const SearchRoot &s : seeds) {
        SearchRoot r;
        if (!polish_one(T, s.q, s.branch, -1, pc, cfg, r))
            continue;
        bool seen = false;
        for (size_t i = 0; i < out.size() && !seen; ++i)
            seen = (posture_diff(r.q, out[i].q, cfg) < cfg.dedup_tol);
        if (seen)
            continue;
        r.n_samples = own.empty() ? cfg.n_samples : own[0].n_samples;
        r.settled = true;
        r.repaired = true;
        out.push_back(r);
    }
    const size_t n_polished = out.size();
    for (const SearchRoot &s : own) {
        bool seen = false;
        for (size_t i = 0; i < n_polished && !seen; ++i)
            seen = (posture_diff(s.q, out[i].q, cfg) < 1e-4);
        if (!seen)
            out.push_back(s);
    }
    return out;
}

}   // namespace ikbt

#endif   // IKBT_SEARCH_H
