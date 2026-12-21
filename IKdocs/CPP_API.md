# The generated C++ — an API reference

**Who this is for:** you have run `python3 ikSolver.py <Robot>`, you have
`CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp`, and you want to call it from an application of your own.
No knowledge of IKBT's internals is assumed or needed anywhere on this page: it is about the code
that came out, not about how it was produced.

This lists every type and function you can call, says where each lives, and — the question that
sends people looking through the sources — says **who calls what**. Nothing in `Cpp_src/` calls a
generated file and no generated file calls another's internals; the two meet at exactly the places
named in "The wiring" below.

Every program in section 2 was compiled with `-std=c++17 -Wall -Wextra` (no warnings) and run against the checked-in
generated code; the outputs shown are what they actually printed.

**The three solution methods, in brief.** For an arm that is not redundant, IKBT tries three methods in order and stops at the
first that works, so **your robot got exactly one of them**. Which one you got decides which
function you call; the rest of the generated file is the same either way.

- **Symbolic** — a complete closed form: an explicit equation for every joint in terms of the goal
  pose. One call, `ikin(T)`, returns every posture at once, exactly, in microseconds. Beside it,
  `solve(T)` says how far to trust each one, and `solve(T, true)` also repairs the ones a formula
  gets wrong at a degenerate target (2d). For a target the arm cannot reach, `closest(T)` gives
  the nearest end-effector-poses it can (2e).
- **One-variable** — no complete closed form exists, but if ONE variable is treated as though it
  were already known, the rest of the arm does solve in closed form. The generated code searches
  that one variable over its whole range for the values that reproduce the goal pose. **Nothing
  about the arm is approximated** — the equations are the true arm's — so the answers are exact.
  One call, `solve(T)`, costing milliseconds.
- **Hybrid** — not even that works, so IKBT finds the nearest arm that does solve (a small change
  to one or two DH parameters), solves *that* arm in closed form, and uses its answers as starting
  points for a numerical correction against your true arm. Two calls, `ikin_approx(T)` then
  `refine_seed(T, seed)`, because choosing a starting point is choosing a posture (see 2c).

A **redundant** arm (more joints than the directions its hand can move in, such as a planar
4-joint arm) gets a fourth method instead: some joints are declared *free*, the rest are solved in
closed form in terms of them, and `solve(T)` returns the joint-poses with the best manipulability
(2f).

"Which IK did my robot get?" below tells you which one you are holding.

---

## 1. One file, one namespace

**Everything specific to a robot is in `CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp`, inside
`namespace ikbt::<Robot>`** — forward kinematics, Jacobian, and whichever inverse kinematics the
behavior tree managed to produce. Everything generic is in `Cpp_src/`, which that file reaches by
a relative `#include`. So there is one question and one answer, for example:

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"

ikbt::Puma::ikin(T);
```

**The namespace carries the robot name, so the functions do not have to.** They have plain names
— `fk()`, `jacobian()`, `ikin()`, `ikin_given()`, `solve()`, `refine_seed()` — and you qualify them
with your robot: `ikbt::Puma::fk(q)`. If that gets long, alias it:

```cpp
namespace CArm = ikbt::C_Arm;
CArm::solve(T);
```

**Two robots can be linked into one program.** `ikbt::Puma::ikin` and `ikbt::Wrist::ikin` are
different functions, so neither hides the other. See section 6.

### Which IK did my robot get?

IKBT has four solution paths and your robot got exactly one of them. 
**The  `SOLUTION_PATH` string identifies which one**, and the functions follow from it:

| `SOLUTION_PATH` | what happened | your entry point |
|---|---|---|
| `"symbolic"` | a complete closed form | `ikin(T)` |
| `"onevar"` | closed form in one assumed variable, plus a 1-D search for it | `solve(T)` |
| `"hybrid"` | a nearby arm's closed form, corrected numerically | `ikin_approx(T)` then `refine_seed(T, q)` |
| `"redundant"` | closed form in the free joints, plus a search for the best values of them | `solve(T)` |

for example: `CodeGen/Cpp/PumaCppCode/Puma.cpp` contains:
```
const char* const SOLUTION_PATH = "symbolic";
```

**`fk()` and `jacobian()` exist for every solution method.** The  LaTex report has a Forward Kinematics
section and a Jacobian section on every path, so the code does too; the paths' files differ
only where the methods genuinely differ.

**On the hybrid path the file describes TWO arms**, and the names are what tell them apart. Your
real robot — the *true* arm — owns the plain names. The *derived* arm (the slightly different arm
IKBT solved in closed form, to get starting points from) gets its own name appended to each
function, so you cannot call one thinking it is the other. For `Raven-II` (namespace
`ikbt::Raven_II`: a hyphen cannot be in a C++ name), whose derived arm is named `Raven-II_a_5_0`:

| the true arm — your robot | the derived arm — seeds only |
|---|---|
| `fk(q)`, `jacobian(q)` | `fk_Raven_II_a_5_0(q)` — no Jacobian: nothing needs one |
| `refine_seed(T, q_seed)` | `ikin_Raven_II_a_5_0(T)` |

The derived arm's name records what was changed: `a_5` was set to zero, hence `_a_5_0`. The string constant `DH_CHANGES` in the file spells the change out in full.

### The wiring

Everything you call is in one generated file; everything generic is in `Cpp_src/`. The two halves
meet at exactly the places below — nothing in `Cpp_src/` knows about your robot, and no generated
file reaches into another robot's internals. Read `<robot>` as your own robot's name.

The hybrid path is the busiest example, and the only one where control crosses the boundary twice:

```
  YOUR APPLICATION
        |
        |   ikbt::<robot>::refine_seed(T, q_seed)
        v
  [GENERATED]  CodeGen/Cpp/<robot>CppCode/<robot>.cpp
        |
        |   calls solve_numeric(), handing it fk and jacobian as callbacks
        v
  [SOURCE]     Cpp_src/ikbt_dls.h :: solve_numeric(fk, jac, q0, T_d, w_rot, ...)
        |          |
        |          +-- Eigen's partialPivLu()                     the 6x6 step
        |          +-- Cpp_src/ikbt_pose_error.h :: pose_error()  "how far from the goal"
        |
        |   calls those callbacks back, once per iteration
        v
  [GENERATED]  ikbt::<robot>::fk(q)   and   ikbt::<robot>::jacobian(q)
```

The one-variable path has the same shape with different parts: `solve()` calls
`Cpp_src/ikbt_search.h :: onevar_solve()`, which calls back into the generated `branches_at()` and
`errors()`. The symbolic path's `ikin()` never leaves the generated file;  its `solve()` calls
`Cpp_src/ikbt_checked.h :: checked_solve()`, which calls back into the generated `ikin_dc()`,
`fk()`, `jacobian()` and `cond()`, and into `ikbt_dls.h` when it repairs;  its `closest()` calls
`checked_closest()`, which calls back into the generated `ikin_complex()` and into `ikbt_dls.h`.
The redundant path's `solve()` calls `Cpp_src/ikbt_redundant.h :: search_family()`, which calls
back into the generated `branches_at()`, `fk()` and `merit()`.
 

### What else is in the directory

`CodeGen/Cpp/<Robot>CppCode/` holds `<Robot>.cpp` and nothing else — unless you have also run
`python3 fkOnly.py <Robot>`, which writes a standalone `FK_numeric<Robot>.h` holding `fk_<Robot>(q)`
and `jacobian_<Robot>(q)`. That header is forward kinematics only, and you do not need it to call
the IK: `<Robot>.cpp` already contains both.

---

## 2. Quick start

Complete programs, one per solution path. **Read only the one that matches your robot**:

```bash
grep SOLUTION_PATH CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp
```

| it prints | read | the shape of it |
|---|---|---|
| `"symbolic"` | 2a | one call, exact answers |
| `"onevar"` | 2b | one call, with a search inside it |
| `"hybrid"` | 2c | two calls: seeds, then a numerical correction |
| `"redundant"` | 2f | one call, the best of infinitely many answers |

Build any of them with

```
g++ -std=c++17 -O2 myapp.cpp -o myapp -lm
```

**No `-I`, no library to install, no build system.** The `#include` path to the robot file is the
only thing that has to be right, and it is resolved relative to the file doing the including — the
programs below are written to be compiled from the repo root.

**The types are [Eigen](https://eigen.tuxfamily.org)'s**: a pose is an `Eigen::Matrix4d`, a joint
vector an `Eigen::VectorXd` (section 3.1). So everything Eigen does — norms, products, inverses,
slices, comparisons — works on what IKBT hands back, with nothing more to include. Eigen ships
inside `Cpp_src/`, so you do not have to install it; if your application already uses its own
Eigen, see section 6.

Two things all these programs do, and your application should do too:

- **The goal pose `T` is a 4x4 homogeneous transform of the tool frame in the base frame**, and
  `T(0, 3)` is x. The programs below manufacture one they know is reachable by running
  the arm's own `fk()` on a joint vector; in your application it comes from wherever your goals
  come from.
- **They check the answer by round-tripping it back through `fk()`.** Do not skip that — 2a says
  why.

### 2a. Symbolic (Puma)

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"
#include <cstdio>

namespace Puma = ikbt::Puma;

int main()
{
    //  A pose the arm certainly reaches: its own FK on a joint vector.
    Eigen::VectorXd q0(6);
    q0 << 0.30, -0.80, 0.50, 1.10, 0.70, -0.40;
    const Eigen::Matrix4d T = Puma::fk(q0);

    std::vector<Eigen::VectorXd> sols = Puma::ikin(T);          // always 8 rows
    size_t best = sols.size();
    for (size_t i = 0; i < sols.size(); ++i) {
        if (!sols[i].allFinite()) {                             // no such branch here
            printf("posture %zu  does not exist at this pose\n", i);
            continue;
        }
        //  CHECK IT: round-trip the posture through the arm's own FK.
        const ikbt::PoseError e = ikbt::pose_error(Puma::fk(sols[i]), T, 0.4);
        printf("posture %zu  err=%.2e :", i, e.metric);
        for (int j = 0; j < sols[i].size(); ++j)
            printf(" %s=%8.4f", Puma::JOINT_NAMES[j], sols[i](j));
        printf("\n");

        //  Eigen at work:  which posture is nearest the arm's current one?
        if (best == sols.size() || (sols[i] - q0).norm() < (sols[best] - q0).norm())
            best = i;
    }
    if (best == sols.size()) {
        printf("no branch of the closed form exists at this pose\n");
        return 1;
    }
    printf("nearest to q0: posture %zu, %.1e away\n", best,
           (sols[best] - q0).norm());
    return 0;
}
```

All eight come back at ~1e-16, and posture 1 is `q0` recovered exactly — which the loop finds
with one Eigen expression, `(sols[i] - q0).norm()`:

```
posture 0  err=1.24e-16 : th_1=  3.9837 th_2=  1.9160 th_3=  0.5000 th_4= -0.9574 th_5=  1.9730 th_6= -2.4012
posture 1  err=5.55e-17 : th_1=  0.3000 th_2= -0.8000 th_3=  0.5000 th_4=  1.1000 th_5=  0.7000 th_6= -0.4000
...
nearest to q0: posture 1, 4.0e-16 away
```

**Round-trip it like this and do not skip the check — a returned branch is a CANDIDATE.** IKBT
enumerates combinations of each unknown's solution branches and does **not** discard the ones that
fail the original equations, so a finite row is not by itself a correct one. Hand `Puma::ikin()` a
pose the arm cannot reach in *orientation* and it still returns eight finite rows; they match in
position and are wrong by up to 1.0 in the metric. This one check tells the two cases apart, and
it needs no extra include: `pose_error()` is pulled in by every robot file, on every path,
precisely so that a file can check its own work.

**A row of NaN is a branch that does not exist at this pose.** `ikin()` always returns
`IK_NBRANCHES` rows, row b being branch b at every pose, so skip a row that is not `allFinite()`.

### 2d. Checked and repaired modes (Puma, at a degenerate target)

With the tool pointing straight down, both arguments of Puma's `th_6` atan2 vanish. The arm is
fine there; the formula is not. `solve(T)` (checked mode) returns the same eight branches as
`ikin()`, each an `ikbt::IKSolution` saying how far to trust it, and `solve(T, true)` (repaired
mode) replaces each wrong or undefined one with a joint-solution-vector polished by damped least
squares on the arm itself:

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"
#include <cstdio>

namespace Puma = ikbt::Puma;

int main()
{
    //  Tool pointing straight down:  a degenerate condition of Puma's
    //  closed form (th_4's and th_6's atan2 lose both arguments), though
    //  the arm itself is regular there.
    const double c = std::cos(0.4), s = std::sin(0.4);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3, 3>() << c, s, 0,  s, -c, 0,  0, 0, -1;
    T.block<3, 1>(0, 3) << 0.4, 0.2, -0.1;

    for (bool repair : {false, true}) {
        printf("%s mode\n", repair ? "repaired" : "checked");
        for (const ikbt::IKSolution &sol : Puma::solve(T, repair)) {
            printf("  branch %d  %-9s fk_error %.1e", sol.branch,
                   sol.source.c_str(), sol.fk_error);
            if (!sol.warnings.empty())
                printf("  <- %s", sol.warnings[0].c_str());   // a code:  misses_target, ...
            printf("\n");
        }
    }
    return 0;
}
```

```
checked mode
  branch 0  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 1  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 2  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 3  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 4  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 5  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 6  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
  branch 7  symbolic  fk_error nan  <- th_6: atan2 near its degenerate condition, watch...
repaired mode
  branch 0  repaired  fk_error 1.0e-16  <- repaired from branch 0, whose closed-form vector...
  branch 1  repaired  fk_error 6.2e-17  <- repaired from branch 1, whose closed-form vector...
  branch 2  repaired  fk_error 2.0e-16  <- repaired from branch 2, whose closed-form vector...
  branch 3  repaired  fk_error 1.5e-16  <- repaired from branch 3, whose closed-form vector...
  branch 4  repaired  fk_error 1.5e-16  <- repaired from branch 4, whose closed-form vector...
  branch 5  repaired  fk_error 8.8e-17  <- repaired from branch 5, whose closed-form vector...
  branch 6  repaired  fk_error 3.9e-17  <- repaired from branch 6, whose closed-form vector...
  branch 7  repaired  fk_error 1.1e-16  <- repaired from branch 7, whose closed-form vector...
```

Away from a degenerate condition, checked mode costs one FK and one `cond()` per branch, and
repaired mode does nothing more. Repair runs only at a degenerate target or where no branch is
right, and costs about a millisecond. A branch the closed form gets wrong away from any degenerate
condition (a spurious branch) comes back as NaN, with its `misses_target` warning and `fk_error`
saying by how much it missed: a finite `q` from `solve()` always reaches T.

### 2e. The closest end-effector-pose (MiniDD, a target it cannot reach)

An arm with fewer than six joints reaches only part of the end-effector-poses, and any arm has a
reach limit. For a T it cannot reach, `solve(T)` reports that no branch passes the FK check;
`closest(T)` returns the joint-solution-vectors whose FK comes **nearest** T, and `fk_error` is
the distance left (0 where T is reachable). MiniDD has five joints; turning the hand of a pose it
reaches by 0.2 rad takes T off the set it can reach:

```cpp
#include "CodeGen/Cpp/MiniDDCppCode/MiniDD.cpp"
#include <cstdio>

namespace MiniDD = ikbt::MiniDD;

int main()
{
    //  A five-joint arm reaches a 5-dimensional set of end-effector-poses.
    //  Take one it reaches, turn the hand 0.2 rad about x:  off that set.
    Eigen::VectorXd q0(5);
    q0 << 0.02, 1.0, 0.8, -0.5, 1.2;
    Eigen::Matrix4d T = MiniDD::fk(q0);
    T.topLeftCorner<3, 3>() = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())
                              .toRotationMatrix() * T.topLeftCorner<3, 3>();

    int exact = 0;
    for (const ikbt::IKSolution &sol : MiniDD::solve(T))
        exact += sol.fk_error < 1e-6;
    printf("solve():   %d of %zu branches reach T\n", exact, MiniDD::solve(T).size());

    printf("closest():\n");
    for (const ikbt::IKSolution &sol : MiniDD::closest(T)) {
        printf("  branch %2d  distance %.5f m  q =", sol.branch, sol.fk_error);
        for (int i = 0; i < sol.q.size(); ++i)
            printf(" %6.3f", sol.q(i));
        if (!sol.warnings.empty())
            printf("  <- %s", sol.warnings[0].c_str());
        printf("\n");
    }
    return 0;
}
```

```
solve():   0 of 4 branches reach T
closest():
  branch  0  distance 0.00092 m  q =  0.021  1.009  0.779 -0.570  1.369
  branch  1  distance 0.02748 m  q =  0.112  1.343 -1.136  0.317 -0.517
  branch  2  distance 0.04397 m  q = -0.229 -1.386 -1.265  2.843  2.064
  branch  3  distance 0.00618 m  q = -0.141 -1.055  0.633 -2.404  0.185
```

Each branch of the closed form seeds damped least squares, which stops at a local minimum of the
distance, so the four entries are four postures, each the nearest in its own neighbourhood. The
seed is the **real part of the closed form evaluated in complex arithmetic** (`ikin_complex()`):
an arccosine past ±1 has a real part, so a branch that does not exist at T still gives a start.
Two branches can lead to one minimum; the second then says "the same joint-solution-vector as
branch k". After the B branch slots come, nearest first, a minimum from `q_current` (the second
argument: where the arm is now, if you pass it) and any nearer one a 32-start multistart finds.
The distance is `sqrt(‖dp‖² + (w_rot·θ)²)`, with `w_rot` = L_reach (3.2), in meters. On MiniDD
a call costs 1.0 ms on average and 2.4 ms at worst, over off-subspace and out-of-reach targets
(the generated python: 15-170 ms).

### 2b. One-variable (C-Arm)

```cpp
#include "CodeGen/Cpp/C-ArmCppCode/C-Arm.cpp"
#include <cstdio>

namespace CArm = ikbt::C_Arm;      // 'C-Arm' is not an identifier

int main()
{
    //  A pose we know is reachable: run the arm's own FK on a joint vector.
    Eigen::VectorXd q0(6);
    q0 << 0.35, 0.60, -0.40, 0.90, 0.25, -0.70;
    const Eigen::Matrix4d T = CArm::fk(q0);

    std::vector<ikbt::IKSolution> sols = CArm::solve(T);   // the 1-D search
    if (sols.empty()) {
        printf("no solution FOUND -- which is not quite 'unreachable'\n");
        return 1;
    }
    for (const ikbt::IKSolution &s : sols) {
        for (const std::string &w : s.warnings)       // codes:  may_be_incomplete, ...
            printf("WARNING %s: %s\n", w.c_str(), ikbt::warning_meaning(w).c_str());
        if (!s.exists)                  // degenerate_target, and nothing found
            continue;
        printf("q =");
        for (int j = 0; j < s.q.size(); ++j)
            printf(" %8.4f", s.q(j));
        printf("   %s=%7.4f  fk_error=%.2e  branch=%d  n=%d\n",
               CArm::KNOWN_VARIABLE, s.known_value,
               s.fk_error, s.branch, s.n_samples);
    }
    return 0;
}
```

Eight postures in 7 ms, `q0` among them (the fourth) to 1.8e-16:

```
q =   0.0393   0.9938  -0.5133   0.7176   0.6242  -0.3798   th_6=-0.3798  fk_error=5.55e-17  branch=1  n=256
q =   0.4343  -2.7163   1.0077   0.9286   3.0142   1.7259   th_6= 1.7259  fk_error=5.55e-17  branch=1  n=256
q =   0.4343   0.4253   2.1339   2.2130  -0.1273   1.7259   th_6= 1.7259  fk_error=1.57e-16  branch=0  n=256
q =   0.3500   0.6000  -0.4000   0.9000   0.2500  -0.7000   th_6=-0.7000  fk_error=1.76e-16  branch=1  n=256
...
```

Each `s` is an `ikbt::IKSolution` (3.1), the type every path returns, with `source` `"onevar"`.
`s.q` is a **complete** joint vector in `ONEVAR_JOINT_NAMES` order, with the assumed variable
already in its own chain position, so it goes straight into `CArm::fk()`. `s.branch` is the row of
the conditional closed form the root lies on, and several roots can share one.

### 2c. Hybrid (Raven-II) — two steps, on purpose

**The two steps are called Phase I and Phase II**, and the generated code uses those names:

- **Phase I**, `ikin_approx(T)` — the *derived* arm's closed form, evaluated at your goal pose. It
  returns its B rows, one per posture, a NaN row where that posture does not exist at `T`.
  **They are seeds, not answers:** each one puts the derived arm on the goal pose, and your arm is
  not the derived arm.
- **Phase II**, `refine_seed(T, q_seed)` — damped least squares against your TRUE arm's FK and
  Jacobian, starting from one seed. This is the call that returns an answer. (The file calls the
  one-seed version Phase IIa, and `refine_all(T)`, which runs it over every seed, Phase II.)

You call Phase I once and then Phase IIa on the seed you want, because the seed you pick is the
posture you get — elbow up or down, wrist flipped — and only you know which posture your robot
should be in.

```cpp
#include "CodeGen/Cpp/Raven-IICppCode/Raven-II.cpp"
#include <cstdio>

namespace Raven = ikbt::Raven_II;

int main()
{
    //  A pose we know the TRUE arm reaches: its own FK on a joint vector.
    //  d_3 is the insertion depth, in meters.
    Eigen::VectorXd q0(6);
    q0 << 0.30, 1.20, 0.050, 0.40, 0.60, -0.25;
    const Eigen::Matrix4d T = Raven::fk(q0);

    //  PHASE I -- seeds from the APPROXIMATE arm, B rows, NaN where a
    //  posture does not exist at T.  Not answers.
    const std::vector<Eigen::VectorXd> seeds = Raven::ikin_approx(T);
    printf("%zu rows\n", seeds.size());

    //  Pick the posture you want -- normally the seed nearest where the arm
    //  is now.  Here the arm is "now" at q0 plus a small offset.
    const Eigen::VectorXd q_now = q0 + Eigen::VectorXd::Constant(6, 0.05);
    int pick = -1;
    for (size_t i = 0; i < seeds.size(); ++i)
        if (seeds[i].allFinite() && (pick < 0 ||
                (seeds[i] - q_now).norm() < (seeds[pick] - q_now).norm()))
            pick = (int) i;
    if (pick < 0)
        return 1;
    printf("nearest seed: %d\n", pick);

    //  PHASE IIa -- correct it against the TRUE arm.
    const ikbt::IKSolution r = Raven::refine_seed(T, seeds[pick]);
    if (!r.warnings.empty()) {
        printf("%s\n", r.warnings[0].c_str());     // e.g. misses_target
        return 1;
    }
    for (int j = 0; j < r.q.size(); ++j)
        printf(" %s=%8.4f", Raven::HYBRID_JOINT_NAMES[j], r.q(j));
    printf("\n  %d iterations, fk_error %.3e\n", r.iterations, r.fk_error);
    return 0;
}
```

Which prints:

```
8 rows
nearest seed: 3
 th_1=  0.3000 th_2=  1.2000 d_3= 50.0000 th_4=  0.4000 th_5=  0.6000 th_6= -0.2500
  3 iterations, fk_error 9.479e-12
```

**A seed that has not been through Phase II does not put the real robot where you asked.** The
closed form belongs to a *displaced* arm (for Raven-II, the 13 mm wrist offset `a_5` zeroed, which
puts the derived arm's tool exactly 13 mm from the true arm's at every joint vector). `refine_all(T)` runs Phase
IIa over every seed at once; use it in a diagnostic, to learn which postures your true arm can
actually reach, and `refine_seed()` from then on.

### 2f. Redundant (Planar4R)

Planar4R has 4 revolute joints, but its hand moves in only 3 directions (x, y and the angle in the
plane), so every reachable end-effector-pose has a one-parameter family of joint-poses. IKBT made
`th_4` the free joint.

```cpp
#include "CodeGen/Cpp/Planar4RCppCode/Planar4R.cpp"
#include <cstdio>

namespace P4 = ikbt::Planar4R;

int main()
{
    //  A reachable end-effector-pose:  the arm's own FK at a joint-pose.
    Eigen::VectorXd q0(4);
    q0 << 0.3, 0.9, -0.5, 0.4;
    const Eigen::Matrix4d T = P4::fk(q0);

    const ikbt::IKFamily fam = P4::solve(T);      // the best joint-poses
    printf("%d optima, by %s;  free joint %s\n", (int) fam.optima.size(),
           fam.merit.c_str(), fam.free[0].c_str());
    for (const ikbt::IKSolution &s : fam.optima) {
        printf("q =");
        for (int j = 0; j < s.q.size(); ++j)
            printf(" %8.4f", s.q(j));
        printf("   psi=%7.4f  merit=%.4f  fk_error=%.1e  cond_Js=%.3g\n",
               s.psi(0), s.merit, s.fk_error, s.cond_Js);
    }

    //  Move along the self-motion:  J N = 0, so q + N dpsi keeps the hand still
    //  to first order.
    const Eigen::VectorXd q = fam.optima[0].q;
    const Eigen::MatrixXd N = P4::nullspace(q).N;            // 4 x 1
    const Eigen::VectorXd q1 = q + N * 0.01;
    printf("hand moved %.1e for a 0.01 rad step of %s\n",
           ikbt::pose_error(P4::fk(q1), T, P4::W_ROT).metric, P4::FREE_VARIABLES[0]);

    //  Joint limits (low, high per joint) change what is best.
    Eigen::MatrixXd lim(4, 2);
    lim << -1.0, 1.0,  -2.0, 2.0,  -2.0, 2.0,  -1.0, 1.0;
    const ikbt::IKFamily lf = P4::solve(T, lim);
    printf("with limits:  %d optima, best merit %.4f\n", (int) lf.optima.size(),
           lf.optima.empty() ? 0.0 : lf.optima[0].merit);
    return 0;
}
```

Both calls together take 5 ms:

```
2 optima, by manipulability;  free joint th_4
q =   0.2812   0.4509   0.4509  -0.0831   psi=-0.0831  merit=3.6649  fk_error=4.4e-16  cond_Js=40
q =   1.1831  -0.4509  -0.4509   0.8188   psi= 0.8188  merit=3.6649  fk_error=4.4e-16  cond_Js=34.5
hand moved 2.5e-04 for a 0.01 rad step of th_4
with limits:  2 optima, best merit 3.6649
```

`q0` is not among the answers, and should not be: it is one of infinitely many joint-poses that
reach `T`, and `solve()` returns the ones with the largest manipulability, one per separate piece of
the family (here elbow up and elbow down). The step along `N` moves the hand by 2.5e-4, which is
second order in the 0.01 rad step. These limits do not exclude either optimum, so the merit is
unchanged.

Each optimum is an `ikbt::IKSolution` (3.1) with `source` `"redundant"`; `psi` holds the free
joints' values, `merit` the number maximized, and `cond_Js` says how good a coordinate the free
joints are there (large near where the closed form breaks down). `fam` is an `ikbt::IKFamily`
(3.6). If you want to choose the free joints yourself, call `ikin_given(T, th_4)` directly and
reject non-finite rows, as on the one-variable path.

---

## 3. `Cpp_src/` — the shared library (SOURCE, hand-written)

**You do not need this section in order to use the generated code.** `<Robot>.cpp` includes what
it needs by itself, and sections 1 and 2 are enough to call it. Read on when you want to:

- know what the types in those signatures are — `Eigen::Matrix4d`, `Eigen::VectorXd`, `std::vector<Eigen::VectorXd>` (3.1);
- measure the distance between two poses yourself, with the same definition IKBT uses (3.2);
- read the members of `IKSolution` (3.1), what every path's entry point returns, or change the
  tolerances of the hybrid path's damped least squares (3.3) or the one-variable search (3.4);
- read how the symbolic path's `solve()` checks and repairs (3.5);
- read how a redundant arm's `solve()` searches the free joints (3.6).

`Cpp_src/` is six hand-written header files plus a vendored copy of Eigen — **not generated, and
one copy serves every robot**, so a fix in them reaches robots that were generated months ago.
Everything in them is `inline` or a template, so there is no library to build and nothing to link:
a generated file picks them up with a relative `#include` (`../../../Cpp_src/ikbt_types.h`, from
the robot's own directory), and that is the whole mechanism.


### 3.1 `ikbt_types.h` — the types, which are Eigen's

**There are no IKBT types.** Every signature spells out the Eigen type, so what you read is what
you get, and an answer goes straight into any Eigen code with no conversion:

| type | used for |
|---|---|
| `Eigen::Matrix4d` | an end-effector-pose, a homogeneous transform. `T(row, col)`; `T(0, 3)` is x |
| `Eigen::VectorXd` | one joint-pose. Dynamic size, so the shared numerics are not templated on DOF |
| `std::vector<Eigen::VectorXd>` | one joint-pose per branch. From `ikin()`, always `IK_NBRANCHES` rows, a NaN row where that branch does not exist |
| `ikbt::IKSolution` | one joint-solution-vector from any path's entry point, with how far to trust it (below) |
| `ikbt::Watch` | one degenerate condition that is near: `variable`, `form`, `condition`, `value` |
| `Eigen::MatrixXd` | a Jacobian (6 x NDOF) |
| `Eigen::Matrix3d` | a rotation |
| `Eigen::Matrix<double, 6, 1>` | a pose residual `[dp ; w_rot*theta*axis]` |

`ikbt::INF` (`std::numeric_limits<double>::infinity()`) is the one constant.

**`ikbt::IKSolution`**, what every path's entry point returns one of per joint-solution-vector:
`solve()` on the symbolic and one-variable paths, `refine_seed()` and `refine_all()` on the hybrid
path. Its members have the names of the keys of the python dicts those return, and
`ikbtfunctions/solution_keys.py` is the one table of both (a unit test holds this struct to it).
A member a path does not fill holds its unset value (NaN, -1, empty); the last column says which
paths fill it:

| member | type | meaning | filled by |
|---|---|---|---|
| `q` | `Eigen::VectorXd` | the joint-solution-vector, `JOINT_NAMES` order; NaN where undefined | all |
| `branch` | `int` | the row of the closed form it came from, 0 .. B-1 (one-variable: of the conditional closed form, which several roots can share; hybrid: of the derived arm's, -1 from `refine_seed()`; closest: the branch whose real part seeded it, -1 from `q_current` or the multistart) | all |
| `exists` | `bool` | false: this branch does not exist at T (an arccosine or arcsine out of range, a negative square root); `q` is all NaN | all |
| `undefined` | `std::vector<std::string>` | joints that are NaN because their formula is undefined at T (a division by zero, atan2(0, 0)) | symbolic |
| `source` | `std::string` | `"symbolic"` (the closed form's own value), `"repaired"`, `"onevar"`, `"hybrid"` or `"closest"` | all |
| `alternates` | `std::vector<IKSolution>` | repaired mode: further valid joint-solution-vectors seeded from this branch | symbolic |
| `fk_error` | `double` | `sqrt(‖dp‖² + (w_rot·θ)²)` between `fk(q)` and T; NaN if `q` has NaN. closest: the distance left, 0 where T is reachable | all |
| `cond_J` | `double` | `cond()` at `q` | all |
| `degenerate` | `bool` | a watch value of this branch is below `watch_tol`: the formula is at or near a degenerate condition (one-variable: the root was polished beside a break of the closed form, or T is near a degenerate condition of T alone) | symbolic, one-variable |
| `watch` | `std::vector<Watch>` | the degenerate conditions that are near (one-variable: the break it was polished beside, and any condition of T alone that T is near) | symbolic, one-variable |
| `warnings` | `std::vector<std::string>` | empty when clean; otherwise warning codes, each at most once, from `warning_codes()` (below) | all |
| `known_value` | `double` | the value of the assumed variable at this root | one-variable |
| `n_samples` | `int` | the grid resolution the search settled at | one-variable |
| `q_seed` | `Eigen::VectorXd` | the joint-pose damped least squares started from | hybrid, closest |
| `iterations` | `int` | damped-least-squares steps taken | hybrid, closest |

**Warning codes.** `IKSolution::warnings` holds only codes from one table, each at most once:
`warning_codes()` lists them with their meanings, the same table as `WARNING_CODES` in
`ikbtfunctions/solution_keys.py` (a unit test holds the two equal, and holds every code either
language emits to it). The codes and meanings are also in the USER_MANUAL (*Warning codes*),
where every report's *Calling the IK* section points. A code carries no numbers: the members behind it (`cond_J`, `fk_error`,
`watch`, `undefined`, `n_samples`) do.

| function | what it does |
|---|---|
| `const std::vector<std::pair<std::string, std::string>> &warning_codes()` | every code and its meaning |
| `std::string warning_meaning(const std::string &code)` | the meaning of one code; empty if it is not one |
| `void add_warning(IKSolution &s, const std::string &code)` | adds a code once; the one way generated code writes one |

| function | line | what it does |
|---|---|---|
| `Eigen::Matrix4d from_array(const double T[4][4])` | 116 | interop with a plain row-major C array |
| `void to_array(const Eigen::Matrix4d &M, double T[4][4])` | 126 | the other direction |
| `Eigen::MatrixXd jacobian_base(const Eigen::Matrix4d &T, const Eigen::MatrixXd &J66)` | 139 | `J_0 = blkdiag(R,R) . J_66` — the hand frame (frame N, the last DH frame) into the base frame. Here because every generated file includes this header, so it is callable whichever path wrote the file |

Line numbers are as of 2026-10-27 and will drift; the symbol names will not.

**What you get from Eigen, and no longer from IKBT.** The old hand-written helpers are gone,
because Eigen has them: `identity4()` is `Eigen::Matrix4d::Identity()`, `mat_mul(A, B)` is `A * B`, and
`all_finite(x)` is `x.allFinite()`. A few more that an application tends to want:

```cpp
(q1 - q2).norm()                       // distance between two postures
q1.isApprox(q2, 1e-9)                  // close enough?
T.inverse()                            // or, cheaper for a rigid transform:
Eigen::Isometry3d(T).inverse().matrix()
T.topLeftCorner<3, 3>()                // the rotation;  T.block<3, 1>(0, 3) is the position
```

Also defines `M_PI`, `M_PI_2`, `M_PI_4`, `M_E` if absent — they are POSIX, not ISO C++, and
`-std=c++17` (as against `-std=gnu++17`) can leave them undefined while sympy's printer emits them.
It stops the compile with a clear message under anything older than C++17 (section 6 says why).

### 3.2 `ikbt_pose_error.h` — how far apart are two poses

IKBT's one definition of "how far is this pose from the one I asked for", used by everything that
has to decide whether an answer is good enough. Both poses are 4x4 homogeneous transforms.

| symbol | line | meaning |
|---|---|---|
| `struct PoseError` | 35 | `Vec6 residual;` and `double metric;` |
| `double rotation_angle_axis(const Mat3 &Rerr, Eigen::Vector3d &axis)` | 51 | returns theta in `[0, pi]`, writes the unit axis |
| `PoseError pose_error(const Eigen::Matrix4d &T, const Eigen::Matrix4d &T_d, double w_rot)` | 81 | residual `e = [dp ; w_rot*theta*axis]` and metric `\|\|e\|\|`, its 2-norm |
| `Eigen::Matrix4d perturb_T(const Eigen::Matrix4d &T, std::mt19937 &rng, double eps)` | 107 | `T` rotated by `eps` radians about a random axis and moved `eps` in a random direction: where repaired mode (both paths) moves a target off a degenerate condition |

`w_rot` is a length per radian — it is what puts a position error and an orientation error in
comparable units. The generated code bakes in one value per robot as `W_ROT` / `ONEVAR_W_ROT`:
**L_reach**, half the arm stretched out (the sum of |a| and |d| over the constant DH cells), so a
radian costs one mean reach and the trade-off is the same, relative to its size, on a small arm
as on a large one. The tolerances relative to the arm (`accept_tol`, `polish_tol`) are multiples
of the same length.

**The residual and the metric are returned together because they must never be computed two
different ways.** The refinement step and the stopping test share one rotation parameterisation and
one weight, so they cannot disagree about which of two joint vectors is nearer the goal.

`rotation_angle_axis` uses `atan2` of the skew norm, **not** `arccos((tr-1)/2)` — and so it is not
`Eigen::AngleAxisd`, which uses the arccosine. `arccos` has an infinite derivative at `R = I`, so
1e-16 of rounding in the trace comes back as ~2.1e-8 radians — and *quantised*, which turns the
error curve near a root into a staircase that golden section cannot see past. If you write your
own pose error, do it this way.

### 3.3 `ikbt_dls.h` — damped least squares (for numerical part of hybrid method)

| symbol | line | meaning |
|---|---|---|
| `FkFn` | 53 | `std::function<Eigen::Matrix4d(const Eigen::VectorXd &)>` |
| `JacFn` | 54 | `std::function<Eigen::MatrixXd(const Eigen::VectorXd &)>` |
| `struct SolveResult` | 59 | `q`, `metric`, `iterations`, `converged`, `reason`, `history` |
| `SolveResult solve_numeric(...)` | 73 | the solver |

```cpp
SolveResult solve_numeric(const FkFn &fk, const JacFn &jac,
                          const Eigen::VectorXd &q0, const Eigen::Matrix4d &T_d,
                          double w_rot, double tol = 1e-9,
                          int max_iter = 100, double lam0 = 1e-3,
                          double lam_min = 1e-12, double lam_max = 1e12);
```

`dq = J'(JJ' + lam^2 I)^-1 e`. Levenberg-Marquardt: a step that improves the metric is accepted and
`lam` drops by 3; one that does not is rejected and `lam` rises by 3 (by 10 for a singular solve).
The 6x6 system is solved with Eigen's `partialPivLu()` — LU with partial pivoting, the same
factorisation as numpy's `np.linalg.solve` — because `--dls` pins this against the python
iteration for iteration. A singular system is a **rejected step**, not an error: that is what the
damping is for.

- **`converged` means `metric <= tol`.** `SolveResult` is the solver's own record; the generated
  `refine_seed()` turns it into an `IKSolution`, and its `reason` into the warning of a
  refinement that did not converge.

- `reason` is one of `"converged"`, `"stationary"`, `"max_iter"`, `"lam_max"`. **`"stationary"`
  is an answer**: the target is out of reach, the gradient `J'e` is zero (relative to
  `‖J‖ ‖e‖`, below `STATIONARY_REL` = 1e-8, or below `STATIONARY_FLOOR` = 1e-6 once no step
  improves), and `metric` is the distance left. `"lam_max"` means no step improves and the
  gradient is not zero.
- `history` is the metric after every accepted step.
- **Solution search stays in the basin of its seed.** That is why `refine_seed()` takes a seed rather than
  choosing one: the branches are different *postures*, and which you want depends on obstacles,
  joint limits and where the arm is now — none of which IKBT knows. 
 

**The Jacobian must be expressed in the hand frame** (frame N, the last DH frame),   IKBT already computes and stores it as `J66`;
`solve_numeric()` rotates it into the base frame (J06) with `jacobian_base()`, from `ikbt_types.h`.
The generated `jacobian()` returns J66 on every path, and `jacobian_base(fk(q), jacobian(q))` gives
J06 in any robot's file.

### 3.4 `ikbt_search.h` — the 1-D search behind the one-variable method

Generic, and written once for all robots. The generated `solve()` hands it two callbacks — "what
does the closed form give at this value of the assumed variable" and "how wrong is each of those
answers" — and a `PolishConfig` (the closed form's watch values and the true arm's `fk()` and
`jacobian()`), and it returns every value that reaches the goal pose. **You call `solve()`, not
this.** `SearchRoot` is what it hands `solve()`, which turns each into an `IKSolution` (3.1), and
`SearchConfig` configures it; the rest is here for diagnosis.

**Types**

| symbol | line | meaning |
|---|---|---|
| `struct SearchRoot` | 88 | `Eigen::VectorXd q`, `double known_value`, `int branch`, `double error`, `int n_samples`, `bool settled`, `int polished` (the watch value whose break it was polished beside, or -1), `bool repaired` (found by `onevar_repair()`) |
| `struct SearchConfig` | 100 | `lo`, `hi`, `periodic`, `n_samples`, `max_samples`, `accept_tol`, `dedup_tol`, `refine_iters`, `revolute` — defaults `[-pi, pi]`, periodic, 128, 4096, 1e-6, 1e-6, 80, none. Joints marked `revolute` are compared modulo 2π when de-duplicating |
| `BranchesFn` | 119 | `std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &, double)>` — "what does the closed form give at this value" |
| `ErrorsFn` | 120 | `std::function<std::vector<double>(const Eigen::Matrix4d &, double)>` — "how wrong is each branch there" |
| `ErrorCache` | 121 | `std::map<double, std::vector<double>>` — memo keyed on the sample value |
| `struct GivenWatch` | 528 | the buffer the generated `watch_given()` writes into; the guards `den_w`, `atan2_w`, … are overloaded on it, with a denominator's value **signed** |
| `WatchFn` | 571 | `std::function<std::vector<std::vector<double>>(const Eigen::Matrix4d &, double)>` — the watch values of each branch at one value |
| `struct PolishConfig` | 575 | what locate-seed-polish needs: `watch`, `forms`, `slots`, `fk`, `jac`, `w_rot`, the polish tolerances and budgets, `revolute`, `known_index`. Without a `watch` the mechanism is off |

**The entry point**

| function | line |
|---|---|
| `std::vector<SearchRoot> onevar_solve(const Eigen::Matrix4d &T, const BranchesFn &, const ErrorsFn &, const SearchConfig &, const PolishConfig *pc = nullptr)` | 875 |

Climbs a **doubling ladder** — scan at `n_samples`, then 2n, 4n — and returns as soon as two
successive resolutions agree about the whole set of postures, or when doubling would pass
`max_samples`. Each returned root carries the resolution it settled at in `n_samples`, and
**`settled` false means the answer was still changing** (the generated `solve()` turns that into a
warning). Roots returned there are still *sound* (each reaches `T` to within `accept_tol`) but
their completeness is unproven.

An empty result means no solution was found, which is not quite "unreachable".



**The algorithmic steps** (called by `onevar_solve`, useful for plotting or diagnosis)

| function | line | what it does |
|---|---|---|
| `sample_values(cfg, n)` | 134 | n ascending values. `lo + span*(k/n)`, not an accumulated step, so a doubling re-uses the coarse grid's cached values *exactly* |
| `wrap_value(t, cfg)` | 147 | back into `[lo, hi)` on a periodic domain |
| `cached_errors(T, v, cache, errors)` | 163 | `errors()`, with the result cached against the value |
| `error_of(T, t, b, cache, errors, cfg)` | 174 | one branch's error at one value; `INF` past the end of the branch list |
| `scan_curves(T, n, cache, errors, cfg, values, curves)` | 193 | `curves[branch][i]`. **Gives every real sample two neighbours** — a wrap on a periodic domain, one extra step past each end on a finite one — without which a root at either end is never bracketed |
| `golden(f, a, b, iters, fx, xtol)` | 248 | golden section. Not a derivative method: near a solution the error is a V, not a parabola |
| `local_minima(curve)` | 288 | indices where the curve dips. A neighbour of `INF` is allowed and is often exactly where a solution is |
| `max_abs_diff(a, b)` | 301 | `INF` on a size mismatch |
| `posture_diff(a, b, cfg)` | 314 | the same, revolute joints modulo 2π |
| `dedup(found, cfg)` | 334 | one entry per posture, keeping the most accurate |
| `roots_in(...)` | 356 | bracket every dip in one branch's curve and refine it. **Accepted only if it reaches `accept_tol`** — a minimum that stops above it is a feature of the curve, not a solution |
| `hunt_near(...)` | 393 | the **twin hunt**: re-scan one grid step around each root at 16x, three rounds |
| `domain_edges(curve)` | 444 | adjacent finite/infinite pairs |
| `hunt_edges(...)` | 456 | the **domain-edge probe**: bisect to the edge, then walk inward in halving steps |
| `watch_breaks(...)` | 619 | **locate**: a denominator's sign change on the grid, bisected; an atan2's hypot dipping to zero, golden-sectioned |
| `polish_one(...)` | 693 | **polish** one seed with `solve_numeric()` on the true arm; finished from the wrapped joints; kept only if it converges to `polish_accept` |
| `polish_near(...)` | 730 | **seed**: every `seed_stride`-th sample of a halving ladder either side of a break, and the ladder's error minima |
| `polish_breaks(...)` | 775 | the roots beside every break of one branch; breaks located once per target and polished once |
| `solve_at(T, n, ...)` | 815 | every root at ONE resolution — grid, edges, breaks, then twins |
| `same_postures(a, b, cfg)` | 846 | the ladder's stopping test |
| `onevar_repair(T, own, ...)` | 912 | **repaired mode**, near a degenerate condition of T alone: the search again at a target moved `perturb` off T, every root (and `own`) polished back onto T, `repaired` true |

**Why four algorithms and not one.** Roots hide in four ways and each algorithm finds cases the
others cannot. The ladder is the general one and is *not* proof — two successive grids can step over
the same pair. The twin hunt catches close pairs (e.g. C-Arm has roots 0.045 rad apart against a 0.049
sample spacing). The edge probe catches spikes narrower than any affordable grid: approaching from
inside, the curve *rises* first, so the nearest sample is a local maximum and the ordinary scan
never brackets it at any resolution. C-Arm with `th_2` assumed has roots within 1e-3 of `th_2 = ±pi/2`,
in a spike of slope 1000. And locate-seed-polish catches a root beside a **pole**, which stays finite
at every sample so the edge probe never fires: C-Arm with `th_6` assumed has 1/cos(th_2) in its
closed form, and before this mechanism the search missed the generating joint-pose at 12 of 25
targets with th_2 1e-3 from ±π/2; now at none, down to 1e-9.

---

### 3.5 `ikbt_checked.h` — checked and repaired modes (symbolic path)

`checked_solve(const CheckedArm &arm, const Eigen::Matrix4d &T, bool repair)` is what a robot's
`solve()` calls. It is the C++ twin of the generated python `IK_checked<Robot>.py`, function for
function, and everything robot-specific comes in through the `CheckedArm` the robot file fills
(`checked_arm()`): its guarded closed form `ikin_dc()`, `fk()`, `jacobian()`, `cond()`, the watch
table and the tolerances (`accept_tol` = 1e-6 L, `watch_tol` = 1e-8).

**The guards** are here too: `den_w`, `atan2_w`, `acos_w`, `asin_w`, `sqrt_w`. The robot's
`ikin_dc()` is `ikin()` with every form that can degenerate passed through one of them. Each
computes its function and records a WATCH VALUE, its distance from the degenerate condition, in a
`WatchBuf`; an exact zero gives NaN (the joint is `undefined`) where `ikin()` gives atan2(0, 0) = 0
or `inf`. `x / den_w(D)` returns `D` itself, so `ikin_dc()` does exactly the division `ikin()` does
and the two agree to the last bit.

**`checked_closest(arm, T, q_current, multistart)`** is what a robot's `closest()` calls (2e).
It seeds `solve_numeric()` from the real parts of the arm's `ikin_complex()` (handed in as
`rows_re`), one slot per branch, budget `closest_iter` = 1000 steps, then from `q_current` and
the multistart. `ikin_complex()` is `ikin_dc()` in `std::complex<double>`, with the guards
replaced by `den_c`, `atan2_c`, `acos_c`, `asin_c`, `sqrt_c`: no watch value, and no NaN for an
argument outside the real domain.

**Repair is perturb-and-polish.** Seeds come from the closed form at T, at three targets moved
1e-7 off T, and at targets around each vector found; each is polished by `solve_numeric()` on the
true arm and kept only if it passes the FK check. A polished vector goes back to the slot of the
branch that seeded it; further ones go into that slot's `alternates`. The random numbers restart
at seed 0 on every call, so a call is deterministic. They are not python's numbers, so the two
languages' repaired modes agree in what they find, not bit for bit; checked mode agrees value for
value (`cpp_closed_loop_check --degenerate`).

### 3.6 `ikbt_redundant.h` — the search over a redundant arm's free joints

The C++ twin of `output_redundant_python.REDUNDANT_CORE`, step for step: sample the free joints on
a grid (256 values for one free joint, 64 x 64 for two), keep the samples where a branch of
`ikin_given()` exists and reproduces `T`, split them into connected pieces per branch, climb the
merit from the best sample of each piece by compass search, and drop duplicates. Every point the
climb visits is an exact answer. **You call the robot's `solve()`, not this.**

| symbol | line | meaning |
|---|---|---|
| `struct IKFamily` | 55 | what `solve()` returns, the python family dict member for key: `source` (`"redundant"`), `m`, `kr`, `free`, `merit` (`"manipulability"` or `"manipulability x joint limits"`), `optima` (`std::vector<IKSolution>`, best merit first), `warnings` |
| `PsiBranchesFn` | 68 | `std::function<std::vector<Eigen::VectorXd>(const Eigen::Matrix4d &, const Eigen::VectorXd &psi)>` — every branch at the free-joint values `psi` |
| `MeritFn` | 71 | `std::function<double(const Eigen::VectorXd &)>` — the number to maximize |
| `struct RedundantConfig` | 74 | `lo`, `hi`, `periodic` (one per free joint), `n_grid`, `accept_tol`, `w_rot`, `revolute` (one per joint), `dedup_tol` |
| `struct FamilyPoint` | 86 | one optimum as the search keeps it: `q`, `branch`, `psi`, `merit`, `fk_error` |
| `search_family(T, branches, fk, merit, cfg, int *n_feasible = nullptr)` | 242 | the search; returns the optima, best first |
| `struct NullspaceInfo`, `nullspace_of(J, m_rank, free_index)` | 377, 384 | from a Jacobian with its rotation rows scaled by `w_rot`: `N` (NDOF x kr, J N = 0, NaN where the free joints are not a usable coordinate), `cond_J`, `cond_Js`, `manipulability` |
| `manipulability_merit(J, m_rank, q, limits, revolute, beta)` | 435 | the product of the m singular values, times a joint-limit merit when `limits` (NDOF x 2) is not empty |
| `wrap_from(q, low, revolute)` | 213 | each revolute joint moved by whole turns into [low, low + 2π) |

The python twin uses python's `%`, whose result has the sign of the divisor; `py_mod()` (97) does
the same, so the wrap of a periodic free joint gives the same double in both languages.

## 4. What is inside `<Robot>.cpp`

Every name below is in `namespace ikbt::<Robot>`, and the subsections follow the order the file
itself declares things in.

**Read 4.0, then the ONE subsection that matches your `SOLUTION_PATH`.** 4.0 is in every robot file
whatever the path; 4.1, 4.2, 4.3 and 4.4 are mutually exclusive, and your file has exactly one of them.

### 4.0 For all solution methods

| symbol | what it is |
|---|---|
| `const char* const SOLUTION_PATH` | `"symbolic"`, `"onevar"`, `"hybrid"` or `"redundant"` — which path produced this file |
| `Eigen::Matrix4d fk(const Eigen::VectorXd &q)` | q -> 4x4 transform of the hand frame (frame N) in the base frame |
| `Eigen::MatrixXd jacobian(const Eigen::VectorXd &q)` | q -> 6 x NDOF Jacobian **expressed in the hand frame** (frame N) |
| `double cond(const Eigen::VectorXd &q)` | the condition number of the base-frame Jacobian, rotation rows scaled by `w_rot` = L_reach, so it does not change with the arm's size. `INF` where the arm is singular |
| `FK_JOINT_NAMES[]`, `N_FK_JOINT_NAMES`, `NDOF` | the DH **chain** order a `q` must be in |
 

Only the first `NDOF` columns of the Jacobian are emitted. `J66` is stored 6x6 for every robot and
the surplus columns of an arm with less than 6DOF are **not** zero.

### 4.1 `SOLUTION_PATH == "symbolic"`

| symbol | what it is |
|---|---|
| `std::vector<Eigen::VectorXd> ikin(const Eigen::Matrix4d &T)` | symbolic mode, the closed form. **`IK_NBRANCHES` rows, row b is branch b, NaN where that branch does not exist at `T`** |
| `std::vector<IKSolution> solve(const Eigen::Matrix4d &T, bool repair = false)` | checked mode, and with `repair = true` repaired mode (2d, 3.5) |
| `std::vector<IKSolution> closest(const Eigen::Matrix4d &T, const Eigen::VectorXd &q_current = {}, int multistart = -1)` | for a T the arm cannot reach: the vectors whose FK comes nearest T (2e, 3.5). `multistart = -1` is the arm's default, 32 |
| `int ikin_array(double T[4][4], double sol[IK_NBRANCHES][IK_NJOINTS])` | a plain C-array interface, for callers holding a `double[4][4]`. Fills every row, NaN rows included; returns 1 if any row is finite, 0 if none |
| `std::vector<Eigen::VectorXd> ikin_dc(const Eigen::Matrix4d &T, WatchBuf &w)` | the guarded copy of the closed form that `solve()` runs |
| `std::vector<Eigen::VectorXd> ikin_complex(const Eigen::Matrix4d &T, WatchBuf &w)` | the same in complex arithmetic, real parts returned: the seeds `closest()` starts from |
| `const CheckedArm &checked_arm()`, `watches()` | this robot, as `ikbt_checked.h` needs it, and its table of watch values |
| `JOINT_NAMES[]`, `N_JOINT_NAMES` | the order of a returned row: which joint sits at each position |
| `AUX_NAMES[]`, `N_AUX_NAMES` | sum-of-angle intermediates: computed, **not returned** |
| `IK_NJOINTS`, `IK_NBRANCHES` | the row length, and the number of rows every call returns |
| link lengths (`a_2`, `d_4`, …) | baked in as `const double` from the robot's `pvals` |

**A returned row goes straight back into `fk()`.** `JOINT_NAMES` (the order of a returned row) and
`FK_JOINT_NAMES` (the order `fk()` wants) are generated separately, but they are identical for
every robot in the repo, which is what lets the round-trip check in 2a be written the way it is.

**Every row stays in place, NaN and all.** Row b is branch b at every pose, in both languages, so
a caller can index branches by position; a non-finite row is a branch that does not exist at this
pose, and you skip it with `.allFinite()`.

**`ikin_array`, not `ikin`.** The fixed-array wrapper has a name of its own so that `ikin` means
exactly one function.

**If you see `XXXXX` where a link length should be, that is deliberate** — the robot has a
parameter with no `pvals` entry, and the generator makes `g++` name the line rather than let a
missing length be silently defaulted.

### 4.2 `SOLUTION_PATH == "onevar"`

The closed form solves every *other* joint given a value for one assumed variable; `solve()`
searches for the values that are right.

| symbol | what it is |
|---|---|
| `std::vector<IKSolution> solve(const Eigen::Matrix4d &T, bool repair = false, int n_samples = N_SAMPLES)` | **the entry point.** Every joint-solution-vector that reaches `T`, with `known_value` and `n_samples` set, revolute joints in [-π, π). A root polished beside a pole of the closed form has `degenerate` true and the break in `watch`. Near a degenerate condition of T alone (`watch_target()`) every solution has `degenerate_target` in `warnings` and the condition in `watch`, and where none was found the vector holds one solution with `exists` false saying so. With `repair` true, there, the search runs again at a target moved `PERTURB` (1e-7) off the condition and its roots are polished back onto `T`, `source` `"repaired"` |
| `std::vector<Eigen::VectorXd> ikin_given(const Eigen::Matrix4d &T, double <known>)` | the conditional closed form. The assumed value is an **argument**, not a constant |
| `int ikin_array_given(double T[4][4], double sol[][], double <known>)` | fixed-array interface |
| `void error_curves(const Eigen::Matrix4d &T, int n, std::vector<double> &values, std::vector<std::vector<double>> &curves)` | the raw scan at ONE resolution — for plotting, and for understanding a pose that comes back empty |
| `std::vector<Eigen::VectorXd> branches_at(const Eigen::Matrix4d &T, double value)` | the `BranchesFn`. Every branch at one assumed value |
| `std::vector<double> errors(const Eigen::Matrix4d &T, double value)` | the `ErrorsFn`. `INF` where a branch is undefined |
| `SearchConfig search_config(int n_samples = N_SAMPLES)` | the baked-in config |
| `std::vector<std::vector<double>> watch_given(const Eigen::Matrix4d &T, double <known>)` | the closed form's watch values at one assumed value, one list per branch (`watch_slots()`), with their table: `watch_forms()`, `watch_variables()`, `watch_conditions()`, `watch_scale()` |
| `const std::vector<int> &watch_target()` | the watch values that do not move with the assumed variable: degenerate conditions of T alone, which `solve()` reads at `TARGET_PROBES` values and warns about below `WATCH_TOL` |
| `const PolishConfig &polish_config()` | what the search's locate-seed-polish step needs from this robot |
| `ROBOT`, `KNOWN_VARIABLE`, `COND_KNOWN_VARIABLE` | the robot, and which variable was assumed known |
| `ONEVAR_JOINT_NAMES[]`, `ONEVAR_NDOF` | the order of `IKSolution::q` |
| `SEARCH_LO`, `SEARCH_HI`, `PERIODIC`, `N_SAMPLES`, `MAX_SAMPLES`, `ACCEPT_TOL`, `DEDUP_TOL`, `WATCH_TOL`, `TARGET_PROBES`, `ONEVAR_W_ROT` | the search parameters |

Two things to know about `ikin_given()`:

- **It keeps every row in place, NaN and all**, as `ikin()` does on the symbolic path:
  `solve()` calls `ikin_given()` at hundreds of values and builds one error curve per branch,
  indexed by position. If you call it directly, test each row with `.allFinite()` yourself.
- **`ikin_given`, never `ikin`.** The plain name means an *unconditional* inverse kinematics for the
  robot, and these equations are exact only where the assumed value is right. (The generated python
  says the same thing with a file name: `IK_conditional<Robot>.py`, never `IK_equations<Robot>.py`.)

Nothing about the robot is approximated on this path — the DH table, the FK and the equations are
the true arm's — so what `solve()` returns is exact.


### 4.3 `SOLUTION_PATH == "hybrid"`

**Two arms share the namespace, and the function names are what tell them apart.** Your real robot
— the true arm — owns the plain names `fk()`, `jacobian()`, `refine_seed()`. The derived arm's
functions carry its name: for Raven-II, `fk_Raven_II_a_5_0()` rather than `fk()`. So calling the
derived arm is something you have to do on purpose. In the table below, **`<D>` stands for the
derived arm's name**, which is in `APPROXIMATE_ARM`.

| symbol | what it is |
|---|---|
| `std::vector<Eigen::VectorXd> ikin_approx(const Eigen::Matrix4d &T)` | **PHASE I** — seeds from the approximate arm: its `IK_NBRANCHES` rows, a NaN row where that posture does not exist at `T` |
| `IKSolution refine_seed(const Eigen::Matrix4d &T, const Eigen::VectorXd &q_seed, double tol = REFINE_TOL, int max_iter = 100)` | **PHASE IIa** — the operational call. DLS against the **true** arm; `branch` -1, `q_seed` and `iterations` set, a warning if `fk_error > tol` |
| `std::vector<IKSolution> refine_all(const Eigen::Matrix4d &T, double tol = REFINE_TOL, int max_iter = 100)` | **PHASE II** — Phase IIa over every row of `ikin_approx(T)`, entry b with `branch` b; a NaN row gives `exists` false |
| `TRUE_ROBOT`, `APPROXIMATE_ARM`, `DH_CHANGES` | which arm is which, and what was changed |
| `HYBRID_JOINT_NAMES[]`, `NDOF` | the order of `q_seed` and of `q` |
| `W_ROT`, `REFINE_TOL` | the metric weight; Phase II's convergence tolerance (1e-9) |
| `ikin_<D>(const Eigen::Matrix4d &T)`, `ikin_array_<D>(...)` | the **derived** arm's closed form |
| `fk_<D>(q)`, `FK_JOINT_NAMES_<D>[]`, `NDOF_<D>` | the **derived** arm's forward kinematics. No Jacobian: nothing wants one for it |
| `JOINT_NAMES[]`, `AUX_NAMES[]`, `IK_NJOINTS`, `IK_NBRANCHES` | the row order and sizes of the derived arm's closed form |

**Phase IIa takes a seed, not an index.** The branches are different *postures* — elbow up or down,
wrist flipped — and which you want depends on external factors such as 
obstacles, joint limits and where the arm is now.
None of that is known here, and damped least squares should stay in the basin of the seed it is
given, so the choice of seed *is* the choice of posture. Folding the two calls into one would pick
a posture on your behalf from information IKBT does not have.
 

### 4.4 `SOLUTION_PATH == "redundant"`

The closed form gives every joint in terms of the free joints, and holds at every value of them
where a branch exists; `solve()` chooses the values.

| symbol | what it is |
|---|---|
| `IKFamily solve(const Eigen::Matrix4d &T, const Eigen::MatrixXd &limits = Eigen::MatrixXd(), int n_grid = N_GRID)` | **the entry point.** The joint-poses that reach `T` with the best merit, one per distinct optimum, in `optima`. `limits` is NDOF x 2 (low, high per joint, chain order); empty means none. Revolute joints come back in [-π, π), or with limits at the turn that starts at the low limit. `optima` is empty when no sample reached `T` |
| `std::vector<Eigen::VectorXd> ikin_given(const Eigen::Matrix4d &T, double <free>, ...)` | the closed form, one argument per free joint, every row in place, NaN and all |
| `int ikin_array_given(double T[4][4], double sol[][], double <free>, ...)` | fixed-array interface |
| `NullspaceInfo nullspace(const Eigen::VectorXd &q)` | `N` (moving the free joints by dψ and the rest by N dψ keeps the hand still), `cond_J`, `cond_Js`, `manipulability` |
| `double merit(const Eigen::VectorXd &q, const Eigen::MatrixXd &limits = Eigen::MatrixXd())` | what `solve()` maximizes |
| `std::vector<Eigen::VectorXd> branches_at(const Eigen::Matrix4d &T, const Eigen::VectorXd &psi)` | the `PsiBranchesFn`: `ikin_given()` with the free joints in a vector |
| `Eigen::MatrixXd scaled_jacobian(const Eigen::VectorXd &q)` | `jacobian(q)` with the rotation rows times `W_ROT` |
| `RedundantConfig redundant_config(int n_grid = N_GRID)` | the baked-in config |
| `ROBOT`, `REDUNDANT_JOINT_NAMES[]`, `FREE_VARIABLES[]`, `N_FREE_VARIABLES`, `FREE_INDEX[]`, `M_RANK`, `REVOLUTE[]`, `COND_FREE_VARIABLES[]` | the robot, the order of `q`, which joints are free and where, the Jacobian's rank |
| `W_ROT`, `SEARCH_LO[]`, `SEARCH_HI[]`, `PERIODIC[]`, `N_GRID`, `ACCEPT_TOL`, `DEDUP_TOL`, `SINGULAR_COND`, `BETA` | the search parameters, the same values as the python module's |

A **prismatic** free joint (RailPanda8's rail `d_1`) has no travel in the DH table, so its
`SEARCH_LO`/`SEARCH_HI` are a guess, the arm's own lengths. Edit them to the real travel.

---

## 5. Things worth knowing before you debug something

**An out-of-domain arccosine is normal, even on a reachable pose.** "Reachable" means at least one
joint vector exists, not that every enumerated branch exists. IKBT does not discard spurious
branches; a posture can fail to exist at a pose the arm reaches. It is data, not a fault.

**A NaN in a returned joint value is not a bug — it is that branch saying it does not exist.**
`acos`, `asin` and `sqrt` all return NaN when their argument leaves their domain, and all three
mean the same thing when they do: *this branch has no solution at this pose*. The row stays in
place with NaN in it. (The generated python gets the same NaN via `acos_dc`/`asin_dc`/`sqrt_dc`;
`scripts/cpp_expr_check` checks case by case that the two languages agree about which cases those
are.)

**At a degenerate condition `ikin()` gives what the formula gives** — atan2(0, 0) = 0, or `inf`
from a division by zero, either of which can come out as a finite, wrong angle. `solve()` is what
catches that: its guards turn an exact zero into NaN and list the joint in `undefined`, its watch
values flag a near one, and `solve(T, true)` repairs it.

**`#ifdef IKBT_MAIN` is the C++ spelling of `if __name__ == "__main__":`.** Every robot file has one
self-test behind it, and exactly one. Build it with

```
g++ -std=c++17 -O2 -DIKBT_MAIN CodeGen/Cpp/PumaCppCode/Puma.cpp -o ik_test -lm && ./ik_test
```

`main()` has to be at global scope, so it sits outside both namespaces and reaches back in with
`using namespace ikbt::<Robot>;`. Omitting `-DIKBT_MAIN` is how a robot file can be linked into your
application program without a stray `main()`. 

**Five robots return some rows that do not reach T** — DZhang, Mackler13, MiniDD, Panda,
Parkman13. The defect is the solver's, not the generator's: branches `disambiguate` could not
resolve stay in the solution, and they are spurious at every target. Python returns the same rows.
`ikin()` cannot tell them apart; `solve(T)` can: a spurious row's `IKSolution` has q all NaN, a
large `fk_error` and the warning `misses_target`. If you are working with one of these, call `solve()`.

---

## 6. Build and directory rules
It is a design decision to make the compilation process as simple as possible for the user:

```
g++ -std=c++17 -O2 <file>.cpp -o <exe> -lm
```

**C++17, the standard library, and Eigen — which ships with IKBT.** No Boost, no build system, no
`-I`, nothing to install. Eigen is header-only, so it adds no link step, and a copy of
**Eigen 3.4.0** is vendored in `Cpp_src/third_party/eigen3/` (version, source and checksum in
`VENDORED.md` there). The rule is the same one that says a generated python module stands on numpy
alone: a generated artifact must not make you install anything.

**Why Eigen.** The generator itself needs very little linear algebra, so it used to carry its own
minimal types. But an application does need it, and those types would have meant rewriting a
library one function at a time. With Eigen's types, what IKBT returns is what the rest of a
robotics C++ program already uses.

**Why C++17.** `Eigen::Matrix4d` is a fixed-size Eigen type. Under C++11/14 a fixed-size Eigen type inside a
`std::vector` or a struct needs `Eigen::aligned_allocator` and `EIGEN_MAKE_ALIGNED_OPERATOR_NEW`,
or it can crash on an unaligned load. C++17's aligned `operator new` makes that problem go away
entirely. `ikbt_types.h` refuses to compile under anything older and says why.

**Already using Eigen? Then IKBT uses yours, automatically.** A program must contain one Eigen,
not two, so `ikbt_types.h` picks, in order:

| condition | Eigen used |
|---|---|
| `IKBT_VENDORED_EIGEN` defined | the vendored copy, regardless |
| `IKBT_SYSTEM_EIGEN` defined | `<Eigen/Dense>` from your include path |
| Eigen already included (`EIGEN_WORLD_VERSION` defined) | `<Eigen/Dense>` — the one you included |
| `__has_include(<Eigen/Dense>)` — your build put Eigen on the include path | `<Eigen/Dense>` |
| otherwise | the vendored copy |

A distribution's Eigen lives in `/usr/include/eigen3/`, which is not on the default include path,
so a bare `g++ -std=c++17 Robot.cpp` still gets the vendored copy; any build that sets Eigen up
(ROS, CMake's `find_package(Eigen3)`, `-I/usr/include/eigen3`) gets its own. Eigen 3.3 or newer
is required, and checked.

**ROS.** ROS has no matrix types of its own: messages are a wire format, and the math is done in
Eigen. `tf2_eigen` converts both ways, so a `geometry_msgs::msg::Transform` reaches `ikin()` as

```cpp
#include <tf2_eigen/tf2_eigen.hpp>
Eigen::Matrix4d T = tf2::transformToEigen(msg).matrix();
auto postures = ikbt::Puma::ikin(T);
```

and MoveIt's `Eigen::Isometry3d` the same way, by `.matrix()`. Nothing in IKBT depends on ROS.

**Compile time is one to two seconds per robot file** with `-c`, a little more with `main` and
linking, almost all of it Eigen's headers, and paid once per translation unit that includes a
robot file.

**Eigen's own range checks are on** unless you define `NDEBUG`: an out-of-range `T(4, 0)` aborts
with a message instead of reading garbage. Add `-DNDEBUG` for a release build.

**Nothing needs `-I` because `#include "..."` resolves against the including file's own directory.**
`Cpp_src/` is reached by a path relative to the generated file (`../../../Cpp_src/...`, computed with
`os.path.relpath`, not spelled out), the headers' own `#include "ikbt_*.h"` lines find each other
as siblings inside `Cpp_src/`, and `ikbt_types.h` reaches `third_party/eigen3/Eigen/Dense` the same
way. Eigen's own headers include each other relatively too.

**A robot's directory must keep its position relative to `Cpp_src/`.** To build it somewhere else,
carry `Cpp_src/` along at the same depth, or you can modify the include statements to fit  your 
own project code layout.

### Two robots in one program
It is possible to include more than one robot in a code project:

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"
#include "CodeGen/Cpp/WristCppCode/Wrist.cpp"

ikbt::Puma::ikin(T1);
ikbt::Wrist::ikin(T2);
```

**The namespace is what makes it work.** Every name a robot file defines is inside
`ikbt::<Robot>`, so `ikbt::Puma::ikin` and `ikbt::Stanford::ikin` are two different functions and
two arms of equal DOF cannot collide at link time. Without the namespaces the linker would say
`multiple definition of ikin(...)`.

**`CodeGen/` is gitignored.** A working copy can be arbitrarily far behind its own source. If a
number looks wrong, regenerate before you debug.

---

## 7. Where each of these comes from

Each python generator function below has one C++ counterpart written from it. The python side is
the specification, and the checks listed at the end of this section are what make that more than a
claim.

**The pairing is function to function, not file to file.** Python writes one module per generated
artifact, because a module is what you import; C++ writes one file per robot, because that is what
you compile. So each C++ function below produces a *section* of `<Robot>.cpp`, and
`output_cpp_robot.py` assembles the file around them.

| python | C++ | emits |
|---|---|---|
| `output_python.output_python_code()` | `output_cpp.output_cpp_code()` | `ikin()` / `ikin_given()` |
| `output_numeric_common.write_fk_module()` | `output_cpp_common.fk_body_cpp()` | `fk()` / `jacobian()` / `cond()` |
| `output_checked_python.write_checked_module()` | `output_cpp_checked.write_checked_cpp()` | `ikin_dc()` / `solve()` |
| `output_hybrid_python.write_hybrid_top()` | `output_cpp_hybrid.write_hybrid_top_cpp()` | `ikin_approx()` / `refine_seed()` |
| `output_onevar_python.write_onevar_top()` | `output_cpp_onevar.write_onevar_top_cpp()` | `solve()` |
| `output_redundant_python.write_redundant_top()` | `output_cpp_redundant.write_redundant_top_cpp()` | `solve()` / `nullspace()` / `merit()` |
| — | `output_cpp_robot.py` | the file around them |
| `output_numeric_common.expr_py()` (`sp.pycode`) | `output_cpp_common.expr_cpp()` (`sp.cxxcode`) | one expression |
| `numeric_ik.solve_numeric()` / `DLS_CORE` | `Cpp_src/ikbt_dls.h` | — (source, not generated) |
| `output_numeric_common.POSE_ERROR_CORE` | `Cpp_src/ikbt_pose_error.h` | — |
| `output_onevar_python.SEARCH_CORE` | `Cpp_src/ikbt_search.h` | — |
| `output_checked_python.GUARDS` / `SOLVE_CORE` | `Cpp_src/ikbt_checked.h` | — |
| `output_redundant_python.REDUNDANT_CORE` | `Cpp_src/ikbt_redundant.h` | — |

`output_cpp_common.write_fk_module_cpp()` still writes a standalone `FK_numeric<R>.h`, for the three
callers that want FK on its own: `fkOnly.py`, and the `--fk` and `--dls` probes below. Its names stay
suffixed (`fk_<R>`), because a bare header has no robot namespace to sit in.

The last five rows are copies, and a copy is a liability, so they are pinned:

```bash
python3 -m scripts.cpp_expr_check                  # do the two expression printers agree?
python3 -m scripts.cpp_closed_loop_check --keep    # is the generated C++ correct, and does it match python?
python3 -m scripts.cpp_closed_loop_check --all --compile-only
python3 -m scripts.cpp_closed_loop_check --fk Puma        # FK/Jacobian, elementwise vs python
python3 -m scripts.cpp_closed_loop_check --dls Puma       # ikbt_dls.h vs numeric_ik, iteration for iteration
python3 -m scripts.cpp_closed_loop_check --onevar C-Arm   # same root set as the python search
python3 -m scripts.cpp_closed_loop_check --hybrid Raven-II   # same refined postures
python3 -m scripts.cpp_closed_loop_check --degenerate Puma    # checked mode = python's;  repaired mode sound
python3 -m scripts.cpp_closed_loop_check --redundant Planar4R  # same optima as the python solve()
```

`detect_path()` in that script reads `SOLUTION_PATH` out of the robot file, which is how one command
covers every path.

See `IKdocs/TESTING.md` for what each one asserts and where its log lands.
