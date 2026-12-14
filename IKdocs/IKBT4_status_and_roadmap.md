# IKBT 4.0: implementation stages, status and roadmap

*2026-12-13, branch `KinRedunancy`.*

**This document owns the stage numbers.** Every other planning document refers to a stage by its
id here (S0 … S8, with sub-stages such as S1b) and points back to this list. An id names a unit of
implementation work; it says nothing about how the finished code behaves at run time. The
*release* column says which release ships a stage; when something is built is always said by stage
id, never by release.

## Implementation stages

| id | stage | delivers | release | design doc |
|---|---|---|---|---|
| **S0** | Robot models and test arms | | — | below |
| S0a | … robot models | every robot as `Robot_Models/<name>.json`, a validating loader behind `robot_params()` that stops on an invalid file, did-you-mean for a mistyped name | | `redundancy_design.md` §5.6 |
| S0b | … test arms | Planar4R, Planar5R, RR7, Panda7, RailPanda8 as JSON, in the test-robot-set `REDUNDANT_ROBOTS` | | below |
| **S1** | Degenerate cases | the three IK modes, the *Degenerate conditions* report section, `cond_<R>` | **v3.0.1** | `degeneracy_fix_plan.md` |
| S1a | … harness | degenerate-target test option; tolerances; the n < 6 residuals | | §4, §6 |
| S1b | … python | `IK_checked<R>.py` with its guarded closed form, `cond_<R>`, the *Degenerate conditions* and *Calling the IK* report sections, the key table, NaN-in-place `ikin_<R>` | | §3 |
| S1c | … C++ | the same in `<Robot>.cpp`, `ikbt_checked.h` | | §3.7 |
| S1d | … docs | CLAUDE.md, USER_MANUAL, CPP_API, TESTING, DEV_NOTES | | |
| S1e | … release | merge into `main`, test there, tag v3.0.1 on `main`, fast-forward `release-3.0`, merge into `KinRedunancy` | | §5 |
| **S2** | One return format | the list of joint-solution-vector dicts on the one-variable and hybrid paths (done) | 4.0 | `degeneracy_fix_plan.md` §3.2 |
| **S3** | Foundations, no symbolic work | | 4.0 | `redundancy_design.md` |
| S3a | … rank gate | `subspace.py`, `subspace_rank` and the banner, `is_square` / `is_redundant`, `load_kinematics` in the tree, `numeric_only` stub (done) | | §3, §5.1 |
| S3b | … null space | `nullspace.py`: N, guards, merits (done) | | §4.4, §5.2 |
| S3m | … lengths in meters | every `Robot_Models` file in meters (seven converted from mm, cm, inches), the stretched-out-length check with `length_note`, units in every report (done); **declared record change** | | — |
| S3c | … closest | `L_reach` for every length, the 2-norm metric and DLS `stationary` stop, `closest_<R>` in both languages, the real-part seed measurement, `--closest` in both checkers (done); **declared record change** | | §1.1, §4.5 |
| **S4** | Degenerate conditions: warn, and repair on request (done) | | 4.0 | `redundancy_design.md` §4.6 |
| S4a | … locate, seed, polish | `watch_<R>_given` in both languages, the one-variable search's fourth mechanism in `SEARCH_CORE` and `ikbt_search.h`, revolute joints de-duplicated modulo 2π, the pole toy, `--breaks`, near-break poses in `--onevar` (done); **declared record change** | | §4.6 |
| S4c | … warn | warning codes: the `warnings` key holds codes from one table, on every path and in both languages, each defined in USER_MANUAL; the ψ-dependence classification; a one-variable solve near a degenerate condition of T alone says so, an empty answer included (done) | | §4.6 |
| S4d | … repair on the one-variable path | `repair=True` near a degenerate condition of T alone: search at a target moved off it, polish back onto T, both languages (done) | | §4.6 |
| **S5** | Redundant solver | the given-variable branch with p free joints, `IK_redundant<R>.py` returning the family dict, `numeric_only` filled in, sums of angles of any length; every redundant arm with n ≤ 6 (Planar4R, Planar5R) solved end to end; kr ≤ 2 (built in Python, 2026-12-07; Planar4R and Planar5R in `ROBOT_LIST`; `numeric_only` stays a stub until an arm needs it) | 4.0 | `redundancy_design.md` §3.4, §4.3 |
| **S6** | More than six joints | kinematics for any number of DH rows n; Panda7 and RailPanda8 solved end to end, in the test-robot-set `LONG_ROBOTS`; RR7 measured, not solved (done, 2026-12-11) | 4.0 | `redundancy_design.md` §5.8 |
| **S7** | C++ for redundant arms | `ikbt_redundant.h`, `output_cpp_redundant.py`, `--redundant` (built, 2026-12-13; the declared record change is still to run) | 4.0 | `redundancy_design.md` §5.9 |
| **S8** | Release | docs, a new checked-in record, `release-4.0`, tag v4.0 | **v4.0** | below |

Dependencies: S0b needs S0a; S2 needs S1, which defines the solution dict; S3a and S3b need only the S0 arms;
S3c is independent; S4a reuses S1's watch values and guards; S4c needs S4a; S4d needs S4c's
warning; S5 needs S2 and S3a–S3c; S6 and S7 need S5. The build
order was S4a, S4c, S4d, then S5 (BH, 2026-12-07).

Every stage ends with `robot_tests --full --diff` clean, except for these **declared record changes**,
each in its own commit with its own diff:

- **S1** (done): `ikin_<R>` keeps NaN joint-solution-vectors in place, and the record gains the
  `checked` artifact (`IK_checked<R>.py`) for every symbolic robot; every recorded outcome is
  unchanged (`degeneracy_fix_plan.md` §4).
- **S2** (done): the onevar and hybrid entry points return the common dict keys; the
  hybrid Phase I returns all B rows. The record's artifacts and counts are unchanged.
- **S3m** (done): ICP5p5_A21, KawasakiRS007L, KawasakiRS05L, KinovaLite and Raven-II were in mm,
  RR7 in cm and MiniDD in inches; all are now in meters. The only recorded entry that moved is
  Raven-II's simplification, now written in meters (`a_5: 0.013 -> 0`, was `13 -> 0`), with its
  seed error in meters; every answer is unchanged.
- **S3c** (done): every length becomes `L_reach` and the metric the 2-norm of the residual.
  Declared as a change of recorded error numbers; the record holds none of them, and the full
  test run came back with all 32 robots unchanged.
- **S4a** (done): the one-variable search gains locate-seed-polish and de-duplicates revolute joints
  modulo 2π, so it can find more roots. Declared as a change of recorded root counts; at the
  record's probe joint-poses nothing moved, and the full test run came back with all 32 robots
  unchanged. The roots it adds are beside poles, which the probe joint-poses do not reach.
- **S4c** (done): none. Warnings became codes, and neither the record nor any test reads warning
  text; the full test run came back with all 32 robots unchanged.
- **S4d** (done): none. Repair runs only when the caller asks for it, which no recorded test does.
- **S5** (done): Planar4R and Planar5R moved from `REDUNDANT_ROBOTS` to `ROBOT_LIST`. The full test
  run added their two rows, `solved (redundant)`, and came back with the other 32 robots unchanged.
- **S6**: none in the full test run's record. Panda7 and RailPanda8 take 15 minutes or more each, so
  they go in a test-robot-set of their own, `LONG_ROBOTS`, run by `robot_tests --long` with its
  own checked-in record, `tests/records/long_run.json` (BH, 2026-12-09), and stay in
  `REDUNDANT_ROBOTS` (every redundant test arm, solvable or not). The full test run stays at 34
  robots. The first long test run (2026-12-11, 53 min) recorded both `solved (redundant)` with 16
  branches; its closed-loop failures are the extra branches that never reach T, as on Panda.
- **S7**: every redundant arm now writes `<Robot>.cpp`, so Planar4R and Planar5R gain
  `cpp_robot` in the full test run's record, and Panda7 and RailPanda8 in the long one. No
  outcome changes.

After 4.0: RR7 and any arm with no closed form for any choice of free joints (`numeric_only`: a
search over the free joint and one assumed joint together), kr ≥ 3 (random sampling of ψ), p = kr + 1 free joints, the arm-angle chart, merging pieces into components, the
symbolic null vector.

**Not stages:** the degeneracy plan's three **IK modes** (symbolic, checked, repaired) are the ways
a caller can use the generated code at run time, all built in S1. The hybrid path's **Phase I / II**
are the two run-time steps of a hybrid solve, unrelated to these stages.

## How far ahead of the code are we?

**S0 is done (2026-12-03), S1 is released as v3.0.1 (2026-12-04), S2 is done, and S3a (the rank gate), S3b (null space, guards, merits), S3m (every length in meters), S3c (L_reach, the closest end-effector-pose) and S4a (locate, seed, polish) are built (2026-12-05), S4c (warning codes, the warning at a degenerate condition of T alone) (2026-12-06), and S4d (one-variable repair) (2026-12-07): S4 is done. S5, the redundant solver, is built in Python (2026-12-07). S6, more than six joints, is done (2026-12-11). S7, C++ for redundant arms, is built (2026-12-13); its declared record change is still to run. Next: S8, the release.** Every robot is a file in `Robot_Models/`, read
by a validating loader, and the five test arms are in, in the test-robot-set `REDUNDANT_ROBOTS`. Beyond that there
are about 2,600 lines of design and theory (1,700 in the Markdown notes, 900 in the paper),
detailed enough to implement from: modules, BT nodes, stages and tests.

| document | role | state |
|---|---|---|
| `redundant_arms_feasibility.md` | the theory: null space, guards, merits | done |
| `manip_subspace.md` | m < 6 arms, closest reachable end-effector-pose | done |
| `redundancy_design.md` | the build plan: workflow, BT, modules, stages S3–S7 | done, reviewed |
| `self_motion_coordinates.tex` / `.pdf` | the argument for experts: joint charts, Proposition, free-joint selection, related work | 13 pages, ready for outside review |
| `degeneracy_fix_plan.md` | a v3.0 bug found along the way, and its fix (S1) | built, released as v3.0.1 |

**What has been measured, not just designed:**

- m = n for all 33 current robots, computed from the DH tables alone, so 4.0 changes no existing
  robot. The test arms have the m the plan says: Planar4R and Planar5R m = 3, RR7, Panda7 and
  RailPanda8 m = 6. Since S3a this is `python3 -m scripts.subspace_report`, exact rational
  arithmetic at 4 random joint-poses, 0.01–0.2 s per robot.
- **Today's tree cannot load Planar4R or Planar5R** (S0). The sum-of-angles scan, run when the FK
  is cached, knows sums of two or three angles (`th_12` … `th_456`); four consecutive parallel
  axes produce a longer one, and it raises `ValueError` after 3 s. No wrong answer is returned.
  Since S3a the gate stops such an arm before the FK (Planar5R: banner and exit in 0.65 s), and S5
  must generalize the scan to sums of any length.
- The free-joint ranking on C-Arm (it picks th_6, not Friedman's d_1).
- **A root beside a pole of the closed form needs a seed, not a root-find** (S4a): it sits in a
  basin about δ² wide, δ its distance from the pole. With locate-seed-polish the one-variable
  search finds C-Arm's generating joint-pose at every target down to 1e-9 from the pole (before:
  12 and 7 of 25 at 1e-3 and 1e-4), at 2.3× the cost in python and about 4× in C++.
- **The real part of the closed form is a seed, not the answer** (S3c): on eight arms with
  m < 6, FK(Re q) is 1.2 to 5.5 times farther from an unreachable T than the DLS minimum it
  leads to, and out of reach the best answer comes from a branch that does not exist at T about
  half the time. `closest_<R>` is never beaten by an independent 40-start multistart (480
  targets), at 15-170 ms in python and about 1 ms in C++.
- **The v3.0 symbolic IK returns wrong joint-solution-vectors at degenerate targets**: tool straight down, joints
  at multiples of π/2, axis-aligned orientations. Fixed in v3.0.1 (S1): repaired mode recovers
  every generating joint-pose on all 26 symbolic robots, in both languages (`DEV_NOTES.md`).

All prototypes are throwaway scripts outside the repo.

**What is still assumed:** the chart sampling and pieces for kr = 2 on a spatial arm (RailPanda8), and the
performance of every piece.

## The stages in more detail

The order is: move the robots into data files and add the redundant test arms, fix what 3.0 gets wrong, build the parts that need no
symbolic work, then the solver.

**S0a. Robot models as data** (`redundancy_design.md` §5.6). Every robot in `ik_robots.py` moves to
its own `Robot_Models/<name>.json`, converted by a one-time script, and `robot_params(name)` reads
it, with the same signature and return value. A pure refactor: for every robot the old and new
`robot_params()` return identical matrices, lists and dicts, so the FK pickles stay valid and
`--full --diff` is clean. The loader validates each file, and **an invalid file stops the run**
with a diagnostic that names the file, the field and the fix. Two current robots fail it:
27W_5p3 (its DH uses `l_3`, which is in neither `params` nor `pvals`; `params` lists an unused
`l_1` instead) and Sims11 (seven `vv` entries for six DH rows). 27W_5p3 is converted as it is
and left for a user who needs it to fix; it is in no test and not in the checked-in record. Sims11
is in both (`dh_analysis` `test_dhF_no_triple_robots`, and `--full`), so S0a fixes it by dropping
the unread seventh `vv` entry, which changes nothing it produces. A mistyped name prints the
closest robot names.

**S0b. Redundant test arms.** Written before any feature, so every later stage is tested on them
from the start, and written as JSON from the start. They form the test-robot-set
`REDUNDANT_ROBOTS` and stay out of `ROBOT_LIST` until the tree can solve them, so the full test
run does not change.

   - **Planar4R**: four parallel revolute axes, n = 4, **m = 3**, kr = 1. Three values, x, y and the
     rotation about z, define its end-effector-pose. DH, in IKBT's convention
     (α_{i−1}, a_{i−1}, d_i, θ_i), with the last link length on a fixed fifth row so the tool sits
     at the end of link 4:

     ```
     α_{i-1}  a_{i-1}  d_i   θ_i
        0       0       0    th_1
        0      l_1      0    th_2
        0      l_2      0    th_3
        0      l_3      0    th_4
        0      l_4      0     0       fixed
        0       0       0     0       fixed
     ```

   - **Planar5R**: five parallel revolute axes, n = 5, m = 3, **kr = 2**: the test for kr = 2 (the
     grid flood-fill of `redundancy_design.md` §4.3) from S5, before RailPanda8 can be solved in S6.
     Planar4R's table with a fifth joint, the last link again on a fixed sixth row:

     ```
     α_{i-1}  a_{i-1}  d_i   θ_i
        0       0       0    th_1
        0      l_1      0    th_2
        0      l_2      0    th_3
        0      l_3      0    th_4
        0      l_4      0    th_5
        0      l_5      0     0       fixed
     ```

   - **RR7**: the 7-joint anthropomorphic arm of Kreutz-Delgado et al., *Kinematic analysis of 7 DOF
     anthropomorphic arms* (1990), Robotics Research style. n = 7, m = 6, kr = 1:

     ```
     α_{i-1}  a_{i-1}  d_i   θ_i
        0       0       0    th_1
      −90°     a_1      0    th_2
       90°     a_2     d_3   th_3
      −90°     a_3      0    th_4
       90°     a_4     d_5   th_5
      −90°     a_5      0    th_6
       90°     a_6      0    th_7
     ```

     Dimensions from the paper, in cm: a_1 = 12.319, a_2 = −10.795, a_3 = −7.938, a_4 = 7.938,
     a_5 = −4.92, a_6 = 4.92, d_3 = d_5 = 54.61. Its rank and banner work from the DH table at once
     (S3a). It is not solved in 4.0: with any one joint free, the remaining 6R arm has an offset at
     every joint and no closed form, so it waits for `numeric_only` (measured in S6).

   - **Panda7**: the Franka Emika Panda (FR3 has the same kinematics) with all 7 joints, a current
     arm with non-zero offsets at the elbow and wrist. n = 7, m = 6, kr = 1. Franka's published
     DH, already in this convention (meters); IKBT's 6-joint `Panda` is its first six rows:

     ```
     α_{i-1}  a_{i-1}   d_i     θ_i
        0       0       0.333   th_1
      −90°      0       0       th_2
       90°      0       0.316   th_3
       90°    0.0825    0       th_4
      −90°   −0.0825    0.384   th_5
       90°      0       0       th_6
       90°    0.088     0       th_7
        0       0       0.107    0       fixed (flange)
     ```

   - **RailPanda8**: Panda7 on a linear rail, a common industrial cell. n = 8, m = 6, kr = 2: the
     first spatial arm with two free joints, and a second value of n for S6, so that n-row
     kinematics are tested at more than one n. The rail is prismatic along the base z axis; the
     next row turns to the Panda's vertical first axis and carries its base height; the rest is
     Panda7:

     ```
     α_{i-1}  a_{i-1}   d_i     θ_i
        0       0       d_1      0       prismatic (rail)
      −90°      0       0.333   th_2
      −90°      0       0       th_3
       90°      0       0.316   th_4
       90°    0.0825    0       th_5
      −90°   −0.0825    0.384   th_6
       90°      0       0       th_7
       90°    0.088     0       th_8
        0       0       0.107    0       fixed (flange)
     ```

     RR7 has an offset at every joint; Panda7 has offsets only at the elbow and the last joint. A
     KUKA iiwa (offsets all
     zero, a spherical shoulder and wrist) would add the easy case, where the arm-angle chart is
     exact.

   No test arm has kr ≥ 3, so 4.0 solves kr ≤ 2 only, and an arm with kr ≥ 3 gets `numeric_only`.
   When one is needed, a planar 6R (n = 6, m = 3, kr = 3) is the test for the random-sample search
   of `redundancy_design.md` §4.3.

   Planar4R and Planar5R fit IKBT's present 6-row kinematics (spare rows are fixed, as for the 18
   current robots with fewer than 6 joints), so S5 solves them, once the sum-of-angles scan takes
   sums of any length (measured in S0, above). The arms with n > 6 wait for S6.

**S1. v3.0.1, degenerate cases** (`degeneracy_fix_plan.md`). Three IK modes for the caller: the pure
symbolic `ikin_<R>` with no new guards, a checked `solve_<R>` that annotates each
joint-solution-vector with its FK error, cond(J) and degeneracy warnings, and an opt-in repaired
mode by perturb-and-polish. Every mode returns one joint-solution-vector per branch, a constant
count, with NaN marking only what is undefined at the target. A new report section lists each
robot's degenerate conditions, and every FK module gains `cond_<R>(q)`. It was released as v3.0.1 on `main`
and merged forward. It comes first because it fixes wrong answers users get today, and because
the searches of S4 and S5 reuse the same polish and the same watch values.

**S2. One return format for every path.** Every IK entry point returns a list of B dicts, one per
joint-solution-vector (`degeneracy_fix_plan.md` §3.2, which defines it for every path). S1 builds
it for the symbolic path, with the common keys `q`, `branch`, `exists`, `undefined`, `source`,
`alternates`, `fk_error`, `cond_J`, `degenerate`, `watch`, `warnings`. In S2 the one-variable and
hybrid entry points return the same list, with their own keys beside the common ones
(`known_value`, `n_samples`; `q_seed`, `iterations`), and `ikin_<R>_approx` keeps all B rows in
place. On the symbolic and hybrid paths B is the
number of branches; on the one-variable path it is the number of roots found at T. A redundant arm
has B infinite, so from S5 its `solve` returns **one family dict** (the closed form q(ψ),
`ikin_given`, `nullspace`, and the optima, each an ordinary joint-solution-vector dict). In C++ the
dicts are the structs `ikbt::IKSolution` and `ikbt::IKFamily`, and every report defines the keys
its robot's code returns, in a section written from the same key table. This renames keys that
today's callers read, which is why it waits for 4.0.

**S3. Foundations, no symbolic work.** The rank gate and its banner from the DH table alone (S3a),
the null-space and merit tools (S3b), and the closest end-effector-pose for m < 6 (S3c), written
for every symbolic robot as `closest_<R>` beside checked and repaired modes.

S3a is useful on its own. Suppose a user types a DH table with a mistake that makes the arm
redundant, such as two consecutive joints on one axis. Before S3a, IKBT spent minutes computing the
FK, then the symbolic branch spent its passes and failed, and the one-variable branch either failed
too or, worse, returned "roots" of an error curve that is zero everywhere (unmeasured). A planar arm
with four or more parallel axes did not even get that far: it crashed in the sum-of-angles scan
(measured in S0). Either way nothing told the user why. The gate computes the rank from the DH
table in well under a second, before any FK, and prints the banner: this arm is redundant, and
here is the likely cause.

**S4. Degenerate conditions: warn, and repair on request.** Every degenerate condition of a closed form falls in
one of four classes, and each class gets one treatment:

| class | example | treatment |
|---|---|---|
| arm singularity (cond(J) huge at the zero) | wrist th_5 = 0; ArmRobo sin th_3 = 0 | **warn**: no formula can fix the arm (checked mode does this today) |
| formula only, moves with ψ (one-variable path) | C-Arm cos th_2 = 0 | locate, seed, polish (S4a, built) |
| formula only, of T alone (one-variable path) | ArmRobo r_23 = 0 | **warn** (S4c), and repair on request (S4d) |
| formula only, anything else | Puma r_31 = r_32 = 0 | **warn** (S4c); on the symbolic path S1's repaired mode |

S1's repaired mode stays as built, the numerical fallback a caller of the symbolic path can opt
into; S4d gives the one-variable path the same repair.

**S4a. Locate, seed, polish** (done). Find-then-polish in the one-variable search, using the
guarded closed form from S1 with the assumed variable an input. It closes the near-pole gap: C-Arm,
which missed the generating joint-pose at 12 of 25 targets 1e-3 from the pole, now misses none down
to 1e-9.

**S4c. Warn** (done). Three parts.

1. **Warning codes.** `warnings` today holds free-form lines with numbers in them ("arm singular:
   cond_J 1e+16, …"). The numbers already have keys of their own (`cond_J`, `fk_error`, `watch`,
   `n_samples`), so each warning becomes a fixed code (for example `arm_singular`,
   `fk_check_failed`, `degenerate_target`), each code at most once per dict. One table in
   `solution_keys.py`, beside the key table, gives each code its meaning; the USER_MANUAL prints
   both tables, and every report's *Calling the IK* section points there. A list
   without duplicates rather than a python set, so it goes to JSON unchanged and matches C++'s
   `std::vector<std::string>`; a unit test holds the C++ codes to the table, as `TestSolver036`
   holds `ikbt::IKSolution` to the key table. All paths, both languages.
2. **Classify each watch value by ψ-dependence, through the solution graph**, not by its symbols:
   `sin(th_3v1)` holds a joint symbol yet is constant in ψ when th_3 was solved from T alone. An
   expression is ψ-independent when none of its symbols depends on ψ, directly or through the
   variables it was solved from (the solved-from edges recorded during the solve, the data of
   `graphs/<R>_graph.txt`). Done at code generation, and written as one function that
   `set_solved()` can call during the solve, where special cases would need it (and where `rank_leaf` could
   prefer a solution without such a denominator). The `--breaks` target builder switches from
   its numerical "does it move with ψ" probe to the same test.
3. **The one-variable warning.** The ψ-independent watch values are evaluated once at T, without
   the search. One below `WATCH_TOL` marks every returned dict `degenerate`, with the watch and the
   code `degenerate_target`. An empty answer must say so too: `solve_<R>` then returns one dict with
   `exists` False, q all NaN, and the code, as checked mode returns a branch that does not exist.
   So `[]` keeps meaning "nothing found, and no degenerate condition near".

Measured on ArmRobo, whose d_6 divides by `r_23` (DEV_NOTES): the search is complete down to
|r_23| ≈ 1e-8, its error growing as about 1e-16/|r_23|; it loses postures from 1e-9 and returns
nothing from 1e-12, including every axis-aligned target with `r_23` exactly 0. Those thresholds
belong to that formula. Another arm's will differ, which is why the warning reports the watch value
and promises no accuracy.

**S4d. Repair on the one-variable path** (done). `solve_<R>(T, repair=True)`, near a degenerate
condition of T alone, does what the symbolic path's repaired mode does: it searches again at a target
moved 1e-7 off the condition and polishes each root found there, and the search's own roots, back
onto T on the true arm (`source` `'repaired'`). The move is redrawn while the moved target is still
near the condition. On ArmRobo at `r_23 = 0` and 1e-12 from it, the generating joint-pose is found
at every regular target (6/6 and 5/5; the plain search finds none), and C++ matches python root for
root (`--breaks`, `cpp_closed_loop_check --onevar`).

**Deferred: symbolic special-case branches** (was S4b). Where a degenerate condition is clean,
substitute it, re-solve symbolically, and emit the branch (IKFast's approach). A working start,
for the symbolic path and part of the one-variable path, is parked on branch `S4b-special-cases`.
On Stanford it found the same joint-solution-vectors perturb-and-polish already found, at the same
cost, so it buys an exact closed form, not correctness, and it adds a fourth solver instance and a
BT subtree. It waits until a robot needs it.

**S5. The redundant solver** (built in Python, 2026-12-07). Sums of angles of any length, read
against the DH table's parallel axes; kr admissible joints declared free in the one-variable
leaves (`free = True`); `IK_conditional<R>.py` with the free joints as arguments; `IK_redundant<R>.py`,
whose search climbs in the free joints from the best sample of each piece (simpler than the
chart-free polish of `redundancy_design.md` §4.3, which can be added later); the redundant mode of
`numerical_closed_loop_sol_check`; the report section; Planar4R in the quick test run. The design
as planned: The given-variable branch with p free joints, chosen by
admissibility and solvability. `IK_conditional` takes p arguments. The search samples the chart
and polishes without one. The sum-of-angles scan is generalized to sums of any length, which the
planar arms need (S0). Planar4R is the first end-to-end solve.
S5 step 5: free variables (a redundant arm's free joints, the one-variable path's assumed
variable) are drawn in the report's solution graph as square boxes alone in the top row, starred in
the edge list and the solution-set tables, written as `free <var>` lines in `graphs/<R>_graph.txt`,
and given their own first column in the tube map.

**S6. More than six joints.** IKBT's kinematics are built for exactly 6 DH rows (`T_01..T_56`,
`range(6)`, the symbols to `th_6`, the 6×6 numeric Jacobian). S6 makes every one of them take any
number of rows n, with no special case for 7. An arm with n < 6 keeps working as today. Then
Panda7 and RailPanda8 are solved end to end, recording which free joint `given_rank` picks and how
large the closed forms are. RR7 is measured but not solved (redefined 2026-12-09, BH): its rank, why
no free joint gives a closed form, and the `count_ops` of the 6×6 minors of its symbolic Jacobian
(seven for n = 7), in frame 3 and in the hand frame (which decides whether a symbolic null vector is
practical, after 4.0). Solving it needs `numeric_only`, after 4.0. This is the stage that makes it 4.0.

S6 is built in four steps:
- **S6 step 1** (done, 2026-12-08): `kin_cl.mechanism` takes N DH rows. `Ts` holds the N link
  transforms, `J66` is 6 × N, and `get_mequation_set()` returns one matrix equation per split of
  `meqn_splits(N)` (21 for N = 6, 28 for N = 7). The names `T_06` and `J66` are kept for the
  base-to-hand transform and the hand-frame Jacobian. A joint is a row whose joint cell holds a
  symbol that is not a constant parameter, so Panda7's flange row (d = `l_7`) is not one. Checked:
  all 34 robots in `ROBOT_LIST` get exactly the old FK, Jacobian and matrix equations; on RR7, Panda7
  and RailPanda8 the FK matches a numeric product of the N link transforms; a 7-joint test arm's
  Jacobian matches finite differences (TestSolver008).
- **S6 step 2** (done, 2026-12-08): the code that uses the kinematics. `dh_analysis.compile_rows()`
  and `fk_numeric()` keep every DH row, so a fixed flange row after the last joint (Panda7's row 8)
  is in the numeric FK (TestSolver019 `test_dhM`); `axis_triple_check` reads all N rows. The
  generated FK and Jacobian code, `numeric_ik`, CPP_API and the USER_MANUAL say "the hand frame
  (frame N)" instead of "frame 6". `x2y2_transform` expands every sum-of-angles variable the arm's
  scan made (from `R.kequation_aux_list`), not only the fixed table `th_12` ... `th_456`.
- **S6 step 3** (done, 2026-12-09): open the rank gate for n > 6; solve Panda7 and RailPanda8;
  record the free joint chosen, closed-form sizes, and RR7's measurements above. The two solved
  arms go in the test-robot-set `LONG_ROBOTS` (`robot_tests --long`, its own record).
  Done (2026-12-08): the gate is open. Panda7 solves symbolically with th_7 free (16 branches),
  after three changes for arms of more than 6 rows: free joints ranked by 3-unknown equations when
  none gives a 1-unknown one, invariants mined from the splits ending at the last moving frame,
  and a larger invariant size limit (`MAX_OPS_LONG`). Robot files end at the last joint's frame
  (Franka's flange row removed from Panda7 and RailPanda8). Open: half of Panda7's branches miss
  T, as on the 6-joint Panda (the extra ± square-root combinations the record already accepts for
  Panda), and 4 of 28 optima sit at a branch's edge. RailPanda8 solves (2026-12-09) with d_1 and
  th_8 free (16 branches, 14.5 min), after the free-joint ranking learned to keep a Pieper triple
  and the invariants to skip constant rows at the base end; all 16 optima reach T. RR7 has no
  closed form with one joint free: measured, left for `numeric_only` after 4.0. Measurements:
  DEV_NOTES, "More than six joints (S6)".
- **S6 step 4** (done, 2026-12-11): the first long test run's record (`tests/records/long_run.json`
  for Panda7 and RailPanda8, 53 min), docs. Panda7: 748 of 1476 joint-solution-vectors reach T;
  RailPanda8: 148 of 280. The rest come from the extra ± square-root branches, as on Panda. Fixed
  along the way: the joint-limit merit scores each revolute joint at the turn inside its limits;
  a `--robots` run no longer overwrites a checked-in record.

**S7. C++ for redundant arms** (built, 2026-12-13). The generic `Cpp_src/ikbt_redundant.h`, step for
step like the python `REDUNDANT_CORE`; `output_cpp_redundant.py` writes each arm's `solve()`,
`nullspace()` and `merit()`, and `output_cpp_code(free=...)` its `ikin_given()` with one argument
per free joint. `solve()` returns an `ikbt::IKFamily`, the python family dict member for key.
`cpp_closed_loop_check --redundant` gives both languages six targets (two with joint limits):
Planar4R, Planar5R, Panda7 and RailPanda8 return the same optima, branches and merits (24, 24,
100 and 132 optima). Left: the declared record change (a full and a long test run).

**S8. Release.** Docs (USER_MANUAL, CPP_API, TESTING, CLAUDE.md), a new checked-in record, tag v4.0.
The branches follow v3.0.1's pattern: cut `release-4.0` from `KinRedunancy` when S7 is done, fix
there only what the release needs, then merge it into `main`, run the full tests on `main`, and tag
v4.0 on `main`. Fixes to 3.0 in the meantime go on `release-3.0` and merge forward into `main` and
`KinRedunancy` as v3.0.1 did.

**In parallel with S3–S5:** send `self_motion_coordinates.pdf` to the expert reviewers and close
its "to check" list (OpenRAVE source, Klein 1995, GeoFIK, Ostermeier). Their answers can still
change S5.

**Housekeeping:** decide what happens to the abandoned drilling note
(`drilling_task_redundancy.tex`). The PDFs in `IKdocs/` built from tracked `.tex` files are not
committed.
