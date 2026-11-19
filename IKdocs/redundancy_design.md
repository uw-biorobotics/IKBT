# Redundant and sub-6 arms: high-level design

*Started 2026-11-19. Design only, no code yet.*

This turns two feasibility notes into one design: `IKdocs/redundant_arms_feasibility.md`
("feasibility") and `IKdocs/manip_subspace.md` ("subspace"). Section numbers like "feasibility §2"
point into those notes. The theory lives there and is not repeated here. This document covers
**what the user does, what the tree does, and which modules have to exist.**

## 0. Notation, and why joints are declared free

- n is the number of joint variables.
- m is the generic Jacobian rank, i.e. the dimension of the manipulator subspace (subspace §1.1).
- **kr = n − m** is the degree of redundancy. The feasibility note calls it r; it will be renamed
  to kr there.
- **`L_reach`** is the length that weights rotation error, `||dp|| + L_reach*theta`. Subspace
  calls it r; it will be renamed to `L_reach` there.
- **ψ = (ψ_1, …, ψ_kr)** holds the *free joints*, one joint variable per degree of redundancy.
  For example, ψ = (th_1, th_4) on an arm with kr = 2.

**Why any joint is declared free.** A redundant arm has n unknowns but only m independent
equations. For a reachable target, the solutions therefore form a kr-dimensional family, the
**self-motion manifold**: no algebra can pin down all n joints, because the equations do not
determine them. Declaring kr of the joints to be known parameters makes the count square: the
remaining m joints have m equations, and the existing symbolic leaves can solve them. The result
is a closed form q(ψ) for every joint in terms of the kr free ones, and it describes the whole
self-motion manifold. For n = m + 2 there are two free joints and the manifold is a surface. For
n = m + 3 there are three. The method is the same for every kr; only the search over ψ grows (§4.3).

**Which kr joints.** Any kr whose removal leaves J with rank m (they are *admissible*, §4.2).
Otherwise the joints that remain cannot compensate for the free ones, and the reduced problem is
degenerate.

## 1. Scope

| | m = 6 | m < 6 |
|---|---|---|
| **n = m** | today's three paths, **unchanged** | today's paths, plus **closest solution** at run time |
| **n > m** | **redundant**: closed-form self-motion q(ψ) | closest solution, **then** self-motion |

The two questions are independent, and the design treats them separately:

- **n > m changes how the equations are solved**, so it changes the **BT**.
- **m < 6 changes what the generated code does with a target T off the subspace**, so it changes
  the **generated entry point and `numeric_ik`**, and does not change the tree. The symbolic leaves
  already solve an n = m < 6 arm (18 of the 32 robots do today).

### 1.1 Off the subspace, and the real part of a complex solution

Today, an out-of-reach target gives complex joint angles, and `output_python.py` (comment near
`dc_rewrite`) notes that their real part is the closest reachable end-effector-pose. Two things
limit how far that carries to m < 6:

- **An off-subspace target does not go complex.** An n = m < 6 closed form reads only n of the
  12 equations and never sees the others (subspace §2). The part of T that leaves the subspace is
  simply ignored. Nothing in it becomes complex, so no real part says how far off T was.
  Complex values come only from leaving the reach *within* the subspace: an `acos`/`asin` argument
  past ±1, or a negative discriminant.
- **Where it does go complex, "real part = closest" is not a theorem in general.** No distance
  metric enters it, and the real part of a downstream expression depends on how the closed form
  happens to be written. It is clearly right when a single `acos`/`asin` hits a reach limit: the
  real part is the limit itself, as with an arm stretched straight toward the target. Whether it
  holds for whole multi-variable solutions is **unmeasured**.

**Proposal: use the real part as a seed, not as the answer.** A DLS refinement from FK(Re q) to
the true metric minimum (§4.5) costs a few iterations. It also closes the gap subspace §3 left
open, where "a branch can vanish" off the subspace and leave no seeds. A vanished branch still has
a real part. Today the generated python turns these values into NaN (`acos_dc`); seeding needs a
complex-evaluating variant of `ikin_given`. Phase P2 measures FK(Re q) against the DLS minimum on
a few robots, and the result settles whether the seed is ever good enough to skip DLS.

### 1.2 No current robot changes

**Non-negotiable: none of the 32 robots changes path or output** apart from the planned move to
`L_reach` (§5.4). Measured again 2026-11-19, from the DH tables alone (finite-difference Jacobian,
5 random joint-poses each): **m = n for all 32**, from n = 3 (Wrist, Arm_3, Brad) to n = 6. No robot
has n > 6, and **none has m < n**, so there is no m < n < 6 arm today. The rank gate therefore sends
every one of them down today's route. `robot_baseline --full --diff` is how to confirm it.

Out of scope for the first release: arm-angle charts (feasibility §8 #2), symbolic null vectors
and structured J⁺ (#3, #4), and joint limits as **hard** constraints. Joint limits are **in scope as
a merit maximized over the self-motion** (§4.4). They take part in choosing ψ, but a solution is
not rejected for being near a limit. A hard range test can be applied to the returned joint
vectors afterwards, as the one-variable path already does.

## 2. User workflow

### 2.1 Solving: the same command

```bash
python3 ikSolver.py Planar4R            # n=4, m=3, kr=1
python3 ikSolver.py Planar6R            # n=6, m=3, kr=3
python3 ikSolver.py Panda7              # n=7, m=6, kr=1 (needs the n-row work, §5.8)
```

To add a robot, the user still edits only `ik_robots.py`. An optional joint-limit table can come
with it (§5.6). Without one, ψ is chosen by manipulability alone.

### 2.2 The user must be told, plainly

A redundant arm is often a **mistake**: a 7th DH row typed by accident, or a DH table that
puts two joints on the same axis. So the first thing the tree does is check (§3) and say so
**before** the minutes of FK computation start:

```
  ************************************************************************
  **  Planar4R is KINEMATICALLY REDUNDANT                                **
  ************************************************************************
     It has 4 joints, but its end effector can move in only 3 independent
     directions:  all 4 joint axes are parallel, so the arm moves in a plane.

     Each reachable end-effector-pose is therefore reached by infinitely
     many joint-poses.  IKBT will treat 1 joint as a free parameter, solve
     the other 3 in closed form, and choose the free joint for you.

     If you did not intend a redundant arm, check the DH table in
     ik_robots.py.
```

The middle line names the **likely cause** when the DH table shows one:

| check, from the DH table alone | message |
|---|---|
| n > 6 | "it has more than 6 joints" |
| every joint axis parallel | "all joint axes are parallel, so the arm moves in a plane" |
| two consecutive joints on one line (a = 0, α = 0 between them) | "joints 3 and 4 share one axis, so they make the same motion" |
| none of these | "its joint axes leave the Jacobian rank-deficient everywhere" |

The banner goes to the log too, and the report's first section repeats it. An arm with n = m < 6
gets one line instead: *"Planar3R reaches a 3-dimensional subset of end-effector-poses; a target
outside it is answered with the closest reachable one."*

### 2.3 What a "posture" is on a redundant arm

On a 6 = n = m arm, a posture (elbow up or down, wrist flipped) is an isolated joint-pose, one row
of the solution set. On a redundant arm those isolated joint-poses still exist: fix ψ, and q(ψ)
gives a finite set, one per **branch**. But as ψ moves, each one slides along the self-motion
manifold. The question is whether two of today's postures are still different once ψ can move.

- **Branches are an artifact of the chart.** Two branches of q(ψ) merge where det(J_r) = 0
  (feasibility §3). At such a point the arm can pass smoothly from one branch to the other. So two
  branches that meet like this are **one** connected piece of the self-motion manifold, and the
  two postures they carry are joined through the self-motion: the arm can move from one to the
  other without moving its end effector.
- **Disconnected pieces are genuinely different postures.** A self-motion manifold can have
  several components, and nothing connects them while T is held fixed. Those are the redundant
  arm's postures. Burdick (1989) showed that components occur and bounded their number by the
  solution count of a comparable non-redundant arm. *(Check the exact statement of the bound
  before citing it.)* For a planar 4R the self-motion of a reachable T is one or two closed loops.

So the hybrid path's rule still holds, with "posture" read as "component": **IKBT returns the best
point on every piece it finds, and lets the caller choose among them.** It does not pick a posture
on the user's behalf.

### 2.4 What a redundant solve writes

For `Planar4R` with `th_1` free:

| file | describes | new? |
|---|---|---|
| `LaTex/ik_solution_Planar4R.tex` | the banner, the subspace, ψ, the conditional equations, chart singularities | new sections |
| `CodeGen/Python/IK_redundantPlanar4R.py` | **the entry point** | **new** |
| `CodeGen/Python/IK_conditionalPlanar4R.py` | the closed form q(ψ), with ψ as arguments | the one-variable generator, given kr arguments |
| `CodeGen/Python/FK_numericPlanar4R.py` | FK **and Jacobian** | unchanged |
| `CodeGen/Cpp/Planar4RCppCode/Planar4R.cpp` | all of the above, `SOLUTION_PATH = redundant` | later phase (§6) |

### 2.5 Calling the generated code: three functions

```python
from IK_redundantPlanar4R import *

sols = solve_Planar4R(T, limits=None)     # one dict per piece found (§2.3):
                                          #   q, psi, branch, merit, dist
qs   = ikin_Planar4R_given(T, th_1)       # every branch at ONE ψ:  the closed form itself
ns   = nullspace_Planar4R(q)              # N (n×kr, J·N = 0), cond_J, cond_Jr, manipulability
```

- **`solve`** is the whole answer. When m < 6 it first projects T onto the subspace (§4.5), and
  `dist` is how far T was off (0 on the subspace). Each dict is the best point the merit search
  found on one piece. `merit` names what was maximized: manipulability, or manipulability × the
  joint-limit merit when `limits` is given.
- **`ikin_given`** is for a caller that has its own way to choose ψ. It is the same function the
  one-variable path generates, with one positional argument per free joint.
- **`nullspace`** is the analysis of one joint-pose. It reports whether the arm is near a
  singularity (`cond_J`) and whether ψ is a good coordinate there (`cond_Jr`), and gives the
  null-space basis N = ∂q/∂ψ. A caller moving the arm through its self-motion uses N directly.

An **n = m < 6** arm gets one new call, `closest_<R>(T) -> [(q, T_star, dist), ...]`, with one entry
per branch, seeded as in §1.1. Its `ikin_<R>(T)` is unchanged.

Keeping successive joint-poses close to each other is the application's business. IKBT has never
relied on it, and an application already has the current joint-pose to compare against.

## 3. Changes to the top-level BT

### 3.1 Today

```
Top Node = Sequence[ Analysis, report_gen ]
Analysis = Priority[ symbolic_branch, onevar_branch, hybrid_branch ]
```

and **before** the tree ticks, `ik_driver.load_robot()` calls `kinematics_pickle()`, which computes
or loads the symbolic FK and Jacobian.

### 3.2 Proposed

```
Top Node = Sequence[ subspace_rank,          # DH table only: n, m, kr, admissible ψ, the banner
                     load_kinematics,        # kinematics_pickle(), moved into the tree
                     Analysis,
                     report_gen ]

Analysis = Priority[
             Sequence[ is_square, symbolic_branch ],
             given_branch,                   # p joints declared known:  p = kr if kr > 0, else 1
             Sequence[ is_square, hybrid_branch ],
             Sequence[ is_redundant, numeric_only ] ]

given_branch = Sequence[ given_rank,
                         RepeatUntilSuccess(
                           Sequence[ install_given,
                                     symbolic_branch (given) ]) ]
```

A **square** arm (n = m) ticks symbolic, then given with p = 1, then hybrid. That is today's order,
with today's one-variable branch generalized and renamed. A **redundant** arm ticks given with
p = kr, then `numeric_only`. The two `is_square` conditions keep a redundant arm out of the two
branches that would misread it:

- `symbolic_branch` cannot finish (n unknowns, m equations). It would spend its 20 passes and FAIL,
  which costs minutes.
- `hybrid_branch` reasons from Pieper triples, which presume a genuine 6-DOF arm (subspace §1.1).

Today `onevar_branch` would also misread a redundant arm. It would solve the equations and then
**root-search** an error curve that is zero everywhere. In the new tree that branch *is* the
redundant solver, so the case no longer exists. (Unmeasured; see §7, item 0.)

### 3.3 The gate needs only the DH table

**`subspace_rank` does not need the pickle.** The rank is computed from frames built directly from
the DH rows at sample joint-poses. The Jacobian columns are the geometric ones,
`[z_i × (p_n − p_i) ; z_i]` for a revolute joint and `[z_i ; 0]` for a prismatic one. No symbolic FK
is involved. `dh_analysis.compile_rows()` / `fk_numeric()` already do the numeric half. The
2026-11-19 measurement in §1.2 ran this way, for all 32 robots in a few seconds.

That is why the gate goes **first**, and why loading moves **into** the tree after it:

- The banner (§2.2) appears **before** the minutes of FK, which is when a user who typed a wrong
  DH table wants to hear about it.
- **It works for n > 6 before the n-row FK work (§5.8) exists.** `subspace_rank` reads any number
  of rows, and until P4 `load_kinematics` refuses n > 6 with a clear message instead of crashing
  in `kin_cl`.
- `load_kinematics` is then an ordinary leaf. It is visible in `bt_diagram`, testable with a
  fabricated blackboard, and the same call `onevar_ik.fresh_problem()` already makes on every
  attempt.

**Cost of the move:** `ikSolver.py`, `ik_driver.load_robot()` / `init_blackboard()` /
`run_solver(R, unknowns, bt)`, the α-not-a-multiple-of-π/2 warning in `ikSolver.py` (which becomes
part of `subspace_rank`), and every test that builds a blackboard from `(R, unknowns)`. The
blackboard starts from the robot's **name** instead. `run_solver` can keep its signature for tests
that bring their own robot, by skipping the two leading leaves when `Robot` is already on the
blackboard.

**A parameter with no `pvals` entry does not stop the rank.** Missing values get a value, as
`compile_rows` already does with `DEFAULT_LENGTH` (1.0). 27W_5p3 is measured that way. Rank is
unaffected for generic values; condition numbers and manipulability would change, but
the gate uses neither. One refinement: a **random** rational value per missing parameter rather
than 1.0 for all of them, because setting two unrelated lengths both to 1.0 could create a
coincidence that drops the rank. Random values cannot do that except with probability zero, by
the same Schwartz–Zippel argument that covers the joint values (subspace §1.1). With this,
`subspace_rank` FAILs only on a DH table it cannot parse, and that is the right place to stop.

### 3.4 The given-variable branch: one solver for one-variable and redundant

Today's one-variable branch declares **one** unknown known because a square arm failed
symbolically. A redundant arm declares **kr** known because its equations cannot determine them.
**It is the same operation, so it is one branch.** It has one parameter, p, and one *role*:

| | p | role of ψ | what the entry point does with ψ | entry point |
|---|---|---|---|---|
| square, failed symbolically | 1 | **assumed**: has one true value | finds the roots of the error | `IK_onevar<R>.py`, unchanged |
| redundant | kr | **free**: any feasible value is right | maximizes a merit | `IK_redundant<R>.py` |
| redundant, failed at p = kr *(later)* | kr + 1 | kr free + 1 assumed | both | — |

The leaves:

- **`given_rank`** generalizes `onevar_rank`. Its candidates are p-subsets of the unknowns, ranked
  as today by what declaring them known restocks (L1 first). Redundant candidates must also be
  **admissible**, a hard filter whose ranks `subspace_rank` already computed at its sample points.
  For p = 1 on a square arm, admissibility is always true and the ranking is exactly today's. For
  a redundant arm, chart quality (how rarely det(J_r) vanishes) breaks ties.
- **`install_given`** is `install_known`, removing p unknowns instead of one. It writes one
  blackboard key, `given_source = {known: [...], role: 'assumed' | 'free', ...}`, replacing
  `onevar_source`. `report_gen`, `artifacts_owed()` and `generated_files_section()` read the role.
- **`numeric_only`** is the fallback when no admissible ψ gives a closed form. It writes FK, the
  Jacobian and `nullspace`, plus a `solve` built on damped least squares from multistart seeds. That
  means no closed form, but a usable artifact, so a redundant arm never leaves the user with
  nothing. Until P3 it FAILs with a clear message.

Sum-of-angles candidates (`th_34`) stay p = 1 only, as today. As a free parameter of a redundant arm
they would need an admissibility test on combined columns. Deferred.

**m < 6 adds no node.** `report_gen` reads `subspace` from the blackboard, and the generated `solve`
or `closest` projects first when m < 6.

## 4. Algorithms

### 4.1 Generic rank m

This is a **geometric Jacobian from the DH frames** (§3.3), evaluated at random joint-poses.

- **Production:** exact rational arithmetic, using the half-angle substitution for revolute joints
  and random rationals for prismatic joints and missing parameters (subspace §1.1). No tolerance.
- **Cross-check:** float SVD at the same points.

Take the maximum over 3–4 draws. An α that is not a multiple of π/2 needs high-precision floats
(subspace §1.1). The banner's cause checks (§2.2) read the same DH rows.

### 4.2 Admissibility of ψ

For each candidate set of free joints: the rank of J with those columns removed, at the same
sample points. Removing columns is free, since nothing has to be resampled. C(n, kr) sets: 7 for
Panda7, 20 for Planar6R.

### 4.3 The search over ψ: one method for every kr

There are **no roots to find**, which is what made the one-variable search hard. Every feasible ψ
is an exact solution, so the search only optimizes:

1. **Sample ψ:** a uniform grid in kr dimensions for kr ≤ 2, random points beyond. At each sample,
   `ikin_given` gives every branch. A NaN row means the branch does not exist there.
2. **Pieces:** group each branch's feasible samples into connected runs. For kr = 1 these are
   intervals; for kr = 2, grid flood-fill. For kr ≥ 3 a whole branch counts as one piece.
3. **Climb:** from the best sample of each piece, do gradient ascent on the merit H, using
   dH/dψ = ∇_q H · N. N = ∂q/∂ψ is exact (§4.4), so no finite differences are needed. A step that
   lands on NaN is halved.
4. **Report** one result per piece. Pieces from different branches that meet where det(J_r) = 0 are
   the same component (§2.3). The report says so, but `solve` does not merge them in the first
   release.

**Why not the one-variable search (`SEARCH_CORE`).** Its doubling ladder, twin
hunt and edge probe exist to find **roots** that a grid can step over. An optimizer does not care
about a missed sliver near a domain edge: the merit there is no better than nearby. And none of
those three tools generalizes to kr ≥ 2. So `SEARCH_CORE` stays as it is, the one-variable output
is byte-identical, and the redundant search is new and smaller.

### 4.4 Null space, guards and merits (feasibility §2, §4, §6)

- **N = ∂q/∂ψ = [I ; −J_r⁻¹ J_p]** (n × kr), by linear solve on J_m (the row space of J, from SVD
  when m < 6).
- **Guards:** `cond_J` = cond(J_m) and `cond_Jr` = cond(J_r). Both use the Jacobian scaled by
  `L_reach`. They are advisory.
- **Merits:** manipulability w = √det(J_m J_mᵀ), and the joint-limit merit M = Π smootherstep. The
  default is w, or w·M when limits are given.

These need only `jacobian()`, so they are built and tested before any symbolic work (P1).

### 4.5 Closest solution, m < 6 (subspace §3)

DLS whose step and stopping test minimize the same scalar, with a `stationary` stop. Seeds come
from the symbolic branches, from **the real parts of vanished branches** (§1.1), and from a
multistart fallback. T* = FK(q*) is then the target for the redundant search.

## 5. New and changed modules

### 5.1 New: `ikbtbasics/subspace.py`, rank and admissibility

`frames_from_dh(dh, pvals, vv, q)`, `generic_rank(...) -> (m, ranks_without_each_set)`, and
`likely_cause(dh, ...) -> str` for the banner. Pure analysis on the DH table, standalone, with a
self-test. `python3 -m scripts.subspace_report` tabulates n, m and the cause for all of
`ROBOT_LIST`, so the §1.2 measurement can be re-run instead of quoted.

### 5.2 New: `ikbtbasics/nullspace.py`, numeric redundancy tools

`row_space(J, m)`, `null_basis(J, free_idx)`, `cond_pair(...)`, `manipulability(J, m)`,
`jl_merit(q, limits, beta)`. This module is the **test oracle** for the generated `nullspace`, in
the role `numeric_ik` plays for DLS. It is validated on Planar4R, whose 3×4 Jacobian can be checked
by hand.

### 5.3 New and changed leaves

- New `ikbtleaves/redundancy.py`: `subspace_rank`, `is_square` / `is_redundant`
  (`b3.Condition`), `numeric_only`.
- New `load_kinematics`, beside `fresh_problem` in `onevar_ik.py` or in `redundancy.py`.
- `onevar_ik.py` becomes the given-variable module: `given_rank` and `install_given`, with p and
  role. Renaming the file is optional; the role is what matters.

Every leaf gets a `test_*` fabricator and a `TestSolverNNN` class, and goes into `tests/leavestest`.

### 5.4 Changed: `numeric_ik.py`, `dh_analysis.py`, `Cpp_src/ikbt_dls.h`, `ikbt_pose_error.h`

- `L_reach()` replaces both `W_ROT_DEFAULT` and `length_scale()` for the rotation weight
  (subspace §3). **This moves the onevar and hybrid baselines' error numbers**, though not their
  answers. It goes in its own commit with its own `--full --diff`.
- The metric becomes a weighted 2-norm, and DLS gets a `stationary` stop. The `--dls` pin follows.

### 5.5 New: `ikbtfunctions/output_redundant_python.py`

Writes `IK_redundant<R>.py` (`solve`, `nullspace`, the search, the merits). Like the one-variable
module, it imports `IK_conditional<R>` and `FK_numeric<R>`, stands on numpy alone, and its
`__main__` picks a random joint-pose and prints the seed. `output_python.output_python_code(...,
known=)` takes a list. With one symbol it writes today's file unchanged.

### 5.6 Changed: `ik_robots.py`

`joint_limits(name) -> (n×2 array) | None` is a separate function, so `robot_params()`'s five-element
return value does not change. `mechanism.jlims` is filled from it or deleted. New test robots:

- **Planar4R** (kr = 1): P0 onwards.
- **Planar6R** (n = 6, m = 3, kr = 3): exercises kr ≥ 2 and the random-sample search.
- **Panda7** or **Kinova Gen3**, a real 7-joint arm, in P4. The Gen3 datasheet is already in
  `IKdocs/`.

### 5.7 Changed: `output_latex.py`

New sections: *Manipulator subspace* (the banner text, n, m, kr, the cause), and *Redundancy
parameterization* (ψ, why `given_rank` chose it, chart singularities). The *Files Produced* section
and `artifacts_owed()` change together.

### 5.8 Changed: `kin_cl.py`, `ik_classes.py`, n-row kinematics (only for n > 6)

`T_01..T_56`, `w_00..w_66`, `range(6)`, `MEQN_SPLITS`, the symbol table to `th_6`, the
sum-of-angles to `th_456`, and the 6×6 `jnum` all become length-n structures (feasibility §9).
This is mechanical but wide, and it **blocks Panda7 and nothing else**. Because the gate needs no FK
(§3.3), every other phase goes ahead without it.

### 5.9 Later: C++ counterparts

`output_cpp_redundant.py` writes the redundant section of `<Robot>.cpp`. The search goes in a
generic `Cpp_src/ikbt_redundant.h` (callbacks, like `ikbt_search.h`). `cpp_closed_loop_check`
gets `--redundant`.

### 5.10 Tests and tooling

- **`numerical_closed_loop_sol_check`** gets a redundant mode, detected from `IK_redundant<R>.py`:
  - Soundness: FK(q) = T for every returned q, and at random feasible ψ.
  - Completeness: setting ψ to q*'s free joints reproduces q* on some branch.
  - Null space: J·N ≈ 0, N agrees with a finite difference of q(ψ), and N agrees with the SVD null
    space by angle.
  - Off-subspace (m < 6): the distance is a local minimum, not zero.
- **`robot_baseline`:** the gate set gains Planar4R.
- **`bt_diagram`:** redraw.
- **Docs:** `TESTING.md`, `USER_MANUAL.tex`, `CPP_API.md`, and the CLAUDE.md architecture section.

## 6. Phases

Each phase ends with `robot_baseline --full --diff` clean, apart from the one declared exception in
P2.

| phase | delivers | depends on |
|---|---|---|
| **P0** gate | `subspace.py`, `subspace_rank` + banner, `is_square` / `is_redundant`, `load_kinematics` moved into the tree, `numeric_only` stub; Planar4R and Planar6R | — |
| **P1** null space | `nullspace.py`, validated on both planar arms | P0 (robots only) |
| **P2** closest | `L_reach`, DLS metric + `stationary`, `closest_<R>`, the real-part seed measurement; **declared baseline move** | — (parallel with P1) |
| **P3** given-variable | `given_rank` / `install_given` with p and role, `IK_conditional` with p arguments, `IK_redundant<R>.py`, report sections, closed-loop redundant mode; `numeric_only` filled in | P0, P1, P2 |
| **P4** 7 joints | n-row kinematics, Panda7 / Gen3, feasibility §10 steps 2–3 measured | P3 |
| **P5** C++ | `ikbt_redundant.h`, `output_cpp_redundant.py`, `--redundant` | P3 |
| later | p = kr + 1, arm-angle chart, merging pieces into components, symbolic null vector | — |

**P0 is worth doing on its own.** Even before anything can solve a redundant arm, a mistaken DH
table gets a plain explanation before the FK starts, instead of minutes of futile search. And every
report states m.

## 7. Open questions

0. **Measure what today's tree does on Planar4R** before building the gate. If the one-variable
   branch really returns a "root" list from a curve that is zero everywhere, that is a bug in
   `release-3.0` as well, and worth a one-line guard there.
1. Move loading into the tree (§3.3): agreed in principle? It touches `ikSolver.py` and the test
   blackboards.
2. `given_source` replacing `onevar_source`, and the file rename `onevar_ik.py` → `given_ik.py`:
   now, or keep the old names?
3. `closest_<R>` for n = m < 6: its own `IK_closest<R>.py`, or a section of `IK_equations<R>.py`?
4. A `--free th_1` override of `given_rank`: wait until a robot needs it?
5. Branch: the 3.0 planning docs were committed on `redundant_solvers`, and this work is on
   `KinRedunancy`. Which one carries the feature?
