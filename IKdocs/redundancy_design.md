# Redundant and sub-6 arms: high-level design

*Started 2026-11-19. Stages S3a (the rank gate, §3.2–3.3, §5.1) and S3b (null space, guards and
merits, §4.4, §5.2) are built; the rest is design.*

This turns two feasibility notes into one design: `IKdocs/redundant_arms_feasibility.md`
("feasibility") and `IKdocs/manip_subspace.md` ("subspace"). Section numbers like "feasibility §2"
point into those notes. The theory lives there and is not repeated here. This document covers
**what the user does, what the tree does, and which modules have to exist.** Implementation
stages (S0 … S8) are defined in `IKBT4_status_and_roadmap.md`; §6 maps this design onto them.

## 0. Notation, and why joints are declared free

- n is the number of joint variables.
- m is the generic Jacobian rank, i.e. the dimension of the manipulator subspace (subspace §1.1).
- **kr = n − m** is the degree of redundancy.
- **`L_reach`** is the length that weights rotation error, `sqrt(||dp||^2 + (L_reach*theta)^2)`:
  half the arm stretched out (subspace §3, `dh_analysis.L_reach()`).
- **ψ = (ψ_1, …, ψ_kr)** holds the *free joints*, one joint variable per degree of redundancy.
  For example, ψ = (th_1, th_4) on an arm with kr = 2.
- The other m joints are the *solved* joints q_s, the ones the closed form gives in terms of ψ.
  The columns of J_m split the same way: J_p (m×kr) for the free joints and the square J_s (m×m)
  for the solved ones.

**Why kr joints are declared free, and what that does not mean.** A redundant arm has n unknowns
but only m independent equations. For a reachable target, the solutions therefore form a
kr-dimensional family, the **self-motion manifold**, and no algebra can pin down all n joints
because the equations do not determine them.

That manifold does not depend on any choice of joints, and **moving along it generally moves
every joint**. The null-space basis N = ∂q/∂ψ = [I ; −J_s⁻¹ J_p] (§4.4) has a lower block that is
generally dense. So declaring kr joints known does not pick which joints move. It picks
**coordinates** on the manifold (a *chart*, feasibility §3): ψ labels each point the way longitude
labels points on a globe. For n = m + 2 the manifold is a surface and ψ has two entries; for
n = m + 3, three.

The coordinates are chosen this way because they make the count square. With ψ known, the
remaining m joints have m equations, the existing symbolic leaves can solve them, and the result is
a closed form q(ψ). That is what the choice buys. What it costs is **chart singularities**: where
det(J_s) = 0 the manifold turns back with respect to ψ, so one choice of free joints may not cover
the whole manifold. That costs reach in the search, not generality in the answer. The point that
maximizes a merit over the manifold does not depend on the chart (§4.3).

By contrast, the pseudoinverse method q̇ = J⁺ẋ + (I − J⁺J)z frees no joints. Its projector acts on
all n joints together, with no coordinates chosen, but it works on velocities, and it gives no
closed form and no view of the whole manifold. The trade-off is written up in
`IKdocs/self_motion_coordinates.tex`.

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

**The real part is a seed, not the answer** (measured in stage S3c, `DEV_NOTES.md`). On eight
arms with m < 6, FK(Re q) is a median 1.2 to 5.5 times farther from T than the DLS minimum it
leads to, so DLS always runs. A vanished branch still has a real part, which closes the gap
subspace §3 left open, where "a branch can vanish" off the subspace and leave no seeds: out of
reach, the best answer came from a branch the real closed form returns as NaN at about half the
targets. The closed form is evaluated in complex arithmetic by a second copy of the checked
module's guarded body (`_ikin_complex_<R>`, C++ `ikin_complex()`), with the guards rebound to
complex continuations.

### 1.2 No current robot changes

**Non-negotiable: none of the 32 robots changes path**, and none changes output except by the
declared record changes listed in the roadmap (`IKBT4_status_and_roadmap.md`); the one this design adds is
the move to `L_reach` (§5.4). Measured again 2026-11-19, from the DH tables alone (finite-difference Jacobian,
5 random joint-poses each): **m = n for all 32**, from n = 3 (Wrist, Arm_3, Brad) to n = 6. No robot
has n > 6, and **none has m < n**, so there is no m < n < 6 arm today. The rank gate therefore sends
every one of them down today's route. `robot_tests --full --diff` is how to confirm it.

Out of scope for 4.0: kr ≥ 3 (§4.3), arm-angle charts (feasibility §8 #2), symbolic null vectors and structured
J⁺ (#3, #4), p = kr + 1 given joints (§3.4), explicitly merging pieces into components (§2.3),
and joint limits as **hard** constraints. Joint limits are **in scope as
a merit maximized over the self-motion** (§4.4). They take part in choosing ψ, but a solution is
not rejected for being near a limit. A hard range test can be applied to the returned joint
vectors afterwards, as the one-variable path already does.

## 2. User workflow

### 2.1 Solving: the same command

```bash
python3 ikSolver.py Planar4R            # n=4, m=3, kr=1
python3 ikSolver.py Planar5R            # n=5, m=3, kr=2
python3 ikSolver.py RR7                 # n=7, m=6, kr=1 (needs the n-row work, §5.8)
```

To add a robot, the user adds one file, `Robot_Models/<name>.json` (§5.6). An optional joint-limit
table can come with it. Without one, ψ is chosen by manipulability alone.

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
     Robot_Models/Planar4R.json.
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

On a 6 = n = m arm, a posture (elbow up or down, wrist flipped) is an isolated joint-pose, one
joint-solution-vector. On a redundant arm those isolated joint-poses still exist: fix ψ, and q(ψ)
gives a finite set, one per **branch**. But as ψ moves, each one slides along the self-motion
manifold. The question is whether two of today's postures are still different once ψ can move.

- **Branches are an artifact of the chart.** Two branches of q(ψ) merge where det(J_s) = 0
  (feasibility §3). At such a point the arm can pass smoothly from one branch to the other. So two
  branches that meet like this are **one** connected piece of the self-motion manifold, and the
  two postures they carry are joined through the self-motion: the arm can move from one to the
  other without moving its end effector.
- **Disconnected pieces are genuinely different postures.** A self-motion manifold can have
  several components, and nothing connects them while T is held fixed. Those are the redundant
  arm's postures. Burdick (1989) showed that components occur and bounded their number by the
  solution count of a comparable non-redundant arm. *(Check the exact statement of the bound
  before citing it.)* For a planar 4R the self-motion of a reachable T is one or two closed loops.

So the hybrid path's rule still holds, with "posture" read as "component": **IKBT returns every
distinct optimum it finds, and lets the caller choose among them.** It does not pick a posture on
the user's behalf. In 4.0 each piece is polished separately and duplicates are merged (§4.3,
step 4), so pieces of one component that reach the same optimum report it once; building the
components themselves comes after 4.0.

### 2.4 What a redundant solve writes

For `Planar4R` with `th_1` free:

| file | describes | new? |
|---|---|---|
| `LaTex/ik_solution_Planar4R.tex` | the banner, the subspace, ψ, the conditional equations, chart singularities | new sections |
| `CodeGen/Python/IK_redundantPlanar4R.py` | **the entry point** | **new** |
| `CodeGen/Python/IK_conditionalPlanar4R.py` | the closed form q(ψ), with ψ as arguments | the one-variable generator, given kr arguments |
| `CodeGen/Python/FK_numericPlanar4R.py` | FK **and Jacobian** | unchanged |
| `CodeGen/Cpp/Planar4RCppCode/Planar4R.cpp` | all of the above, `SOLUTION_PATH = redundant` | stage S7 (§6) |

### 2.5 Calling the generated code: three functions

```python
from IK_redundantPlanar4R import *

fam  = solve_Planar4R(T, limits=None)     # ONE family dict; fam['optima'] holds one
                                          #   joint-solution-vector dict per distinct optimum (§4.3)
qs   = ikin_Planar4R_given(T, th_1)       # every branch at ONE ψ:  the closed form itself
ns   = nullspace_Planar4R(q)              # N (n×kr, J·N = 0), cond_J, cond_Js, manipulability
```

- **`solve`** is the whole answer. A redundant arm has infinitely many joint-solution-vectors at
  a reachable T, so where every other path returns a list of B dicts, `solve` returns **one family
  dict** (`degeneracy_fix_plan.md` §3.2 defines both): the free joints, the closed form q(ψ),
  `ikin_given` and `nullspace` as callables, and `optima`. Each entry of `optima` is an ordinary
  joint-solution-vector dict with the common keys, `source = 'redundant'`, and `psi`, `merit`,
  `cond_Js`, `T_star` and `dist`: one optimum of the merit search (§4.3), with the piece or pieces
  that led to it. When m < 6 `solve` first projects T onto the subspace (§4.5), and `dist` is how
  far T was off (0 on the subspace). `merit` names what was maximized: manipulability, or
  manipulability × the joint-limit merit when `limits` is given. In C++ the family dict is
  `ikbt::IKFamily`.
- **`ikin_given`** is for a caller that has its own way to choose ψ. It is the same function the
  one-variable path generates, with one positional argument per free joint.
- **`nullspace`** is the analysis of one joint-pose. It reports whether the arm is near a
  singularity (`cond_J`) and whether ψ is a good coordinate there (`cond_Js`), and gives the
  null-space basis N = ∂q/∂ψ. A caller moving the arm through its self-motion uses N directly.

An **n = m < 6** arm gets one new call, `closest_<R>(T)`, returning the same dicts with `T_star` and
`dist` added, one per branch, seeded as in §1.1. Its `ikin_<R>(T)` is unchanged.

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

Today `onevar_branch` would also misread a redundant arm that reaches it. It would solve the
equations and then **root-search** an error curve that is zero everywhere (unmeasured). In the new
tree that branch *is* the redundant solver, so the case no longer exists. A planar arm with four
or more parallel axes never reaches it today: the sum-of-angles scan, run when the FK is cached,
knows sums of two or three angles and raises on a longer one (measured on Planar4R and Planar5R
in S0). S5 generalizes the scan (§5.8).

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
  of rows. `load_kinematics` loads only an arm some branch will use: until the redundant solver
  (S5) a redundant arm is not loaded at all, so neither the 6-row kinematics (RR7) nor the
  sum-of-angles scan (Planar4R) is reached, and the arm goes straight to `numeric_only`. A square
  arm whose table has more than 6 rows (a flange row on a 6-joint arm) is refused with a clear
  message until S6.
- `load_kinematics` is then an ordinary leaf. It is visible in `bt_diagram`, testable with a
  fabricated blackboard, and the same call `onevar_ik.fresh_problem()` already makes on every
  attempt.

**Cost of the move:** `ikSolver.py`, `ik_driver.load_robot()` / `init_blackboard()` /
`run_solver(R, unknowns, bt)`, the α-not-a-multiple-of-π/2 warning in `ikSolver.py` (which becomes
part of `subspace_rank`), and every test that builds a blackboard from `(R, unknowns)`. The
blackboard starts from the robot's **name** instead: `run_solver(name, None, bt)`. A test that
brings its own robot keeps `run_solver(R, unknowns, bt)`; the gate then reads the DH table from
`R.Mech`, so every caller is gated, and `load_kinematics` keeps the Robot it finds.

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
  a redundant arm, chart quality (how rarely det(J_s) vanishes) breaks ties.
- **`install_given`** is `install_known`, removing p unknowns instead of one. It writes one
  blackboard key, `given_source = {known: [...], role: 'assumed' | 'free', ...}`, replacing
  `onevar_source`. `report_gen`, `artifacts_owed()` and `generated_files_section()` read the role.
- **`numeric_only`** is the fallback when no admissible ψ gives a closed form. It writes FK, the
  Jacobian and `nullspace`, plus a `solve` built on damped least squares from multistart seeds. That
  means no closed form, but a usable artifact, so a redundant arm never leaves the user with
  nothing. Until S5 it FAILs with a clear message.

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
RR7, 10 for Planar5R.

### 4.3 Choosing a point on the self-motion manifold: one method for every kr

**The problem is stated over all n joints:**

    maximize H(q)   subject to   FK(q) = T

At a solution, ∇H has no component along the self-motion: P ∇H = 0, where P = I − J_m⁺ J_m projects
onto the null space. Equivalently, Nᵀ ∇H = 0 for any null-space basis N. These are kr conditions,
and with the m from FK they make n equations in n unknowns (Baillieul's extended Jacobian). The
condition involves no chart. The chart's gradient is dH/dψ = Nᵀ ∇H, which vanishes at exactly the
same points wherever the chart is valid, so **the free joints never change the answer, only how
the search reaches it.**

The search uses each tool where it is strong. **The chart gives the global view**: every branch,
every piece, and seeds that satisfy FK exactly. **A chart-free polish gives the optimum**,
unaffected by det(J_s) = 0. There are **no roots to find**, which is what made the one-variable
search hard. Every feasible ψ is an exact solution.

1. **Sample ψ:** a uniform grid in kr dimensions for kr ≤ 2, random points beyond (kr ≥ 3 is after
   4.0; until then such an arm gets `numeric_only`). At each sample,
   `ikin_given` gives every branch. A NaN joint-solution-vector means the branch does not exist there.
2. **Pieces:** group each branch's feasible samples into connected runs. For kr = 1 these are
   intervals; for kr = 2, grid flood-fill. For kr ≥ 3 a whole branch counts as one piece. A run
   is also cut where a watch value changes sign (§4.6): a pole leaves every sample finite, so
   feasibility alone would join the two sides of it into one piece.
3. **Polish, chart-free,** from the best sample of each piece. Step along q ← q + α P ∇H
   (gradient projection, Liégeois 1977), with P from the SVD of J_m. Then correct back onto
   FK(q) = T with the existing DLS. Stop when ‖P ∇H‖ is small. ∇H comes from finite differences of
   `jacobian()`. Near a chart singularity the polish is unaffected, while ψ-steps would shrink to
   nothing because N blows up there.
4. **De-duplicate and report.** Pieces from different branches that meet where det(J_s) = 0 are
   one component (§2.3). Their polishes typically converge to the same q, and de-duplication merges
   them. `solve`'s `optima` holds one dict per distinct optimum, with the piece(s) it came from.

**The step direction depends on a metric; the optimum does not.** P ∇H is the steepest ascent
under a Euclidean metric on q, which mixes radians and lengths on an arm with prismatic joints. That
affects the path the polish takes, not where it stops: the stationarity condition P ∇H = 0 holds
under any metric. So no joint weighting is needed for correctness.

**Why not the one-variable search (`SEARCH_CORE`).** Its doubling ladder, twin
hunt and edge probe exist to find **roots** that a grid can step over. An optimizer does not care
about a missed sliver near a domain edge: the merit there is no better than nearby. And none of
those three tools generalizes to kr ≥ 2. So the redundant search is new and smaller, and
`SEARCH_CORE` changes only by gaining the find-then-polish pass of §4.6.

### 4.4 Null space, guards and merits (feasibility §2, §4, §6)

- **N = ∂q/∂ψ = [I ; −J_s⁻¹ J_p]** (n × kr), by linear solve on J_m (the row space of J, from SVD
  when m < 6).
- **Guards:** `cond_J` = cond(J_m) and `cond_Js` = cond(J_s). Both use the Jacobian scaled by
  `L_reach`. They are advisory.
- **Merits:** manipulability w = √det(J_m J_mᵀ), and the joint-limit merit M = Π smootherstep. The
  default is w, or w·M when limits are given.

These need only `jacobian()`, so they are built and tested before any symbolic work (stage S3b).

### 4.5 Closest solution, m < 6 (subspace §3)

`closest_<R>(T, q_current, multistart)` in `IK_checked<R>.py` (C++ `closest()`), written for
every symbolic robot. DLS whose step and stopping test minimise the same scalar, `||e||`, with a
`stationary` stop where the gradient `J'e` vanishes. Seeds: the real part of every branch of the
closed form in complex arithmetic (§1.1), one slot per branch, a local minimum each; then
`q_current`; then a 32-start multistart, kept only where it beats everything found. T* = FK(q*) is
then the target for the redundant search.

### 4.6 Chart singularities: a catalog, and find-then-polish

A chart singularity is a feature of the closed form q(ψ), not of the arm. On C-Arm with `th_6`
assumed, d_1 = Pz − Px·tan(th_2) has a pole where th_2 = ±π/2, yet the true arm's cond(J) there is
18, against 15–23 elsewhere. The posture beside the pole is well-conditioned. What failed was
finding it: without the mechanism below, the one-variable search missed it in 12 of 25 targets
with th_2 1e-3 from ±π/2, and 18 of 25 at 1e-4, because a root δ from the pole sits in a basin
about δ² wide in ψ. So a chart singularity needs a seed, not a root. **Find roughly, then polish
on the true arm** (built in stage S4a; DEV_NOTES).

**Names and prior work.** A chart singularity is an *algorithmic singularity* (Baillieul 1985;
Klein, Chu-Jenq and Ahmed 1995): a singularity of the resolution scheme, here the constraint
ψ = const, not of the arm. An unconditional closed form has the same kind of thing, which
Diankov (2010, §4.1) calls a *degenerate case*: a denominator, or both atan2 arguments, vanishing
at a regular joint-pose because of which equations the solution came from. IKFast handles those at
codegen by substituting the condition, re-solving, and emitting a special-case branch. IKBT 3.0
has them unhandled: Puma, KR16, Khat6DOF, KawasakiRS007L and Srisuan11 read th_6 from r31 and r32
only, and with the tool exactly straight down every returned posture is wrong (1600 of 1600 on
Puma; all correct after a 1e-9 tilt; cond(J) about 12).

**Fix or warn.** Where the condition is clean, a joint value or an equality in T alone (cos th_2 = 0,
r31 = r32 = 0, ArmRobo's r_23 = 0), follow IKFast: substitute it and re-solve symbolically, and emit
the branch (stage S4b). Where it moves with ψ, use the runtime find-then-polish below (S4a). Where
the arm is singular, or the condition is neither, warn: the solution dict says which condition is
near, by a code in `warnings` (stage S4c). The unconditional symbolic path
gets the same check and polish in S1, as the opt-in wrapper `solve_<R>(T, repair=True)`, which
leaves the pure closed form `ikin_<R>` untouched (`degeneracy_fix_plan.md` §3.1).

**Finding and sorting them** (codegen; built in S1 for the report's *Degenerate conditions*
section, `degeneracy_fix_plan.md` §3.5). Map every watch value to joint space: replace each solved
variable by a joint of q, each `r_ij`/`Px` by FK(q), and the parameters by `pvals`. If D(q) takes
both signs over a few hundred random joint-poses, it vanishes somewhere (joint space is
connected). Otherwise drive D, or (x, y) together, to an exact zero with Gauss–Newton. At the
zero, cond(J) of the true arm tells an arm singularity (cond ≈ 1e16: wrist th_4, Px² + Py² for
th_1) from a degenerate case or algorithmic singularity (normal cond: C-Arm's cos th_2, the th_6
formulas above). The report lists each one with its class; it calls the second class *formula
only*, which covers a degenerate case of an unconditional closed form and a chart singularity of
a conditional one. IKFast finds its conditions at compile
time too; whether it separates them from arm singularities is unchecked.

The places where q(ψ) misbehaves come from a short list of forms in the generated expressions:

| form in the closed form | what happens there | watch value | how the search uses it |
|---|---|---|---|
| `x / D` (and tan, sec) | pole: a joint goes to ±∞, finite at every sample | D, **signed** | sign change, bisected |
| D dividing an atan2 argument | the angle jumps by π as D flips (C-Arm th_3) | the same D | the same |
| D a factor of both atan2 arguments, or y and x → 0 together | angle undefined, swings through π | hypot(y, x) | local minimum near 0, golden-sectioned |
| `acos(a)`, `asin(a)`, a → ±1 | branch ends, two branches meet, infinite slope | 1 − a² | the domain-edge probe |
| `sqrt(u)`, u → 0 | as acos | u | the domain-edge probe |

The second and third rows need no guard of their own: a D dividing an atan2 argument is already a
denominator, and a common factor of both arguments drives the hypot to zero.

1. **Collect** (codegen). `guarded_closed_form(Robot, known=ψ)`, which S1 built for the
   unconditional closed form, guards the conditional one with ψ an input, and
   `IK_conditional<R>.py` gains `watch_<R>_given(T, ψ)`: one list of watch values per branch, in
   the positions `ikin_<R>_given` returns its rows (`SLOT_WATCHES`), a denominator's value signed.
   C++: `watch_given()`, the same guarded text against overloads chosen by the `GivenWatch` buffer.
2. **Locate.** On the search's own grid, bisect each denominator's sign change to t*, or
   golden-section a local minimum of an atan2's hypot below `WATCH_NEAR` and keep it if it reaches
   `WATCH_ZERO`. A watch value is smooth and bounded, so its zero is an ordinary crossing that any
   grid brackets. Breaks are located once per target, on the first grid.
3. **Seed.** On each side of t*, evaluate the branch on the halving ladder t* ± h·2⁻ᵏ, k = 0..39.
   Every `SEED_STRIDE`-th sample is a seed, and so is every local minimum of the error along the
   ladder: the error shows no dip near a root δ from the pole, but DLS reaches the root from a
   window of 18–25 consecutive ladder samples (DEV_NOTES).
4. **Polish.** Refine each seed with DLS against the true FK (`DLS_CORE` / `ikbt_dls.h`), finishing
   from the wrapped joints. Keep it only if it converges to `POLISH_ACCEPT` = 1e-9 L_reach, then
   de-duplicate against the search's roots, revolute joints modulo 2π. The polished q gives its own
   value of ψ.
5. **Label.** The root comes back with `degenerate` True and the break in `watch`. **Where the arm
   is singular as well** (ArmRobo's sin(th_3) = 0, cond(J) 1e7–1e18 beside it), damped least
   squares stops at points that are not solutions, each within `ACCEPT_TOL`; requiring
   convergence keeps them out.

**Why a watch value and not a signed error.** The signed error changes sign at the root and again
at the pole. With both inside one grid step, the two samples have the same sign: on y = 1/cos t
with the root 3e-3 from the pole, a 128-point grid finds neither root, and at 1e-4 a 4096-point
grid finds neither. Locating the pole from the denominator and walking out from it found both, at
every ε down to the precision limit.

In the redundant search the same watch values cut pieces (§4.3, step 2), and steps 3–4 give a seed
on each side of every cut. For kr = 2 a sign change across a grid edge marks the singular curve.

### 4.7 Special cases: solving the arm again where the formula breaks (stage S4b)

A degenerate condition is a place where the generated formula breaks while the arm itself is fine
there (*formula only* in the report's *Degenerate conditions* section). Some of them can be fixed
exactly: substitute the condition into the arm's equations and solve again. The result is a
**special case**, a second closed form that holds on the condition, as IKFast does (Diankov 2010,
§4.1). Everything else is warned about (§4.6, stage S4c).

**Clean.** A condition is clean when a simple substitution describes it:

1. **A joint at a fixed value.** The formula breaks whenever one joint is at one value, whatever
   the other joints are doing: Stanford's th_2 divides by cos th_1, so it breaks at every
   joint-pose with th_1 = ±π/2. Confirmed by trying random joint-poses with that joint held at
   that value: the formula must break at every one of them. The values to try come from where the
   catalog found the condition's zero (0, ±π/2, π for a revolute joint).
2. **A simple fact about the target.** The condition mentions only T and the arm's dimensions,
   never a joint, and can be solved for one entry of T: ArmRobo's `r_23 = 0`, Bartell's
   `r_32 = 0`, DZhang's `Px = Py = 0` (two entries).

Anything else is not clean. Whether a condition looks clean on paper does not decide it: Puma's
th_6 condition is written in four joints and T, yet the catalog found its zero at th_4 = −π, so it
is tested as a candidate joint value. A condition of the target can force a joint to fixed values
(`r_23 = 0` forces ArmRobo's th_4 to 0 or π); each value is then a case of the first kind.

**The tree.** After the symbolic or one-variable branch has succeeded, and before `report_gen`:

```
special_cases                Sequence
  optional                   a Priority with a Succeeder after it:  whatever happens inside,
                             the tree goes on, like disambiguate
    Sequence
      degenerate_catalog     the formula-only conditions of the solved closed form, evaluated
                             from the Robot (guarded_closed_form()), not from generated files
      clean_test             each one: a joint value, a fact about T, or not clean ->
                             a queue of candidates;  FAIL if the queue is empty
      RepeatUntilSuccess(bound)  repeats its child until the child succeeds
        Sequence             one pass:  one candidate
          install_condition  take the next candidate:  reload the robot, substitute, take a
                             fixed joint out of the unknowns;  the main solution is set aside
          attempt            a Priority with a Succeeder after it:  a failed solve or check
                             just means no special case for this candidate
            Sequence
              solver (special)  a fourth solver instance, its own leaf set, like onevar and hybrid
              validate_special  the check below
              record_special    keep it;  a joint the solve pinned to constants (ArmRobo's th_4)
                                pushes those values back onto the queue
          queue_done         FAIL while candidates remain (the loop goes round again),
                             SUCCESS when the queue is empty (the loop ends)
  restore_main               ALWAYS runs:  the main solution back on the blackboard for
                             report_gen (nothing to do if nothing was set aside)
```

The bound is a safety net, as on the one-variable loop: `queue_done` ends the loop, and the bound
(the cap plus the pinned values it can add) stops it if a bug ever kept the queue from emptying.
The **cap**: at most
`MAX_SPECIAL` (6) special solves per robot, each one a full symbolic solve (20–50 s measured).

**The check** (`validate_special`). The solver does not know what the condition implies, so it can
solve a joint from an equation that says nothing on the condition. Measured on ArmRobo at
`r_23 = 0`: d_6 came out 0/0, and with th_4 = 0 as well, th_3 came out as atan2(0, 0), which
sympy evaluates to `nan`, from 0 = K sin th_3, 0 = K cos th_3 with K = 0 on the condition. A
special case is kept only if no solution contains `nan` or an infinity, and its closed form
reproduces random joint-poses that satisfy the condition, every returned row reaching T, as
`check_solution_sets` checks an ordinary solve. One that fails is dropped, and the condition keeps
its warning.

**At run time: only when the caller asks for it.** Special cases are used by `repair=True` and
nowhere else, on both paths, so a caller has to opt in to the new behaviour (BH, 2026-12-06):

| call | at a target on or near a clean condition |
|---|---|
| `ikin_<R>(T)` | unchanged:  the general formula's rows |
| `solve_<R>(T)` (symbolic, checked) | unchanged:  the same rows, `degenerate`, its warning |
| `solve_<R>(T, repair=True)` (symbolic) | the special case's rows are the first seeds of repair, ahead of perturb-and-polish |
| `solve_<R>(T)` (one-variable) | unchanged:  the search, `degenerate_target` where it applies |
| `solve_<R>(T, repair=True)` (one-variable) | new:  the search, and the special case's rows added to its roots |

The repair flag works the same on both paths. A special case's rows are exact on the condition,
and within about the watch value of it near the condition, so each is polished on the true arm,
a few damped-least-squares steps, and comes back with `source` `'special'` and the warning code
`special_case`. On the symbolic path they enter repair's existing slot assignment; on the
one-variable path they join the roots and are de-duplicated with them. The generated code chooses
a special case by its watch value: below `WATCH_TOL` at T. Python and C++ alike, written from one
function each, as every other path is.

**The report** gains a *Special cases* section: each clean condition, the substitution, and the
special closed form, or why there is none (failed the check, not solvable, over the cap).

## 5. New and changed modules

### 5.1 New: `ikbtbasics/subspace.py`, rank and admissibility

`frames_from_dh(dh, pvals, vv, q)`, `generic_rank(...) -> (m, ranks_without_each_set)`, and
`likely_cause(dh, ...) -> str` for the banner. Pure analysis on the DH table, standalone, with a
self-test. `python3 -m scripts.subspace_report` tabulates n, m and the cause for all of
`ROBOT_LIST`, so the §1.2 measurement can be re-run instead of quoted.

### 5.2 New: `ikbtbasics/nullspace.py`, numeric redundancy tools

`row_space(J, m)`, `null_basis(J, free, m)`, `cond_pair(J, m, free)`, `manipulability(J, m)`,
`jl_merit(q, limits, beta)`, and `nullspace()` / `merit()`, which scale the rotation rows by `w_rot`
first. This module is the **test oracle** for the generated `nullspace`, in the role `numeric_ik`
plays for DLS. It is validated on Planar4R, whose 3×4 Jacobian and closed form with th_1 given are
checked by hand, and on the spatial test arms against the SVD null space, through
`subspace.arm_numeric()` (FK and Jacobian from the DH table, any number of rows).

### 5.3 New and changed leaves

- New `ikbtleaves/redundancy.py`: `subspace_rank`, `is_square` / `is_redundant`
  (`b3.Condition`), `numeric_only`.
- New `load_kinematics`, beside `fresh_problem` in `onevar_ik.py` or in `redundancy.py`.
- `onevar_ik.py` becomes the given-variable module: `given_rank` and `install_given`, with p and
  role. Renaming the file is optional; the role is what matters.

Every leaf gets a `test_*` fabricator and a `TestSolverNNN` class, and goes into `tests/leavestest`.

### 5.4 Changed: `numeric_ik.py`, `dh_analysis.py`, `Cpp_src/ikbt_dls.h`, `ikbt_pose_error.h`

- `L_reach()` replaces both `W_ROT_DEFAULT` and `length_scale()`, for the rotation weight and
  for every tolerance, watch scale and sampling range that scales with the arm (subspace §3).
  `w_rot` has no default in the numerics. Against the checked-in record it moved nothing.
- The metric is the 2-norm of the residual, and DLS has a `stationary` stop (two levels:
  `STATIONARY_REL` = 1e-8 each pass, `STATIONARY_FLOOR` = 1e-6 once no step improves). The `--dls`
  pin turns every other trial of an m < 6 arm off its subspace.

### 5.5 New: `ikbtfunctions/output_redundant_python.py`

Writes `IK_redundant<R>.py` (`solve`, `nullspace`, the search, the merits). Like the one-variable
module, it imports `IK_conditional<R>` and `FK_numeric<R>`, stands on numpy alone, and its
`__main__` picks a random joint-pose and prints the seed. `output_python.output_python_code(...,
known=)` takes a list. With one symbol it writes today's file, plus `watch_<R>_given` (§4.6).
`SEARCH_CORE` gains the locate-seed-polish pass and is emitted with `REFINE_CORE`, so the
one-variable output changes on purpose.

### 5.6 Robot models: `Robot_Models/<name>.json` (stage S0)

**One file per robot**, named for the robot, in `Robot_Models/` at the repo root (source, like
`LaTex_src/`). `ik_robots.py` keeps `robot_params(name)`, with the same signature and five-element
return value, and reads the file; every caller is unchanged. What stays in code: the `_HT`
hybrid-test alias, `number_unknowns()`, and the hybrid path's derived arms, which
`install_simplified` builds in memory.

```json
{
  "name": "Puma",
  "notes": ["Note: Puma is used for tests so mods to this table",
            "may break ikbtleaves.updateL.TestSolver007", ...],
  "dh": [["0",     "0",   "d_1", "th_1"],
         ["-pi/2", "0",   "0",   "th_2"],
         ...],
  "vv": [1, 1, 1, 1, 1, 1],
  "unknowns": ["th_1", "th_2", "th_3", "th_4", "th_5", "th_6"],
  "params": ["d_1", "a_2", "a_3", "d_3", "d_4"],
  "pvals": {"d_1": 0.6, "a_2": 0.432, "a_3": 0.0203, "d_3": 0.1245, "d_4": 0.432},
  "joint_limits": null,
  "length_note": "optional: why an unusual total length is right"
}
```

- **DH cells are strings**, parsed by `sp.sympify` in a fixed namespace (`pi` and the file's own
  symbols), never `eval`: cells such as `pi/2 + B` (Wrist) and `-l_3` are expressions. A `pvals`
  entry is a number, or a string such as `"pi*75/180"` evaluated to a float. The table has as
  many rows as the arm needs, which is what S6 builds on; until S6 the loader pads to six rows.
- **`notes`** (a list of strings; an optional `source` string too) carries what the Python comments
  carried (provenance, issue numbers, warnings), since JSON has no comments. The converter copied
  each robot's comments there.
- **A file describes the robot only.** Which tests run it is a **test-robot-set**: a list of
  robot names, hard-coded where it is used, with a comment saying why those robots. A robot can be
  in several sets or in none. `ROBOT_LIST` (`ik_robots.py`) is the full set, which `robot_tests
  --full`, `numerical_closed_loop_sol_check` and `axis_triple_check` run; `QUICK_ROBOTS`
  (`robot_tests.py`) is the quick set, one robot per path through the tree; `REDUNDANT_ROBOTS`
  (`ik_robots.py`) is the S0b test arms. Issue4 is in none of them (run time; `DEV_NOTES.md`).
- **`joint_limits`** is an n×2 list or `null`. `mechanism.jlims` is filled from it or deleted.
- **The loader validates, and an invalid file stops the run.** `robot_params()` prints every
  problem it finds in the file, not only the first, each with the file, the field and what to
  change, before any FK work. It does so by raising one exception type (`RobotModelError`), not
  by `quit()`: `ikSolver.py` and `fkOnly.py` print it and exit with status 1, and a test run records
  that robot as invalid and goes on to the next. Invalid means the robot cannot be built as
  written:
  - the file is not JSON, or a required field (`dh`, `vv`, `unknowns`, `params`, `pvals`) is
    missing;
  - a DH cell does not parse, or a row does not have four cells;
  - `vv` does not have one entry per DH row;
  - a DH symbol is neither an unknown nor in `params`;
  - an unknown appears in no DH cell;
  - `name` differs from the file name.

  A parameter listed but used nowhere, or with no `pvals` entry, is legal today (code generation
  emits `XXXXX` for the second, on purpose) and stays a printed note, not a stop. Two current
  robots are invalid by these rules (roadmap, S0a): Sims11, which S0a fixes by dropping its
  unread seventh `vv` entry, and 27W_5p3, converted as it is for a user who needs it to fix.
- **A mistyped name** prints the closest names (`difflib.get_close_matches`, standard library;
  a different case alone, `puma`, is matched too). This is in `robot_params()`, so every script
  that takes a robot name gets it.

S0a converts every robot with a one-time script, and its test is exact equality: for every robot,
the old and the new `robot_params()` return the same sympy matrices, lists and dicts, so the FK
pickles stay valid (`dh_tables_match()`) and `--full --diff` is clean. Equality is checked against
the parsed file before validation, so it covers 27W_5p3 too, and Sims11's `vv` differs only by
the dropped entry. The script then retires
the definition blocks in `ik_robots.py`.

New test robots (S0b):

- **Planar4R** (kr = 1): the test arm of every stage from S3a.
- **Planar5R** (n = 5, m = 3, kr = 2): exercises kr = 2, the grid flood-fill of §4.3, in S5.
- **RR7**, the 7-joint anthropomorphic arm of Kreutz-Delgado et al. (1990), and **Panda7**, the
  Franka Panda with all 7 joints, and **RailPanda8** (Panda7 on a linear rail, n = 8, kr = 2), solved
  in S6; their ranks and banners from S3a. DH tables and
  values are in the roadmap, stage S0. A Kinova Gen3 can follow (its datasheet is in `IKdocs/`).

Planar4R, Planar5R, RR7, Panda7 and RailPanda8 are added in S0b as the test-robot-set
`REDUNDANT_ROBOTS`, and each moves to `ROBOT_LIST` when the tree solves it.

### 5.7 Changed: `output_latex.py`

New sections: *Manipulator subspace* (the banner text, n, m, kr, the cause), and *Redundancy
parameterization* (ψ, why `given_rank` chose it, chart singularities). *Calling the IK* (built in S1) gains the
family dict's keys. The *Files Produced* section
and `artifacts_owed()` change together.

### 5.8 Changed: `kin_cl.py`, `ik_classes.py`, n-row kinematics

`T_01..T_56`, `w_00..w_66`, `range(6)`, `MEQN_SPLITS`, the symbol table to `th_6`, the
sum-of-angles to `th_456`, and the 6×6 `jnum` all become length-n structures (feasibility §9),
for any n, with no special case for 7. An arm with n < 6 may have n rows or keep its fixed
spare rows, as today. This is mechanical but wide, and it **blocks the arms with n > 6 and
nothing else**, with one exception: **sums of angles of any length are needed in S5**, because
Planar4R and Planar5R have four and five consecutive parallel axes, so that piece is done there.
Because the gate needs no FK (§3.3), every other stage goes ahead without the rest.

### 5.9 Later: C++ counterparts

`output_cpp_redundant.py` writes the redundant section of `<Robot>.cpp`, whose `solve()` returns
an `ikbt::IKFamily` (`degeneracy_fix_plan.md` §3.2). The search goes in a
generic `Cpp_src/ikbt_redundant.h` (callbacks, like `ikbt_search.h`). `cpp_closed_loop_check`
gets `--redundant`.

### 5.10 Tests and tooling

- **`numerical_closed_loop_sol_check`** gets a redundant mode, detected from `IK_redundant<R>.py`:
  - Soundness: FK(q) = T for every returned q, and at random feasible ψ.
  - Completeness: setting ψ to q*'s free joints reproduces q* on some branch.
  - Null space: J·N ≈ 0, N agrees with a finite difference of q(ψ), and N agrees with the SVD null
    space by angle.
  - Off-subspace (m < 6): the distance is a local minimum, not zero.
- **Chart singularities (§4.6, built in S4a):** the pole toy `test_ovgI`, beside `IK_TOY_EDGE`:
  a root 1e-3 from a pole with an error rising as 1/distance toward it, which the search first
  misses without watch values and then finds with them. A bare 1/cos, or an atan2 swing alone,
  needs no toy: the error stays unimodal around the root and golden section finds it.
  `numerical_closed_loop_sol_check --breaks` measures completeness on targets built beside every
  break that moves with the assumed variable (random targets land there about 6 times in
  10,000), and `cpp_closed_loop_check --onevar` compares the languages there.
- **`robot_tests`:** the quick test-robot-set (`QUICK_ROBOTS`) gains Planar4R.
- **`bt_diagram`:** redraw.
- **Docs:** `TESTING.md`, `USER_MANUAL.tex`, `CPP_API.md`, and the CLAUDE.md architecture section.

## 6. Stages

The stages, their order and their dependencies are listed in `IKBT4_status_and_roadmap.md`, which
owns the numbering. This design is built in:

| stage | delivers, from this document |
|---|---|
| **S0** | S0a: every robot as `Robot_Models/<name>.json`, the validating loader, did-you-mean; S0b: Planar4R, Planar5R, RR7, Panda7, RailPanda8 (§5.6) |
| **S3a** rank gate | `subspace.py`, `subspace_rank` and the banner, `is_square` / `is_redundant`, `load_kinematics` moved into the tree, `numeric_only` stub (§3, §5.1, §5.3). Until S5 the given slot holds today's `onevar_branch` behind `is_square`, so a redundant arm reaches the `numeric_only` stub and its message |
| **S3b** null space | `nullspace.py`, validated on the planar arms (§4.4, §5.2) |
| **S3c** closest | `L_reach`, DLS metric and `stationary`, `closest_<R>`, the real-part seed measurement; **declared record change** (§1.1, §4.5, §5.4) |
| **S4a** locate, seed, polish | `watch_<R>_given`, locate-seed-polish in `SEARCH_CORE` and `ikbt_search.h`, the pole toy, `--breaks`, C-Arm near-pole measurements (§4.6); reuses S1's catalog, guards and polish |
| **S4c** warn | warning codes on every path; the ψ-dependence classification; the one-variable warning at a degenerate condition of T alone (§4.6) |
| **S4b** special-case branches | symbolic special-case branches where a degenerate condition is clean: a joint value, or an equality in T alone (§4.7) |
| **S5** redundant solver | `given_rank` / `install_given` with p and role, `IK_conditional` with p arguments, `IK_redundant<R>.py` and its family dict, report sections, closed-loop redundant mode; `numeric_only` filled in; sums of angles of any length (§3.4, §4.3, §5.5, §5.7, §5.8, §5.10) |
| **S6** more than six joints | kinematics for any n, RR7, Panda7 and RailPanda8 end to end, with the measurements listed in the roadmap (§5.8) |
| **S7** C++ | `ikbt_redundant.h`, `output_cpp_redundant.py`, `--redundant` (§5.9) |

S3a is worth doing on its own. Even before anything can solve a redundant arm, a mistaken DH table
gets a plain explanation before the FK starts, instead of minutes of futile search. And every
report states m.

## 7. Open questions

1. `given_source` replacing `onevar_source`, and the file rename `onevar_ik.py` → `given_ik.py`:
   now, or keep the old names?
2. A `--free th_1` override of `given_rank`: wait until a robot needs it?
