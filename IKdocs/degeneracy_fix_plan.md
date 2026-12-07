# Degenerate cases in the symbolic path: design (stage S1, v3.0.1)

*Built and released as v3.0.1 (2026-12-04). The numbers in §1 and §2 come from the prototype
that motivated the design (2026-11-22). Measurements of the built code, the tolerances, and the
decisions made while building it are in `DEV_NOTES.md`, "Degenerate cases: checked and repaired
IK modes".*

*Stage ids (S1, S1a … S1e, S2, S4) are defined in `IKBT4_status_and_roadmap.md`, which owns the
numbering for all the planning documents.*

**Terms.** A **joint-solution-vector** is one complete joint vector q returned by an IK call: one
element of the list `ikin_<R>(T)` returns, and one row of `solListMatrix`. Its **branch** is the
index of that row, which says which version of the closed form produced it. A robot's closed form
has a fixed number of branches, B (the number of rows of `solListMatrix`), and **every IK call
returns B joint-solution-vectors, one per branch, in branch order**, whatever the target. A branch
that cannot give a value at T holds NaN (§3.1).

## 1. The problem

A closed form can break at a joint-pose where the arm is regular, because of which equations it was
taken from: a denominator vanishes, or both atan2 arguments do. Diankov (2010, §4.1) calls these
**degenerate cases** and has IKFast emit special-case branches for them. IKBT 3.0 does not treat
them. At the exact condition it either returns a **wrong** joint-solution-vector (atan2(0, 0) = 0)
or **drops** a real one. Division by an exact zero gives `inf` in both languages when T holds
numpy floats (python adds a RuntimeWarning), and `inf` can come out the far side as a finite,
wrong angle (`atan2(inf, x)` = π/2). When T holds plain python floats it raises
`ZeroDivisionError` instead, which loses every vector of the call. Near
the condition it loses digits, about 1e-16 / D.

Random targets never hit an exact zero, so every existing check passes. Targets people actually
command hit them often: a tool pointed straight down, or joints at round values while jogging in
joint space.

| target family | today |
|---|---|
| tool pointing exactly straight down (Puma, KR16, Khat6DOF, KawasakiRS007L, Srisuan11) | every returned joint-solution-vector wrong (1600 of 1600 on Puma); all right after a 1e-9 tilt |
| joints at multiples of π/2, FK snapped to clean 0/±1 | wrong joint-solution-vectors on 20 of 26 robots tested (Puma 182 of 480, Stanford 380 of 480); the generating q missing on regular joint-poses (Bartell 76 of 80, Sims11 52 of 80, Wachtveitl 49 of 49) |
| all 24 axis-aligned orientations, 6-joint arms | wrong joint-solution-vectors on 8 of 9 robots; real ones dropped |

The counts are defined in §2.1. The arm is well-conditioned at these joint-poses (cond(J) 2 to 30),
so the failure belongs to the formulas, not to the arm.

**Two ways to live with it, and IKBT supports both.** Many users never command a degenerate target:
they move the robot base, the fixture or the task so that the arm stays away from it. They need to
know **where** the degenerate conditions are, and a new report section lists them (§3.5). Users who
do command such targets need IK that is right there, and an opt-in repaired mode gives it (§3.4).

## 2. Is there enough to fix it? Yes, measured

### 2.1 What the counts mean

Three target families (the tests of §4 use these three, plus random targets as a control):

- **π/2 joint-poses**: q0 with every revolute joint at a multiple of π/2 and prismatic joints at
  random values. T = FK(q0), with every entry within 1e-12 of 0 or ±1 snapped to it.
- **Axis-aligned**: the 24 rotations that map base axes onto base axes, at reachable positions.
- **Tool straight down**: tool z-axis exactly along −z of the base.

Four counts:

- **wrong, "x of y"**: x returned joint-solution-vectors whose FK misses T by more than the
  acceptance tolerance, out of y returned, summed over the family's targets.
- **missing, "x of y"**: x targets at which the generating q0 is not among the returned
  joint-solution-vectors (compared modulo 2π), out of y targets tested.
- **"a → b"**: the same count before repair (a, today's `ikin`) and after it (b), on the same
  targets.
- **postures**: distinct accepted joint-solution-vectors, summed over a family's targets.

### 2.2 Perturb-and-polish, and why it works

A degenerate condition is a property of the formula and holds only on a measure-zero set of targets.
So:

1. **Move the target slightly.** At T' about 1e-7 from T the condition no longer holds, and the
   closed form is valid there. Its joint-solution-vectors at T' lie within about 1e-7 of the true
   ones at T, because the arm is well-conditioned (a small change in end-effector-pose needs only a
   small change in joint-pose).
2. **Polish against the true arm.** Damped least squares on the true FK, seeded from each of those
   vectors, converges in a few iterations to an exact joint-solution-vector at T. DLS never
   evaluates the closed form, so the formula's degeneracy cannot affect it, and a seed 1e-7 away is
   deep inside the convergence basin when cond(J) is 2 to 30.

Seeds come from three places:

1. every finite joint-solution-vector of `ikin(T)`, including the wrong ones;
2. three targets T' with T's rotation turned by 1e-7 about a random axis and its position moved by
   1e-7;
3. around every joint-solution-vector found so far, T' = FK(q + 1e-7·r), which is reachable by
   construction.

Source 3 matters where two branches meet at T (an acos argument of exactly ±1). There a branch
exists for some tilt directions and not others, so a single T' can miss it. Perturbing a found
joint-pose instead of the target always lands on a reachable T'.

Prototype results (`numeric_ik.solve_numeric`, 30 iterations, de-duplicated modulo 2π):

- **6-joint arms: fully fixed.** On regular π/2 joint-poses the generating q is recovered at every
  target (0 missing on Puma, KR16, Khat6DOF, KawasakiRS007L, Srisuan11, Stanford, Parkman13,
  Panda, UR5). On axis-aligned targets the polished sets are complete, and **larger than the closed
  form gives even at a 1e-9 tilt** (KR16 344 vs 286 postures, Srisuan11 528 vs 194). The reason: a
  1e-9 tilt leaves the denominator D at about 1e-9, so the closed form's digits drop to about
  1e-16 / 1e-9 = 1e-7. Those joint-solution-vectors fail the acceptance tolerance, or an acos
  argument lands just past ±1 and the vector becomes NaN. Polishing does not depend on how close to
  degenerate the seed's formula was, so it recovers them.
- **Fewer than 6 joints: mostly fixed.** Missing, before → after: Bartell 76 → 0 of 80, Axtman13
  20 → 0, DZhang 32 → 0. Still missing after repair: Wachtveitl 18 of 49, Palm13 7 of 80, Sims11 6 of
  80, Mackler13 and MiniDD 1 each. All five have prismatic joints and recover q0 on every generic
  target, so what remains is degeneracy. The built repair adds a random multistart (§3.4), and with
  it every generating q0 is recovered on every robot (`DEV_NOTES.md`).
- **Arm-singular joint-poses** (cond(J) > 1e8, about half of the π/2 targets: th_5 ∈ {0, π}): the
  generating q0 is one point of a continuum, so the test asks only for some valid
  joint-solution-vector. It gets one on nearly every target.

**The rest already exists.** DLS in both languages (`numeric_ik.py`, the hybrid path's emitted
`REFINE_CORE`, `Cpp_src/ikbt_dls.h`). FK and Jacobian modules for the true arm, written on every
path. `dc_rewrite()`, which already instruments acos/asin/sqrt at the point of use.

## 3. Design

### 3.1 Three IK modes, in separate artifacts

An **IK mode** is a way a caller uses the generated code at run time: which function it calls, and
so how much checking and numerical repair it gets. All three modes are built in stage S1; they are
not implementation stages. The pure symbolic solution stays usable on its own. The checking and
repair, which are numerical, live in a separate module.

| mode | call | what it returns | numerics | module |
|---|---|---|---|---|
| **symbolic** | `ikin_<R>(T)` | B joint-solution-vectors from the closed form, NaN ones kept in their slots | none | `IK_equations<R>.py` |
| **checked** | `solve_<R>(T)` | B dicts (§3.2): the same vectors, NaN where a joint is undefined, with FK error, cond(J) and degeneracy warnings | FK and Jacobian evaluation only | `IK_checked<R>.py` |
| **repaired** | `solve_<R>(T, repair=True)` | B dicts, as in checked mode, with wrong or undefined vectors replaced by polished ones | DLS | `IK_checked<R>.py` |

**NaN marks only what is undefined.**

- A branch that **does not exist** at T (an acos or asin argument past ±1, a negative square root)
  is NaN in every joint. This is the arm: no joint-pose on that branch reaches T.
- A joint whose **formula is undefined** at T (a division by exactly zero, atan2(0, 0)) is NaN, and
  so is every joint computed from it, since NaN carries through the arithmetic. The joints solved
  before it keep their values. This is the formula, not the arm: a joint-pose exists, and the
  closed form cannot say what that joint is.

- **Symbolic mode** is today's `ikin_<R>` with one change in both languages: a non-finite joint-solution-vector is
  kept in its slot instead of dropped, so the count is always B (the rule `ikin_<R>_given` already follows).
  `IK_equations<R>.py` imports nothing new, gives no warnings, and has no new guards. So at an exact
  degenerate condition, symbolic mode still gives what the formula gives: atan2(0, 0) = 0, a wrong
  angle; `inf` from 1/0, which can come out as a finite, wrong angle; and in python, when T
  holds plain floats, a `ZeroDivisionError` that fails the whole call.
- **Checked mode never adds, drops or moves a joint-solution-vector.** Slot b holds symbolic mode's vector b, with
  NaN only where §3.3's guards find a joint undefined. Elsewhere it annotates exactly what symbolic mode
  returned, wrong ones included, so a user sees the closed form's own answer and how far to trust
  each vector.
- **Repaired mode is opt-in.** Every finite joint-solution-vector it returns has passed the FK check.
  Repaired ones say so, and carry the warning that made the repair necessary. A slot can still be
  NaN when its branch does not exist at T.

`IK_checked<R>.py` carries **its own guarded copy of the closed form**, `_ikin_dc_<R>(T)`, in
which every form that can degenerate goes through a guard (§3.3). It is written from the same
sympy expressions in the same run as `IK_equations<R>.py`, by `guarded_closed_form()`, which the
C++ generator shares, so the copies cannot drift apart. They give the same B vectors, to the last
bit, on every target where no guard fires. It imports its sibling `FK_numeric<R>`, which every path
already writes (precedent: `IK_onevar` and `IK_hybrid_` import siblings), and emits the DLS solver
verbatim, so it still stands on numpy alone. On a solve with incomplete `pvals` there is no FK
module, so `IK_checked<R>.py` is not written: the solve prints why, and the report has neither the
*Calling the IK* nor the *Degenerate conditions* section and does not list the file. Symbolic mode
is unaffected.

### 3.2 The returned values: a list of dicts, on every path

This section defines what every IK entry point returns, on every path, in both languages. The
symbolic path (S1), the one-variable and hybrid paths (S2) return it; S5 adds the redundant form.

**Every entry point returns a list of dicts, one per joint-solution-vector.** The common keys are
the same on every path; path-specific keys are added beside them. The list's length is B:

| path | B | from stage |
|---|---|---|
| symbolic (all three IK modes) | the branches of the closed form, fixed for the robot, in branch order, whatever T | S1 |
| hybrid | the branches of the derived arm: entry b refined from row b of its closed form, a row that does not exist at T kept with `exists = False` | S2 |
| one-variable | one per root the search accepts, so it varies with T; `branch` says which branch of the conditional closed form it came from | S2 |
| redundant | infinite, so no list: **one family dict** instead (below) | S5 |

```python
{
  'q':          np.array, n floats, chain order    # the joint-solution-vector; NaN where undefined
  'branch':     int                                # row of the closed form it came from, 0 .. B-1
  'exists':     bool                               # False: branch does not exist at T, q all NaN
  'undefined':  [joint names]                      # NaN because a formula is undefined (§3.1); [] if none
  'source':     'symbolic' | 'repaired' | 'onevar' | 'hybrid' | 'closest'   # ... | 'redundant' (S5)
  'alternates': [dict, ...]                        # repaired mode: further valid vectors seeded from this branch
  'fk_error':   float                              # sqrt(||dp||^2 + (w_rot*theta)^2) of FK(q) against T; NaN if q has NaN
  'cond_J':     float                              # §3.6
  'degenerate': bool                               # any watch value below threshold (§3.3)
  'watch':      [ {'variable', 'form', 'condition', 'value'}, ... ]   # which formula, and where
  'warnings':   [str, ...]                         # [] when clean; one plain line per problem
}
```

The rotation weight `w_rot` is `L_reach`, half the arm stretched out (`dh_analysis.L_reach()`),
and L in every tolerance below is the same length (`redundancy_design.md` §5.4).

`exists` and `undefined` tell apart the two kinds of NaN of §3.1, which a caller handles
differently: a branch that does not exist is the arm, and nothing will reach T on it; an undefined
joint is the formula, and repaired mode will find the joint-pose.

`watch` is the **location** of a degeneracy: which variable's formula, which form (a denominator,
an atan2 pair), the condition written out (`r_31 = r_32 = 0`), and its value here. `warnings` is the
same thing written for a person, plus anything else worth saying:

```
th_6: atan2(r_32, -r_31) has both arguments ~3e-17 (condition r_31 = r_32 = 0)
FK check failed: fk_error 2.1e-03
repaired from branch 3 (DLS, 4 iterations)
arm singular: cond_J 4e+12, q is one of a continuum of joint-solution-vectors
```

On the one-variable and hybrid paths the common keys `undefined`, `alternates` and `watch` are
`[]` and `degenerate` is False (S4 adds watch values to `ikin_<R>_given`). `fk_error` is
re-measured from the returned q on every path; on the hybrid path a refinement that did not reach
`REFINE_TOL` (1e-9) says so in `warnings`, and on the one-variable path so does a root found when
the search reached `MAX_SAMPLES`. The hybrid entry points: `ikin_<R>_approx(T)` returns the derived
arm's B rows, NaN rows in place (the seeds); `refine_all_<R>(T)` refines every row, entry b with
`branch = b`; `refine_seed_<R>(T, q_seed)` refines one seed and returns one dict, `branch = -1`.

**Path-specific keys**, beside the common ones:

| key | path | meaning |
|---|---|---|
| `known_value` | one-variable | the assumed variable's value at this root |
| `n_samples` | one-variable | the grid resolution the search settled at |
| `q_seed` | hybrid | the joint-pose DLS started from: the derived arm's row b, or the caller's seed |
| `iterations` | hybrid | DLS iterations |
| `T_star`, `dist` | m < 6 (`closest_<R>`, and the redundant optima) | the closest reachable end-effector-pose, and how far T is from it |
| `psi`, `merit`, `cond_Js` | redundant optima | the free joints' values, the merit there, cond(J_s) |

**Redundant arms: one family dict.** A reachable T has a kr-dimensional family of
joint-solution-vectors, so B is infinite and no list can hold them. `solve_<R>(T)` returns one dict
that describes the family: the closed form q(ψ), the methods that move along it, and the optima
the merit search found, each of those an ordinary joint-solution-vector dict.

```python
{
  'source':     'redundant'
  'm', 'kr':    int, int                           # subspace dimension, degree of redundancy
  'free':       [joint names]                      # the free joints ψ, kr of them, chain order
  'equations':  {joint name: [str, ...]}           # the closed form q(ψ), as python expressions, as in the report
  'ikin_given': callable (T, *psi) -> [q, ...]     # every branch at one ψ, NaN ones kept in their slots
  'nullspace':  callable (q) -> (N, cond_J, cond_Js, manipulability)
  'T_star':     4x4 array;  'dist': float          # T itself and 0 when T is on the subspace
  'merit':      str                                # what the search maximized
  'optima':     [dict, ...]                        # one joint-solution-vector dict per distinct optimum
  'warnings':   [str, ...]
}
```

**C++.** A dict has no direct C++ equivalent, so each becomes a struct in `Cpp_src/ikbt_types.h`,
standard library and Eigen only: `IKSolution` and `Watch`, and from S5 `IKFamily`.

- a joint-solution-vector dict is `ikbt::IKSolution`, and the list is
  `std::vector<ikbt::IKSolution>`. Every key is a member of the same name: `q` an
  `Eigen::VectorXd`, `watch` a `std::vector<ikbt::Watch>` (`variable`, `form`, `condition`,
  `value`), `undefined` and `warnings` `std::vector<std::string>`, `alternates`
  `std::vector<ikbt::IKSolution>`. **One struct for every path**: the path-specific keys are members
  too, holding an unset value (NaN, −1, empty) on a path that does not fill them, where a python
  dict leaves them out. So code that reads the common members is the same on every path.
- the family dict is `ikbt::IKFamily`, with the same data members, `equations` as a
  `std::map<std::string, std::vector<std::string>>`, and the two methods as `std::function`
  members bound to the namespace's own `ikin_given()` and `nullspace()`.

**One table defines the keys**, `ikbtfunctions/solution_keys.py`: each key's name, python type,
C++ type, the paths that fill it, and a one-line meaning. The generated docstrings and
the report section below are written from it, and `TestSolver036` holds `ikbt::IKSolution` to it
member for member, so they cannot disagree. `cpp_closed_loop_check --degenerate` compares the two
languages' checked modes slot for slot.

**The manual defines the returned values; the report points there.** Every report has a section,
*Calling the IK: what it returns*, beside *Files Produced*: the entry points and B for this robot's
path (the number, on the symbolic path). The keys and the warning codes are defined once, in the
USER_MANUAL's *Return values* and *Warning codes* tables, which the section names;
`TestSolver036` fails if the manual lacks a row for any key or code in the table.

### 3.3 Watch values, recorded by the guards

At code generation, `guarded_closed_form()` walks each solution expression's sympy tree and wraps
every form that can degenerate in a **guard**. The guard computes what the form computes, and
also records the form's **watch value**, its distance from the degenerate condition, relative to
a scale fixed at codegen:

| form | guard | watch value | an exact zero |
|---|---|---|---|
| `x / D` (any negative power) | `x / den_w(D)` | \|D\| / scale | NaN: the joint is `undefined` |
| `atan2(y, x)` | `atan2_w(y, x)` | hypot(y, x) / scale | NaN: the joint is `undefined` |
| `acos(a)`, `asin(a)` | `acos_w`, `asin_w` | 1 − a² | below zero: the branch does not `exist` |
| `sqrt(u)` | `sqrt_w(u)` | u / scale | below zero: the branch does not `exist` |

A branch with a watch value below `WATCH_TOL` (1e-8) is `degenerate`. The digits a formula loses
there are about 1e-16 / value, so a branch flagged at that threshold is still good to about 1e-8.
Each slot knows which watch values its branch uses, including those of its sum-of-angles
intermediates, so a slot's `watch` and `warnings` name only its own formulas.

**`den_w` returns D itself**, so the guarded copy does the same division as `ikin`, `x / D`,
never `x * (1/D)`. The two round differently, and a degenerate condition amplifies that into a
different joint.

**The guards exist only in the guarded copy.** `IK_equations<R>.py` and C++ `ikin()` are written
without them. The C++ guards are in `Cpp_src/ikbt_checked.h`. So at an exact degenerate
condition the 1/0 of §1 is NaN in checked and repaired modes, and stays `inf` (or
`ZeroDivisionError`) in symbolic mode, as documented.

### 3.4 Repair (repaired mode)

**Repair runs only where it is needed:** when some slot is `degenerate`, or when no slot passes
the FK check (`fk_error` below `ACCEPT_TOL` = 1e-6 L, L = L_reach). A closed-form
row that misses T away from any degenerate condition is a spurious branch of the solve, not a
degeneracy (DZhang, Mackler13, MiniDD, Panda, Parkman13 have them at every target); it is left
alone, with its "FK check failed" warning. So on random targets repair never runs, and checked
and repaired modes cost the same.

Seed and polish as in §2.2: DLS on the true arm to `POLISH_TOL` = 1e-12 L in at most 30
iterations, from every seed. Where those seeds still leave a degenerate slot undefined or wrong,
a multistart of 32 random joint-poses, 100 iterations each, follows. The random numbers restart
on every call, so a call is deterministic; python and C++ draw different numbers, so their
repaired modes agree in what they find, not bit for bit.

Every seed comes from some branch b, either at T or at a perturbed T', and **a polished vector
goes back to the slot of the branch that seeded it**:

- the best one from b, if it passes the FK check, replaces slot b's vector, with
  `source = 'repaired'`;
- further distinct ones from b go into slot b's `alternates`, each a full dict. They occur where the
  answer is not isolated, at an arm singularity (a continuum) or where two seeds from one branch
  split.

So the list keeps its B slots, and nothing found is thrown away. Two slots may hold the same
vector, as they can where two branches meet. Every accepted vector has passed the same FK check,
so repair can only add correct joint-solution-vectors.

The one-variable path got the same repair in S4d: near a degenerate condition of T alone
(ArmRobo's `r_23 = 0`), `solve_<R>(T, repair=True)` runs the search at a target moved 1e-7 off
the condition and polishes its roots back onto T.

**How this relates to IKFast.** Diankov (2010, §4.1) names the problem and solves it
symbolically. When IKFast's generator finds a formula that can degenerate (a denominator, or an
atan2 whose arguments can both vanish), it substitutes the condition into the arm's equations,
solves them again, and emits that second solution as a branch. At run time the generated code
tests how close T is to each condition and takes the special branch when it is close enough.

IKBT's repair goes after the same failures from the other side: numerically, at run time, and
without solving the arm again. The idea is not new. A degenerate condition is a set of measure
zero, so a small random move almost surely leaves it. This "move to a generic point" is standard
in numerical algebraic geometry (Sommese and Wampler 2005), and polishing a nearby estimate
against the true FK is ordinary damped-least-squares IK (Nakamura and Hanafusa 1986; Wampler
1986). What is specific to IKBT is the combination: the closed form's own answer at the moved
target is the seed, the watch values decide when to run the repair, and every result is checked
against the true FK.

| | IKFast special cases | IKBT repaired mode |
|---|---|---|
| when the work is done | at code generation, minutes per condition | at run time, only at a degenerate target (Stanford: 50–80 ms per call in python) |
| what comes out | an exact closed form valid on the condition | a joint-solution-vector polished to `POLISH_TOL` (1e-12 L) |
| conditions covered | those that can be substituted and solved again ("clean": a joint at a fixed value, an equality in T) | any condition where the arm itself is regular, clean or not |
| near the condition | neither formula is exact in a thin band beside it | the same repair applies, since the watch value triggers it below `WATCH_TOL` |
| at an arm singularity | the special branch may still give an answer | the answer is not isolated, so repair returns some members of the continuum, with a warning |
| cost to the caller | none extra; always on | opt-in (`repair=True`); checked mode only reports |
| can miss | conditions it did not find or could not solve | a branch that exists for only some directions of the move (mitigated by seeding around found vectors and a 32-start multistart, §3.4) |

We built IKFast-style special cases too (branch `S4b-special-cases`, December 2026). On Stanford
they recovered exactly the joint-solution-vectors that repair already recovered, at the same
run-time cost (`DEV_NOTES.md`, "Special cases in repaired mode: Stanford"). What they add is an
exact closed form on the condition, not correctness. Because they also add a fourth solver
instance and a subtree to the BT, they are deferred until a robot needs them.

### 3.5 Report section: Degenerate conditions

A new section, for users who place the arm to avoid them. One entry per watch value, from the same
catalog as §3.3:

- **which variable** and which formula, with the condition written out, in end-effector-pose terms
  where it uses only T (`r_31 = r_32 = 0`) and in joint terms where it uses solved joints
  (`cos(th_2) = 0`, so `th_2 = ±π/2`);
- **a plain reading** for the common patterns: `r_31 = r_32 = 0` and `r_13 = r_23 = 0` both mean
  "tool z-axis parallel to the base z-axis (pointing straight up or down)"; `Px = Py = 0` means
  "wrist centre on the base axis". A short pattern table; anything else is printed as the
  condition alone;
- **its class**, found numerically at codegen: map the watch value to joint space, drive it to
  zero by a bounded pattern search from random joint-poses (inside the box the repair samples, at
  most 20000 moves, about 1 s per robot), and evaluate cond(J) there. **Arm singularity** (cond ≈ 1e16: the arm itself
  loses a direction, and no formula can avoid it) or **formula only** (normal cond: the arm is fine
  there, and repaired mode handles it). The example joint-pose is printed with it;
- or "no zero found", when the watch value never vanishes on the arm.

The section also goes into `graphs/<R>_degenerate.txt` as plain text, so it can be read
without LaTeX.

### 3.6 Jacobian condition number

`cond_<R>(q)` beside `jacobian_<R>(q)` in `FK_numeric<R>.py`, and `cond()` beside `jacobian()` in
C++. It is written on every path, because every path writes the FK module. The rotation rows are
scaled by `w_rot` = L_reach, the weight DLS uses, so the number does not depend on the arm's
size.
It is σ_max/σ_min over the min(n, 6) singular values, which is right while m = n, as for every
current robot. A redundant arm's dicts report cond(J_m) instead (`redundancy_design.md` §4.4),
since on an arm with m < n the plain number is infinite everywhere.

### 3.7 Generated code

- **Python.** `IK_equations<R>.py` (symbolic mode, NaN joint-solution-vectors kept in their slots, otherwise unchanged) and the
  new `IK_checked<R>.py` (checked and repaired modes, with its own guarded copy of the closed form).
- **C++.** `<Robot>.cpp` stays one file per robot. `ikin()` keeps NaN joint-solution-vectors in
  their slots, as python does, and calls nothing numeric; `ikin_array()` fills every row. Beside
  it, a checked section (`output_cpp_checked.py`): `watches()`, the watch table; `ikin_dc()`, the
  guarded copy; `checked_arm()`, everything the generic code needs to know about this robot; and
  `solve(T, bool repair = false)`, returning `std::vector<ikbt::IKSolution>` (the struct of §3.2,
  in `ikbt_types.h`). The guards and the generic check and repair are in
  `Cpp_src/ikbt_checked.h`, which uses `ikbt_dls.h`. `cond()` sits beside `jacobian()` on every
  path.
- **Other paths:** `ikin_given` on the one-variable path, which already keeps every vector in place,
  and the hybrid path's Phase II, which already polishes. Phase I (`ikin_<R>_approx`) now hands it
  B seeds, NaN ones included; Phase II already reports a non-finite seed as `'q': None`, and its
  `index` becomes the branch number.
- **Callers inside IKBT** that iterate over `ikin_<R>` skip NaN joint-solution-vectors: `check_solution_sets`,
  `numerical_closed_loop_sol_check`, `cpp_closed_loop_check`.
- **Files Produced.** `output_latex.generated_files_section()` and
  `robot_tests.artifacts_owed()` both gain `IK_checked<R>.py`, together.

### 3.8 Out of scope for v3.0.1, and why

v3.0.1 is a fix release: it makes the answers users already get trustworthy, and adds only the
report and the wrapper that say how far to trust them.

- **The one-variable near-pole gap** (CLAUDE.md Still open 2). It is a different failure: the search
  misses joint-solution-vectors, and nothing it returns is wrong. The fix changes the search
  algorithm itself (`SEARCH_CORE`, `ikbt_search.h`) and moves the one-variable path's recorded
  outcomes, and it shares code with the redundant search. So it goes in stage S4, reusing the
  watch values built here.
- **IKFast-style special-case branches.** Repaired mode is already correct at the condition. A special
  branch means running the solver again with the condition substituted, minutes per condition, and
  adding branches to `IK_equations<R>.py`, which changes symbolic mode and B. Its gain is a purely symbolic
  answer at the condition. Built and then deferred in S4 (§3.4, "How this relates to IKFast").
- **The dict format on the one-variable and hybrid paths.** Both already return dicts, with
  different keys (`IK_onevar`'s `q` is a dict of joint names; `IK_hybrid_`'s is an array).
  Unifying them renames keys callers use today, so it goes in stage S2, which ships with 4.0.

## 4. Tests

- **`--degenerate`** in `numerical_closed_loop_sol_check` (python, `scripts/degenerate_targets.py`)
  and `cpp_closed_loop_check` (C++), over the three families of §2.1 and random targets as the
  control. Any breach fails the robot:
  - every mode returns exactly B slots, on every target;
  - checked mode holds symbolic mode's vectors slot for slot, NaN only where a guard fired, and
    flags every wrong one;
  - repaired mode never returns a vector that misses T without a warning, recovers the generating
    q0 at every regular target, and returns some valid joint-solution-vector at every
    arm-singular one;
  - C++ checked mode equals python's, value for value, NaN included.
- **Toys** (`TestSolver035`): an atan2(0, 0) closed form and a 1/0 closed form, each wrong in
  symbolic mode, flagged in checked mode and right in repaired mode; and a regular target that
  repair leaves untouched.
- **`robot_tests --full --diff`**: all robots regenerated, every recorded outcome unchanged; the
  record gains the `checked` artifact.
- **`cond()`** is covered by `cpp_closed_loop_check --fk`, elementwise against python.
- **Timing** is printed by both `--degenerate` checks, per mode and family.

## 5. Sub-stages of S1

All done.

| stage | delivered |
|---|---|
| **S1a** harness | `--degenerate` in `numerical_closed_loop_sol_check` (`scripts/degenerate_targets.py`); the tolerances |
| **S1b** python | the key table and *Calling the IK* section, NaN joint-solution-vectors kept in `ikin_<R>`, the guards and `IK_checked<R>.py` (checked and repaired modes), `cond_<R>`, the *Degenerate conditions* section, toys, all robots regenerated |
| **S1c** C++ | the same in `<Robot>.cpp`, `ikbt_types.h` (`IKSolution`, `Watch`) and `ikbt_checked.h`; `--degenerate` in `cpp_closed_loop_check` |
| **S1d** docs | CLAUDE.md, USER_MANUAL, CPP_API.md, TESTING.md, DEV_NOTES.md |
| **S1e** release | merged into `main`, tested there with main's own post-3.0 work (User Manual, `--long` report), tagged v3.0.1 on `main`; `release-3.0` fast-forwarded to the tag; merged forward into `KinRedunancy` |

## 6. Limits

- **An arm singularity has a continuum of answers.** Repair lands on some members of it. The
  warning says so, and the vectors there are representatives, not the full set.
- **Spurious branches stay.** A row that misses T away from any degenerate condition is flagged,
  not repaired (§3.4).
- **Callers of `ikin_<R>` outside IKBT** now get NaN rows where they used to get a shorter list.
  The README and USER_MANUAL say so, with the one-line test (`np.all(np.isfinite(q))`).

## 7. Decisions

Settled:

1. **Repair is opt-in**, in three IK modes (§3.1), and the pure symbolic `ikin_<R>` stays a separate
   artifact.
2. **Every path returns a list of dicts, one per joint-solution-vector** (§3.2), with a warnings list
   that is `[]` when clean. A redundant arm, whose B is infinite, returns one family dict instead.
   C++ uses one struct, `ikbt::IKSolution`, for every path, and the report defines the keys.
3. **v3.0.1**, tagged on `main` (§5, S1e).
4. **Every mode returns B slots, in branch order** (§3.1). NaN marks only what is undefined, and
   repaired mode's extra vectors go into the seeding slot's `alternates`.
5. **The closed form in `IK_equations<R>.py` gets no new guards.** The guards appear only in
   the guarded copy (§3.3).
6. **Symbolic mode keeps NaN joint-solution-vectors in v3.0.1.** Code that chooses among the B vectors
   already rejects all but one; rejecting a NaN one is a one-line addition.
7. **Separation is by function in C++.** `<Robot>.cpp` stays one file per robot: `ikin()` is the pure
   symbolic answer and calls nothing numeric, while `solve()` and the generic
   `Cpp_src/ikbt_checked.h` hold the numerics. In python the separation is by module.

8. **Repair runs only at a degenerate target, or where no slot is right** (§3.4).
9. **Tolerances relative to the arm's length L**: `ACCEPT_TOL` 1e-6 L, `POLISH_TOL` 1e-12 L;
   `WATCH_TOL` 1e-8 (watch values are already relative); `SINGULAR_COND` 1e8; `PERTURB` 1e-7.

The names, as built:

| # | name | what it is |
|---|---|---|
| N1 | `IK_checked<R>.py` | python module for checked and repaired modes |
| N2 | `solve_<R>(T, repair=False)` | entry point for the checked and repaired modes; C++ `solve(T, bool repair = false)` |
| N3 | `_ikin_dc_<R>(T)` | the guarded copy of the closed form, inside N1; C++ `ikin_dc()` |
| N4 | `WATCHES`, `SLOT_WATCHES` | the watch table and each slot's entries in it; C++ `watches()`, `checked_arm()` |
| N5 | `cond_<R>(q)` | Jacobian condition number, in `FK_numeric<R>.py`; C++ `cond()` |
| N6 | `den_w`, `atan2_w`, `acos_w`, `asin_w`, `sqrt_w` | the guards |
| N7 | `ikbt::IKSolution`, `ikbt::Watch` | C++ structs for the dict and its `watch` entries |
| N8 | `Cpp_src/ikbt_checked.h` | the C++ guards and generic check and repair |
| N9 | `ikbt::IKFamily` | C++ struct for the redundant family dict (S5) |
| N10 | `ikbtfunctions/solution_keys.py` | the one key table (§3.2) |
| N11 | *Calling the IK: what it returns* | the report section (§3.2) |
| K1 | `q` | the joint-solution-vector |
| K2 | `branch` | slot number, 0 .. B−1 |
| K3 | `exists` | False when the branch does not exist at T |
| K4 | `undefined` | joint names that are NaN because a formula is undefined |
| K5 | `source` | `'symbolic'`, `'repaired'` (S2 adds `'onevar'`, `'hybrid'`; S5 adds `'redundant'`) |
| K6 | `alternates` | repaired mode's further valid vectors from this branch |
| K7 | `fk_error` | pose error of FK(q) against T |
| K8 | `cond_J` | Jacobian condition number at q |
| K9 | `degenerate` | any watch value below `WATCH_TOL` |
| K10 | `watch` | list of `{variable, form, condition, value}` |
| K11 | `warnings` | list of plain-language strings, `[]` when clean |
