# Degenerate cases in the symbolic path: fix plan for v3.0.1

*Plan only, no code yet. Measurements of 2026-11-22, from generated code on `KinRedunancy`, whose
code generation is identical to `release-3.0`.*


{BH: below: the term "row" is underspecified.  I think "solution-joint-vector" is a better term. }
## 1. The problem

A closed form can break at a joint-pose where the arm is regular, because of which equations it was
taken from: a denominator vanishes, or both atan2 arguments do. Diankov (2010, §4.1) calls these
**degenerate cases** and has IKFast emit special-case branches for them. IKBT 3.0 does not treat
them. At the exact condition it either returns a **wrong** posture (atan2(0, 0) = 0) or **drops**
a real one (1/0 → non-finite row). Near the condition it loses digits, about 1e-16 / D.

Random targets never hit an exact zero, so every existing check passes. Targets people actually
command hit them all the time (at least when they play around in joint space).:

{BH: In many practical situations, users simply avoid degenerate poses by tweaks to the robot base position,
the environment, or both.  Generate a new section in the report which lists the 
degenerate poses for a given manipulator in some useful form. We should also generate code that conveniently 
returns the condition number of the Jacobian for any inverse kinematics joint-solution-vector.}

| target family | today |
|---|---|
| tool pointing exactly straight down (Puma, KR16, Khat6DOF, KawasakiRS007L, Srisuan11) | every returned posture wrong (1600 of 1600 on Puma); all right after a 1e-9 tilt |
| joints at multiples of π/2, FK snapped to clean 0/±1 | wrong rows on 20 of 26 robots tested (Puma 182 of 480, Stanford 380 of 480); the generating q missing on regular joint-poses (Bartell 76 of 80, Sims11 52 of 80, Wachtveitl 49 of 49) |
| all 24 axis-aligned orientations, 6-joint arms | wrong rows on 8 of 9 robots; real postures dropped |

The arm is well-conditioned at these joint-poses (cond(J) 2 to 30), so the failure belongs to the
formulas, not to the arm.

## 2. Is there enough to fix it? Yes, measured

**Perturb-and-polish.** A degenerate condition has measure zero, so a target moved by about 1e-7
misses it. The closed form at the moved target is right to about 1e-9. One damped-least-squares
polish against the true FK takes each of those rows back to the exact target. Seeds come from three
places:

1. every finite row of `ikin(T)`, including the wrong ones;
2. three targets T' with T's rotation turned by 1e-7 about a random axis and its position moved by
   1e-7;
3. around every posture found so far, T' = FK(q + 1e-7·r): reachable by construction.

{BH: regarding "perturb-and-polish", I want to maintain a clear boundary between pure symbolic solutions 
and one-variable, hybrid, and other IKBT results which include at least some numerical component.  
Since most of the "pure symbolic" solutions have some degenerate cases, we should generate clearly 
separable code artifacts so that the "pure symbolic" result can be used on its own.}

Prototype results (`numeric_ik.solve_numeric`, 30 iterations, de-duplicated with angle wrap):

- **6-joint arms: fully fixed.** On regular π/2 joint-poses the generating q is recovered every time
  (Puma, KR16, Khat6DOF, KawasakiRS007L, Srisuan11, Stanford, DZhang, Parkman13, Panda, UR5: 0
  missing). On axis-aligned targets the polished sets are complete, and larger than the closed form
  gives even at a 1e-9 tilt (KR16 344 vs 286 postures, Srisuan11 528 vs 194), because a 1e-9 tilt
  is close enough to degenerate to lose rows itself. {BH: explain the nature of this fix.}
- **Fewer than 6 joints: mostly fixed.** Bartell 76 → 0, Axtman13 20 → 0, DZhang 32 → 0. Residual
  misses: Wachtveitl 18 of 49, Palm13 7 of 80, Sims11 6 of 80, Mackler13 and MiniDD 1 each. All
  five have prismatic joints and recover q on every generic target, so the residual is degeneracy.
  Step D0 investigates it. {BH: this section needs clear definitions for <right-arrow> and "x of y" metrics.
  What do they mean?}
- **Arm-singular joint-poses** (cond(J) > 1e8, about half of π/2 targets: th_5 ∈ {0, π}): the
  generating q is one point of a continuum, so the test asks only for some valid posture. It gets
  one on nearly every target.

**The rest already exists.** DLS in both languages (`numeric_ik.py`, the hybrid path's emitted
`REFINE_CORE`, `Cpp_src/ikbt_dls.h`). FK and Jacobian modules for the true arm, written on every
path. `dc_rewrite()`, which already instruments acos/asin/sqrt at the point of use. The
symbolic-path IKFast layer (substitute the condition and re-solve) is **not needed for correctness**
and is left out of v3.0.1.

## 3. Design

**3.1 The contract.** {BH: re-write this paragraph for clarity}  
Every row `ikin_<R>(T)` returns reproduces T (pose error below a tolerance).
Today it returns every finite row unchecked. Rows that fail are repaired, or else dropped.
Signature unchanged. A `repair=True` keyword (C++: `bool repair = true`) turns repair off for a
caller who wants only the raw closed form. Then the FK check still runs, and failing rows are
dropped.

**3.2 Trigger.** The fast path costs one FK per returned row. Repair runs when:

- a finite row fails the FK check (a wrong posture), or
- a degeneracy flag is raised (a dropped or imprecise posture). For this, `dc_rewrite()` also
  swaps `atan2(y, x)` → `atan2_dc` and every negative power `D**-k` → `inv_dc(D)**k`. They raise
  the flag when the argument or both atan2 arguments fall below a tiny threshold relative to
  their scale, and return the ordinary value. `inv_dc` also returns NaN for 1/0 in both languages.
  {BH: check the following edit}
  This  closes a bug described in CLAUDE.md: "Still open 1 (python's `ZeroDivisionError` vs C++ `inf`)".

Measure the trigger rate on random targets; it should be about zero.

**3.3 Repair.** Seed, polish, accept and de-duplicate as in §2, then return the union with the rows
that already passed. Every accepted row has passed the same FK check, so repair can only add
correct postures.

**3.4 Generated code.**

{BH: again, I would like symbolic solutions to be returned as they currently are.  Then an optional 
wrapper could include the new trigger-repair numerical modules.  I would like to preserve the clear
separability of symbolic and hybrid methods.}
- **Python.** `IK_equations<R>.py` imports its sibling `FK_numeric<R>.py`, which is already written
  on the symbolic path (precedent: `IK_onevar` and `IK_hybrid` import siblings). It emits
  `REFINE_CORE` verbatim and so still stands on numpy alone. If the FK module is missing (a solve
  with incomplete `pvals`), `ikin` behaves as today and says so once.
- **C++.** `<Robot>.cpp` already contains `fk()` and `jacobian()`. `SYMBOLIC_HEADERS` gains
  `ikbt_dls.h`. `atan2_dc` and `inv_dc` go in `ikbt_types.h`, beside the NaN convention.
- **Unchanged:** `ikin_given` on the one-variable path keeps every row in place (the search indexes
  branches by position), and the hybrid path's Phase II already polishes.

**3.5 Out of scope for v3.0.1:** the one-variable near-pole completeness gap and the symbolic
special-case branches (both `redundancy_design.md` §4.6, phase P1s), and the codegen-time
classifier in the report. {BH: explain why these are out-of-scope}

## 4. Tests

- **A degenerate-target mode** in `check_solution_sets`, `numerical_closed_loop_sol_check` and
  `cpp_closed_loop_check` (`--degenerate`), with three families:
  - π/2 joint-poses, snapped;
  - the 24 axis-aligned orientations at reachable positions (6 joints);
  - tool straight down.

  Pass means sound always, the generating q recovered at every regular joint-pose, and some valid
  posture at every arm-singular one.
- **Two toys** beside the existing ones: an atan2(0, 0) closed form and a 1/0 closed form. Each
  first asserts that today's `ikin` is wrong or empty, then that repair is right.
- **`robot_baseline --gate`** runs the degenerate mode on its six robots. **`--full --diff`**: the
  generated code changes for all 32 robots by design. The recorded outcomes must not change except
  in the degenerate columns.
- **`cpp_expr_check`** covers `atan2_dc` and `inv_dc` case by case, as it does acos/asin/sqrt.
- **Timing:** `ikin` on generic targets before and after, and the repair cost on degenerate ones.

## 5. Phases

| phase | delivers |
|---|---|
| **D0** harness | the degenerate mode in `check_solution_sets` (it reproduces §1 and becomes the gate); investigate the n < 6 prismatic residuals; settle the tolerances and the flag threshold |
| **D1** python | `atan2_dc`/`inv_dc` in `dc_rewrite`, FK check + repair in `output_python`, toys, all robots regenerated, `--full --diff` |
| **D2** C++ | the same in `output_cpp` and `ikbt_types.h`, `--degenerate` in `cpp_closed_loop_check`, parity with python |
| **D3** docs | CLAUDE.md (the contract; Still open 1 and 3 closed), USER_MANUAL (what `ikin` now guarantees, the `repair` switch), CPP_API.md, TESTING.md, DEV_NOTES.md (these numbers) |
| **D4** release | on `release-3.0`, tag v3.0.1, merge forward into `main` and `KinRedunancy`. `main` differs from `release-3.0` only in report code, so no conflict is expected |

## 6. Risks

- **The n < 6 residuals** (D0). {BH: clarify "cannot reach them" i.e. cannot reach WHAT?}  
If the seeds above cannot reach them, the fallback for an empty or
  short answer is a small DLS multistart on the true arm. That is slower, but only on a measure-zero
  set of targets.
- **What to return at an arm singularity.** Polish lands on some members of a continuum. Document
  that the rows there are representatives, not the full set.
- **Tolerances.** The accept tolerance and the flag threshold must be in the arm's units
  (`w_rot_for`, the same scale the hybrid path uses).
- **Cost.** One FK per row on every call. Expected small next to the closed form, and measured in D1.

## 7. Decisions for you

1. Repair on by default (recommended), or opt-in?  

{BH: opt-in as described above.  Handle three
levels:  1) symbolic solution with no degenerate case handling, no warnings 2) symbolic solution near degeneracy with 
warnings. 3) symbolic solutions with trigger/repairs as above. Mode 3 should also have warnings. 
Let's return a warnings list (which could be []) for all IK returned joint-vector-solutions.  

Thinking more about this: let's design a dictionary containing all info about an IK joint-solution-vector 
including warnings and relevant properties of an 
IK solution.  For every joint-solution-vector, return a dictionary which includes:

  joint-solution-vector : [1xn floats],
  JacobianCondition : 1 float, # Jacobian matrix condition number at that pose 
  DegeneracyWarning : True/False # Identify joint solutions which are degenerate and pole location
  <others??>

  This dictionary could be very useful for application code.
  }

2. Should `ikin` also report which rows were repaired (an optional second return value), or stay a
   plain list? {BH: see above}
3. Version: v3.0.1 on `release-3.0` (recommended), or fix on `main` only?   {BH: go with v3.0.1}
