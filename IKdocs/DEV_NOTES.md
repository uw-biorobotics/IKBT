# IKBT Developer Notes

Rationale, measurements, and rejected alternatives that used to live in source comments.

The source files say **what the code does**. This file says **why it ended up that way** —
dated decisions, numbers someone measured once, and designs that were tried and abandoned.
Nothing here is needed to read or modify IKBT; it is here so the source can stay short.

For what to run and what each test asserts, see [TESTING.md](TESTING.md).
For release history, see [oldNews.md](oldNews.md).

---

## Contents

**Pipeline and entry points** — [`ikSolver.py`](#iksolverpy), [`ikbtfunctions/ik_driver.py`](#ikbtfunctionsik_driverpy)

**Kinematics and numerics** — [`ikbtbasics/numeric_ik.py`](#ikbtbasicsnumeric_ikpy), [`ikbtbasics/kin_cl.py`](#ikbtbasicskin_clpy), [`ikbtbasics/eqn_sanity.py`](#ikbtbasicseqn_sanitypy), [`ikbtbasics/dh_analysis.py`](#ikbtbasicsdh_analysispy)

**The behavior tree and its leaves** — [`ikbtfunctions/bt_assembly.py`](#ikbtfunctionsbt_assemblypy), [`ikbtleaves/symbolic_loop.py`](#ikbtleavessymbolic_looppy), [`ikbtleaves/assigner_leaf.py`](#ikbtleavesassigner_leafpy), [`ikbtleaves/onevar_ik.py`](#ikbtleavesonevar_ikpy), [`ikbtleaves/comp_detect.py`](#ikbtleavescomp_detectpy), [`ikbtleaves/invariant_gen.py`](#ikbtleavesinvariant_genpy), [`ikbtleaves/parallel_triple.py`](#ikbtleavesparallel_triplepy), [`ikbtleaves/tan_solver.py`](#ikbtleavestan_solverpy), [`ikbtleaves/disambiguate.py`](#ikbtleavesdisambiguatepy), [`ikbtleaves/updateL.py, ikbtbasics/ik_classes.py`](#ikbtleavesupdatelpy-ikbtbasicsik_classespy)

**Report and code generation** — [`ikbtfunctions/progress.py`](#ikbtfunctionsprogresspy), [`ikbtfunctions/texwidth.py`](#ikbtfunctionstexwidthpy), [`ikbtfunctions/subexpressions.py`](#ikbtfunctionssubexpressionspy), [`ikbtfunctions/output_python.py`](#ikbtfunctionsoutput_pythonpy), [`ikbtfunctions/ik_robots.py`](#ikbtfunctionsik_robotspy)

**Robot models and test harness** — [`scripts/robot_tests.py`](#scriptsrobot_testspy), [`scripts/expected.py`](#scriptsexpectedpy), [`scripts/check_solution_sets.py`](#scriptscheck_solution_setspy)

---

## ikSolver.py

**`PERFORMANCE_OUTPUT`.** Measured across the robot set, 37–85% of a solve's wall clock is
inside `sp.simplify()`. The sympy meter prints a line per slow call, which is the only output
that can appear *during* a blocking simplify — `symbolic_loop`'s per-pass line cannot print
until the pass returns. Left off by default because in an ordinary run it buries the per-pass
progress lines it sits between.

**Per-robot debug blocks.** ikSolver.py used to end with roughly 200 lines of commented-out
per-robot debug setup. `build_default_bt()` now returns a `nodes` dict, so any node's `BHdebug`
can be set by name from a caller; the commented blocks were deleted.

**Solution-set finding is at version 3.** Version 2 was tree-based and went through
`R.notation_collections` / `matching.matching_func()`. That path is gone;
`create_solution_set()` replaced it, called exactly once by the `output_gen_full` leaf.

---

## ikbtfunctions/ik_driver.py

**Why the pipeline is a module of functions.** It used to run at module level inside
ikSolver.py, so importing any part of it triggered a full solve and a second front end
would have had to copy all of it.

**Why equation width is measured, not predicted** (`write_latex_fitted`). Two cheap proxies
were tried and both failed on real data:

- *Character count.* A 439-character equation overflows the page while a 2030-character one fits.
- *Operation count.* Brad's `th_3` is 25 operations with 12 in each `atan2` argument — under every
  threshold tried — and its typeset line is 144 pt too wide.

Width is a property of the typeset line, not of the expression, so `pdflatex` is asked. `Craig417`
needed three shortening passes: shortening one equation exposes another.

`slack_pt = 6.0` exists because Stanford has one box 3.7 pt over, about one character wide.
Restructuring a readable equation to win that back trades it for a folded one.

**Reporting must never cost the report.** The width loop degrades to pass 1 on any failure —
missing `pdflatex`, LaTeX error, timeout — because the pass 1 report is already written and
already correct, merely wide.

---

## ikbtleaves/symbolic_loop.py

**Why this leaf owns its own loop** instead of using `b3.RepeatUntilSuccess(solveRoutine, 10)`.
`RepeatUntilSuccess` returns FAILURE when it exhausts its loops, and a FAILURE at the top of a
Sequence aborts the Sequence — so once anything sits downstream of the solver (codegen, or the
hybrid branch), a loop-exhausted *partial* solve would be discarded even though IKBT has always
reported partial solves. Wrapping the decorator in `Priority([..., Succeeder()])` hides the
real failure too, leaving the tree unable to tell "solved nothing" from "ran out of passes".
Owning the loop in ordinary Python lets `tick()` choose its exit status and answer the one
question the rest of the tree needs: did the symbolic solver get anywhere?

**`require_complete = True`** (BH, 2026-08-23). A closed form for 1 of 7 joints is not inverse
kinematics, so the node must not report SUCCESS for it and let a report be written. It was
`False` — SUCCESS whenever *any* variable was solved — which was indistinguishable from `True`
until Issue4's derived arm came in at 1 of 7, the first partial solve in the robot set.

Nothing is discarded by this: `set_solved()` has already mutated the solved unknowns, so the
partial result is still on the blackboard and available to any caller. Only the tree's verdict
changes. *Future work:* use a partial result deliberately — solve what is left numerically in
the lower-dimensional space the solved variables leave behind.

**`progress = True`.** This node is the only place that knows both the pass number and the
budget, so it is the only place that can print "pass 4 of 10" — the answer to "is this stuck or
just slow". Set it False in tests that assert on captured output.

---

## ikbtbasics/numeric_ik.py

**Measured on Puma**, seeded by perturbing a pose generated by its own FK:

| perturbation | converged | mean iterations |
|---|---|---|
| 0.05 rad | 10/10 | 3.0 |
| 0.20 rad | 10/10 | 4.0 |
| 0.50 rad | 10/10 | 5.6 |
| 1.00 rad | 10/10 | 10.2 |
| 2.00 rad | 10/10 | 19.2 |

The error sequence is quadratic — `1.9e-01  1.6e-02  3.4e-04  1.0e-07  2.3e-15` — which is
what says the step is a real Gauss-Newton step and not merely a descent direction.

At the Puma **wrist singularity** (`th_5 = 0`, joints 4 and 6 colinear) it still converged
10/10. An undamped Newton step is singular there by construction, so this is the damping
earning its place; plain gradient descent would have made that failure mode permanent.

**Why damped least squares and not plain gradient descent.** `dq = J'(JJ' + lam^2 I)^-1 e`
behaves like Newton away from singularities and degrades *gracefully* to gradient descent as
`lam` grows. That graceful degradation is the whole point at a 6R wrist singularity.

**Two properties checked once, relied on since.**

1. `T_06` (4×4) and `J66` (6×6) are already pickled for all 32 robots, and their free symbols
   are exactly the joint variables plus the params in `pvals`. No new symbolic computation.
2. Sum-of-angle symbols cannot appear in `T_06` or `J66`. This is structural, not statistical
   (BH): every link carries exactly one joint variable, so a DH link transform has nothing for
   a `th_23` to be. SOA terms arise *within* the FK equations as the SOA scan rewrites them,
   and that rewriting lands in `matrix_equation.Ts`, not in the product `T_06` or in `J66`.
   So there is nothing to re-check when robot 33 arrives. (BH notes an SOA simplification
   *candidate* could in principle appear in a Jacobian term; finding it would be of minimal
   benefit, so nothing looks for one.)

**`pvals` used not to be uniformly numeric.** Craig417 and Raven-II are the only robots whose
alpha is not a multiple of π/2, so they are the only ones for which `forward_kinematics()`
invents `ca_i`/`sa_i` at all. It used to write the *strings* `'np.cos(al_1)'` /
`'np.sin(pi/4)'` into `pvals`, and those symbols really are in `T_06`, so they had to be
resolved rather than skipped — `dh_analysis.numeric_pvals()` *drops* them, which is right for
its own zero-tests and wrong here, because a dropped `ca1` survives as a free symbol and
becomes a spurious lambdify argument. Since 2026-09-03 `forward_kinematics()` evaluates them,
so every pval on every robot is a number; `pvals_numeric()` remains as the guard and
`_lambdify_checked()` refuses anything left over.

**Cold-cache cost.** `TestSolver022` runs in ~1.5 s with warm FK pickles. Its first ever run
took minutes, because it was the first thing in the suite to load Craig417 and Raven-II and
their FK had to be computed and cached.

---

## ikbtbasics/kin_cl.py

**Why `set_solved()` has a re-entry guard.** Without it, a second solve gave the variable a
duplicate column in the version matrix and inflated the solution count: ICP5p5_A21 solved
`th_1` twice and reported 12 versions where 3 is right; Parkman13 the same.

Returning early was not enough. A solver leaf appends to `self.solutions` and overwrites
`self.nsolutions` *before* it calls `set_solved` (`tan_solver.py` is the one that reaches
here), so by the time the guard sees the call the damage is done — `solutions` ends up longer
than `solutionNames`, and every consumer that walks `solutions` while indexing
`solutionNames[i]` runs off the end. Measured on Parkman13: `th_1` solved with 2 solutions, a
later pass proposed a third by `atan2`, and `output_latex_solution` died with `IndexError`.
Nothing caught it until 2026-09-05 because the batch runner had codegen off, so `report_gen`
never ticked.

**Version names vs. solution names.** `versionNames` used to append
`solutionNames[i % nsolutions]`, so it was just the solution names repeated — `th_3` with 4
versions reported `['th_3s1','th_3s2','th_3s1','th_3s2']`. `create_solution_set()` seeded the
first solved unknown's column from that list, putting *solution* names in column 0 of
`solListMatrix` while every other column held *version* names, and everything downstream then
referenced a `th_1s1` that is never assigned anywhere.

**Why `pvals` stores numbers, not strings** (BH, 2026-09-03). `forward_kinematics()` used to
write `'np.cos(al_1)'` into `pvals`. `numeric_ik` then had to special-case the strings, and
`output_python` emitted `ca1 = np.cos(al_1)` into generated code, which worked only as long as
`al_1` happened to be in scope there.

---

## ikbtbasics/eqn_sanity.py

**The UR5 tautology** (measured 2026-08-28) is why this module exists. The equation IKBT used
to solve `th_2` was

    0 = A*sin(th_2) + B*cos(th_2)

    A = -r_31*s5*c6 + r_32*s5*s6 - r_33*c5
    B = -(r_11*c1 + r_21*s1)*s5*c6 + (r_12*c1 + r_22*s1)*s5*s6
        - (r_13*c1 + r_23*s1)*c5

Substituting UR5's own symbolic `T_06` gives `A == 0` and `B == 0` *identically* — proved with
`a_2, a_3, d_1, d_4, d_5, d_6` left as free symbols, so it holds for every parameter value and
every pose. `th_2` does not appear in the coefficients at all; the equation reduces to
`0*sin(th_2) + 0*cos(th_2) = 0`, satisfied by every value of `th_2`.

`sinANDcos` then evaluated `atan2(-B, A) = atan2(0, 0)` and reported an answer. Across the 8
solution versions `th_2` came back as 0.000, 3.142, 2.614, 5.773 … against a true −0.600, and
**not one** of the 8 versions reproduced the pose. The robot was recorded as "solved 9/9"
throughout, because nothing checked.

---

## ikbtbasics/dh_analysis.py

The collinear case (trap 2 in the module header) is not a corner case: Stanford, Bartell,
Palm13, Srisuan11 and Raven-II all have two of three consecutive axes on the same line, so
their triples are concurrent for *any* `d_n1`, including a prismatic joint variable.

`scripts/axis_triple_check.py` exists because all three traps fail silently. It checks every
rule in the module header against numeric FK geometry across the whole robot set.

---

## ikbtfunctions/bt_assembly.py

### Why the hybrid branch is not conditioned on Pieper's condition (BH, 2026-08-31)

The old inner gate was `Sequence[no_pieper_id, ...]` — a leaf that FAILed when a triple
existed, sitting bare in a Sequence that aborts on FAILURE. It admitted the branch only for an
arm with *no* triple of consecutive joint axes that intersects or is parallel, reasoning that
an arm which *has* a triple and still failed symbolically is an IKBT defect rather than a
geometry problem, and must not be simplified. Two things are wrong with that:

- It is the same fallacy the tree avoids in the other direction. Pieper's condition is
  *sufficient* for a closed form and is not known to be necessary — which is why the *absence*
  of a triple must never gate the symbolic branch (9 of the 32 robots have no triple and solve
  completely). The mirror holds: the *presence* of a triple does not imply IKBT can crack the
  arm. Over the unsolved set, ArmRobo (triples (2,3,4) and (4,5,6)), Panda ((1,2,3)) and
  Raven-II ((1,2,3),(2,3,4),(3,4,5)) all satisfy the condition and all solve 0 unknowns. So
  for the three robots the gate turned away, its answer was "this is our bug, so you get
  nothing".
- The honest test already sits one node later. `candidate_simplifications()` skips triples that
  *already* qualify, so an arm whose every triple qualifies yields no candidate and
  `simplified_arm` FAILs by itself.

The leaf is still needed for its **output**: `pieper_latex` must be snapshotted from the TRUE
robot before `install_simplified` swaps it, and "had a triple, failed symbolically, and the
simplified arm solved" is precisely the report line that identifies a solver gap and points at
it. So it was renamed to what it now does — `pieper_geom_report`, always SUCCESS, ticked for
side effects.

The branch also used to end in `hybrid_stub`, an always-FAIL leaf whose job was to withhold
the report, because the closed form on the blackboard describes the DERIVED arm and emitting
it as the real robot is the one thing this method must never do. That is still true, but
`report_gen` now handles it: a HYBRID report and a two-phase python module, every artifact
naming the arm it describes. Withholding the answer was only right while there was no honest
way to present it.

### Solver ordering in `build_worktools()`

**`Simu_Eqn_Sol` ahead of `sc_tan`** (BH, 2026-09-03). This deliberately breaks the
"put new things last" rule: that rule keeps an *addition* behaviour-preserving, and this is not
an addition but a correction of which solver gets first refusal, so it must change results.

Measured on Chair_Helper, whose `th_2` is exactly the arcsin case. Its arcsin came from an
equation `sub_transform` had manufactured — substituting `r_13` into the `Px` equation
collapses the `cos(th_2)` terms away — while `L1` already held the canonical pair. Over 10
random reachable poses the supplementary branch was valid **0 times out of 20**: half the
advertised solution set was unusable, with nothing to say which half.

| robot | before | after |
|---|---|---|
| Chair_Helper | 2 of 4 versions correct | 2 of 2 |
| ICP5p5_A21 | 0 of 2 | 1 of 1 |

The robots already recorded complete in `scripts/expected.py` (Puma, Stanford, Khat6DOF,
Olson13, Brad, Wrist — and Pumaoffset, removed 2026-09-05 as a duplicate of Puma's DH) stay at
100%. Note that the version *counts* drop: a spurious branch that no longer exists is a
smaller solution set, so the recorded `n_solutions` moves for these robots. That is the fix
working.

**`invariantGen` last.** At `PYTHONHASHSEED=0`, Wrist / Puma / Chair_Helper / KawasakiRS007L
all produce byte-identical LaTeX with it in the tree. Promoting it (one line) measurably
produces *better* solutions — its `||P||^2` invariant subsumes the x2y2 trick, so Puma's `th_3`
goes from "x2z2 transform and sinANDcos" to plain "sinANDcos", with an identical solution
expression and one fewer dependency, hence a smaller solution set. It is not promoted because
it costs ~4.8× the time on Puma, all of it `sp.simplify()` over full FK expressions. It is also
on by default despite never yet having solved a robot that could not be solved without it,
because the leaves ahead of it fall through only when they have all failed — never, on a robot
that solves cleanly — so it costs those robots nothing.

**Why `x2y2_transform` left the tree** (measured on UR5, 2026-08-28). `invariant_gen` subsumes
it: the x2y2 trick is the `||P||^2` invariant for one particular pair of position equations,
and `invariant_gen` emits that plus `trace(R)` and the column invariants over every pair. Two
reasons it went:

- *It never fired.* Ticked 15 times over a 9-pass solve, FAILURE every time. At the decisive
  tick its pair search tested 91 pairs and accepted none: 70 died because `l1^2 + l2^2` still
  held unknowns, and of the 21 that survived, every one left *two* unknowns on the other side
  where the acceptance test demands exactly one.
- *It re-derived that dead end from scratch on every tick,* with no memo, at ~20 minutes a pass
  once the leaves ahead of it stopped short-circuiting it.

### Pass budget

`symbolic_loop`'s budget was raised 10 → 20 (BH, 2026-08-28) once the solvers began refusing
equations that constrain nothing and falling through to `invariant_gen`: a pass that used to
end in a bogus solve now ends in a restock, so real solves take more passes. Under the old
tree the deepest solve across all 32 robots was UR5 at 9 passes. A DH table is solved once,
so passes are cheap in the only currency that matters.

### Why `Priority([x, Succeeder()])` wraps the transforms

`b3.Sequence` aborts on its first FAILURE, so a failing `sub_transform` or solve subtree meant
`updateL` and `comp_det` never ran — and on a robot that solves nothing, that is every pass.
Measured: `comp_det` ticked 8 times on Puma and 0 times on KawasakiRS05L, so the tree had no
termination logic in exactly the case that needs it and ran head-first into the report
generator with an empty solution set.

---

## ikbtleaves/assigner_leaf.py

**Offer a determined variable first — the worked example.** Measured on KinovaLite's derived
arm `KinovaLite_d_5_0` (7 unknowns), `th_23` was solved 6th, *after* `th_6`. At `th_6`'s turn,
35 equations mentioning `th_23` were still held out of `L1`, so `eqns_1u` contained only three
`th_6` equations, all of the ambiguous `A*sin(th_6) + B*cos(th_6) = C` shape. `simu_id` (which
scans `eqns_1u`) found no canonical sin/cos pair and declined, so `sinANDcos_solver` fired and
returned two roots. But `th_6` is the terminal joint: given `th_1..th_5` it is unique and must
contribute a factor of exactly 1. That spurious factor of 2 doubled the solution matrix to 16
rows, 8 of them meaningless.

    solve order BEFORE:  th_1, th_3, th_2, th_5, th_6, th_23, th_4
    solve order AFTER :  th_1, th_3, th_2, th_23, th_4, th_5, th_6

    th_6  sinANDcos     nsol=2 -> simultaneous eqn nsol=1   spurious, gone
    th_5  arccos        nsol=2 -> simultaneous eqn nsol=1   wrist flip ...
    th_4  simultaneous  nsol=1 -> atan2(y,x)       nsol=2   ... moved here

`n_solutions` 16 → 8, 7/7 solved in 8 passes (was 9), closed loop 8 of 8.

The wrist's *genuine* two-fold ambiguity did not disappear — it is carried by `th_4` instead of
`th_5`, the same posture pair written the other way round, and either factorisation gives 8
rows. What disappeared is `th_6`'s, which was never real.

The full test run (31 robots) moves exactly this one robot: 1 moved, 30 unchanged. 17 of the 31
carry an SOA variable, but on the others it is already solved before its constituents are —
Puma solves `th_23` *first* from a simultaneous equation and then gets `th_2` by algebra, so
the definition's constituents are never both solved while `th_23` is still open.

**Why the rule is narrow.** A broader trigger was tried and measured.
`Robot.kequation_aux_list` is not only the SOA definitions: `invariant_gen` and
`parallel_triple` mine invariants into it, and `x2y2_transform` appends its product. On
KinovaLite the list grows from 1 entry (the pickle's `th_23 = th_2 + th_3`) to 9 during the
solve. A rule of "any aux equation with one unsolved unknown left" therefore also fires on

    Px**2 - 2*Px*d_3*sin(th_1) - ... = d_4**2 + 2*d_4*d_6*cos(th_5) + d_6**2

— a large nonlinear equation in `th_5`, where "one unknown remains" says nothing about
determinacy: `th_5` there is a cosine, worth two branches, and no leaf is guaranteed to crack
it. Measured, those broad firings changed the offer order on two of three preemptions and
changed the *outcome* on none. Widening the trigger would move solve order on 31 robots in
exchange for nothing.

**The starvation guard is mandatory.** The first version had none. Measured on KinovaLite:
`th_23` re-offered on every tick, **102 consecutive preemptions**, the solve flatlined at 2 of
7 and burned all 20 passes.

---

## ikbtleaves/onevar_ik.py

**Why the L1 count is the ranking signal (BH, 2026-09-21).** A solver leaf can only start from
an equation in ONE unknown, and the robots that fail symbolically are usually the ones with an
empty `L1`. Declaring a variable known is exactly the act that restocks it. Measured on C-Arm
(Friedman et al.'s arm), by scanning the equation lists once per candidate — milliseconds, no
sympy solving:

    nothing known     L1/L2/L3p = 0/9/54     <- nothing to start from
    freeze th_2                   4/25/34    <- ranked first, and it solves
    freeze th_6                   4/20/39
    freeze th_34                  4/24/36
    freeze th_5                   3/23/37
    freeze th_3                   2/9/53
    freeze d_1                    1/9/53
    freeze th_4                   0/10/54    <- dropped, restocks nothing

C-Arm then solves 6 of its 6 remaining variables in 33 s, in 7 passes, on the FIRST candidate.
(2026-11-21: the equation set has grown to 0/9/105; th_6 now ranks first, 4/33/77, over th_2's 4/32/78.)

**What it moved, measured 2026-09-21.** Every robot that had no exact answer, and the gate's
two hybrid arms:

    C-Arm           unsolved      -> 6/6 in 33 s,  th_2 known, candidate 1 of 3
    KawasakiRS05L   unsolved      -> 6/6 in 1.7 m, th_1 known, candidate 1
    ArmRobo         partial 2/7   -> 6/6 in 66 s,  th_3 known, candidate 1
    KinovaLite      solved hybrid -> 6/6 in 343 s, th_1 known, candidate 1
    Raven-II        unsolved      -> onevar_rank REFUSES, hybrid still gets its turn

Every one of them solved on the FIRST ranked candidate, so the fallback down the list has yet
to fire on any robot. Raven-II is the other half of the gate working: no unknown restocks a
one-unknown equation, the branch closes, and the tree falls through to hybrid exactly as it did
before. Puma and Chair_Helper are untouched -- a robot that solves symbolically never reaches
this branch.

KinovaLite is the interesting one: it no longer needs a derived arm at all. The answer is about
the REAL robot, and the numerical part drops from a 6-D damped-least-squares correction to a
1-D search.

**Nothing predicts a solve, so there is a fallback.** The count says an attempt can START, not
that it will finish, so the branch keeps trying down the ranked list. Each attempt is a full
symbolic solve, though, which is why `max_candidates` caps it at 3.

**Sum-of-angles variables are ordinary candidates.** `th_34` ranks third on C-Arm and restocks
as well as a joint does. Assuming `th_3 + th_4` known is as legitimate a one-parameter family
as assuming a joint known; the cost is that `th_3` and `th_4` must then still come out
individually, which the solver either manages or does not. Nothing has to decide that in
advance, so nothing does.

**Each attempt reloads the robot.** A failed attempt leaves `solved` flags and candidate
solution lists on the unknowns, and `solveN` / `solution_nodes` / graph edges on the Robot.
`fresh_problem()` re-reads the FK pickle instead of trying to reset them: measured at 20-30 ms
(C-Arm 0.02 s, Puma 0.03 s) against the minutes an attempt costs. It is also why the ranking
itself measures a fresh reload — the attempt that follows starts from one, so the ranking
predicts the problem the solver is actually handed, and the live Robot is never touched
(`scan_for_equations()` writes `R.l1/l2/l3p` in place).

**One solver instance, repeated by a loop.** `bt_problems()` rejects one node INSTANCE in two
tree positions, because b3 keys per-node state on the blackboard by node id. A node ticked
repeatedly by `RepeatUntilSuccess` is not that case and needs no extra leaf set. What does not
reset itself is the unscoped application state, which is why `clear_state` heads the solver and
why `onevar_candidates` / `onevar_cursor` are on its KEEP list — wiping the cursor would make
every attempt retry the first candidate.

**The search: why golden section and not something cleverer.** Near a solution the pose error is a
norm going to zero -- a V, not a parabola -- so its derivative jumps sign at the root and every
method that models curvature misbehaves there. Golden section needs only unimodality on the bracket.
80 iterations shrink a bracket by 0.618**80, which is past float resolution, at one closed-form
evaluation each; a C-Arm pose costs about 950 evaluations all told and runs in a second.

**The sampling wraps at BOTH ends, and that is not decoration.** A root at the edge of [-pi, pi) has
only one neighbour in an unwrapped scan, so it is never bracketed and never found -- a whole posture
missing from the answer, silently. The fix is a halo: the last sample repeated below SEARCH_LO and
the first above SEARCH_HI, which also means the bracket search needs no modular arithmetic.
TestSolver029's test_ovgE pins it, because nothing else would notice.

**Accept only what reaches zero.** The first version accepted the best minimum on each bracket. That
is wrong in kind: this is root finding, and a reachable pose drives a true solution's error to zero,
so a local minimum that stops above ACCEPT_TOL belongs to the shape of that branch's curve and is not
a solution. Returning one would send the arm somewhere else entirely -- worse than returning nothing.
The toy's third branch (1 + cos(t)/2, a clean minimum of 0.5) exists to pin the rejection.

**The conditional module does not print.** `output_python_code()` emits three lines of advice for a
human calling ikin once. The search calls it about a thousand times per pose: measured, 2868 lines
of output for one C-Arm solve, against 12 after. The advice is also wrong there -- a value that puts
an arcsine out of range is the search learning where that branch is undefined, which is data.

**The generated code, measured on all four, 2026-09-21** (`--quick` plus C-Arm, closed loop on):

    KinovaLite     th_1 known   8 of 8 solutions reach the pose, probe recovered
    C-Arm          th_2 known   8 of 8, probe recovered
    ArmRobo        th_3 known   4 of 4, probe recovered
    KawasakiRS05L  th_1 known   2 of 2, probe recovered

Every one chose its variable on the first ranked candidate. The last two counts are low for a
6-DOF arm, so they were checked against the knob: raising the sampling from 128 samples to 512 and
2048 finds no more solutions at that pose, which rules out the sampling artifact but says nothing
about whether the arm has others elsewhere. Recorded as measured.

**Measured end to end on C-Arm, 2026-09-21.** `solve_C_Arm(T)` on the standard probe pose returns 8
solutions, all 8 reproducing it with a pose error of 1e-16 to 1e-14, and the joint vector the pose was
built from is among them. That last part is the COMPLETENESS check, and it is the one question the
symbolic and hybrid paths cannot ask: a closed form either contains the answer or does not, but a
1-D search can step over a basin narrower than its sample spacing. `n_samples` is the knob, and
because the sampling is a van der Corput sequence, raising it re-tests nothing.

**The bound on the loop is mandatory.** `install_known` FAILs once the list is exhausted, so an
unbounded `RepeatUntilSuccess` would spin forever. It is `max_candidates + 1`: the extra
iteration is the one that discovers the list is empty.

---

## ikbtleaves/comp_detect.py

**Why the stop is two decisions and not one.** The stop used to be conditional on `ns == 0`,
which quietly meant a *partial* solve that stalled could never stop. The reason to fix that was
not speed — these are hard problems and a long solve is legitimate — but that the node was
**continuing past its own proof**. Once a pass has left the solved set and every equation pool
exactly as it found them, re-running the identical pass cannot produce a different result;
`comp_det` had already established there was nothing to do, carried on anyway, and then
reported "the budget ran out" as though the budget were the reason it stopped. That is a wrong
answer about *why* the solve ended, and it buries the real diagnosis.

Observed on Issue4's derived arm: `th_1` solved in pass 1, then nine further passes each
leaving the signature at `(1, 0, 13, 60, ...)`.

The `ns == 0` test was not redundant, though — it answers a *different* question, which is why
removing it alone would be a regression. `no_progress` means "there is nothing to report", not
"stop ticking".

**Robots that start with an empty `L1`:** ArmRobo, Issue4, KawasakiRS05L, KinovaLite, Raven-II.
Before this check the resulting `IndexError` in `make_LHS_versions()` was masking five
different robots' real diagnosis.

**Why the signature compares contents, not counts.** The count-based signature was unsound — a
pass that replaces an equation with a different one of the same count looks identical — and
that was harmless only while the stop was also gated on `ns == 0`. Opening the stop to partial
solves exposed it immediately: across all 32 robots, ICP5p5_A21 and Parkman13 went
`solved → partial`, because both complete via a pass whose pool counts happen to match the
previous pass while its contents move on. Comparing the equations costs a `str()` each — about
75 on Issue4, a few milliseconds against passes that run 80 s.

**Why a repeated signature alone is not proof of being stuck.** Traced on ICP5p5_A21:

    pass 3  solved th_1,th_3,th_4  L1=6  curr_unk=th_4  changed
    pass 4  solved th_1,th_3,th_4  L1=6  curr_unk=th_1  NO CHANGE
    pass 5+ ... goes on to solve the 4th variable

Stopping on the repeat alone took ICP5p5_A21 and Parkman13 from `solved` to `partial`.

---

## ikbtleaves/invariant_gen.py

**Yields on the shipped FK pickles** (unsolved-unknown counts):

    Puma      meqn 2   ||P||^2  ->  1 unknown:
                 a_2^2 + 2*a_2*a_3*cos(th_3) - 2*a_2*d_4*sin(th_3)
                       + a_3^2 + d_3^2 + d_4^2
    Puma      meqn 1   ||P||^2  ->  2 unknowns, or 1 after SOA back-substitution
    Kawasaki  meqn 2   ||P||^2  ->  1 unknown  (8 ops)
    KinovaLite               ->  no gain (3-4 unknowns; discarded by the threshold)

**What it costs when it runs on everything** (why the class default is off, and why it is last
in the worktools Priority rather than promoted):

    Puma        28 s -> 159 s    output byte-identical
    Kawasaki    27 s -> 126 s    output byte-identical
    KinovaLite  43 s -> >10 min  still 0 variables solved

Promoted ahead of the sin/cos solvers it *does* produce a better derivation for Puma's `th_3`
— identical solution expression, one fewer dependency, and it makes the x2y2 special case
unnecessary — but at ~4.8×, on a robot that already solved fine. No robot has yet been solved
that could not be solved without it.

## ikbtleaves/parallel_triple.py

On UR5 (2026-08-28), before the sanity check landed, IKBT reported "solved 9/9" while 0 of 8
solution versions reproduced the pose, because `th_2` came from an equation that was
identically `0 = 0` (see `ikbtbasics/eqn_sanity.py`). With that equation refused, UR5 solves
`th_1`, `th_5`, `th_6`, `th_234` and stops — exactly steps (8)–(11) of IK-Geo's Section IV-B
algorithm for this robot family. Step (12), which this leaf supplies, is the law-of-cosines
equation for the middle joint of the triple.

`x2z2_transform` and `invariant_gen` both fail on this case: the former squares pairs of raw
position equations, the latter takes `|P|^2` over the whole symbolic side with the wrist terms
still in it, and in both the cross term does not collapse.

## ikbtleaves/tan_solver.py

**Why `d1 is None` is a skip, not an assert** (Aug 2026). The code was
`assert(d1 is not None and d2 is not None)`, which was safe only while the Wilds were
unconstrained — an unconstrained Wild never fails to match, so the assert could not fire, and
unusable pairs were rejected a few lines later by the `count_unknowns()` screen. Adding
`exclude=terms` (correctly) made `match()` return None for shapes it cannot decompose, turning
that graceful rejection into a hard crash.

KawasakiRS007L was the victim. Solving `th_2` against

    0 = -Px + (l_2*cos(th_2) + l_3*sin(th_23))*cos(th_1)

fails to match because `cos(th_2)` sits inside an unexpanded product and `match()` is
structural. Before `exclude=`, the same expression matched as `{Cw: 0, Dw: <whole expr>}`,
which `count_unknowns(Dw) > 0` then rejected — same outcome, no crash.

## ikbtleaves/disambiguate.py

**Added 2026-10-16** to remove the spurious branches diagnosed on 2026-10-15 (see
[`scripts/expected.py`](#scriptsexpectedpy)): rows that satisfy the equation each unknown was
solved from but break an equation no leaf used. Plugging a row into that unused equation
symbolically does not simply give 0 or non-0. It gives an expression that vanishes for some
end-effector-poses and not others, which is why *which* rows fail rotates with the
end-effector-pose. So the leaf does not drop rows; it looks for ONE expression per unknown that
picks the right branch everywhere, by Groebner elimination over the unused equations, and
accepts it only if it reproduces the joint value at random joint-poses of the true arm.

| robot | before | after | split |
|---|---|---|---|
| Palm13 | 1/2 | 1/1 | `tan_solver` sign pair, decided by `Py` |
| Sims11 | 1/2 | 1/1 | `tan_solver` sign pair, decided by `Px` |
| Wachtveitl | 1/2 | 1/1 | `tan_solver` sign pair, `Px`, `Pz`, `r_33`, `th_3` eliminated |
| Craig417 | 2/4 | 2/2 | `+-sqrt` |
| DZhang, Mackler13, MiniDD, Parkman13 | 1/4 | 1/4 | `asin` / `pi - asin`, not resolved |
| Panda | 8/16 | 8/16 | not resolved |
| Puma, Stanford, Wrist | 8, 8, 2 | unchanged | genuine branches, correctly kept |

**Why the four 1/4 robots are not resolved** (measured on MiniDD). `th_3 = +-acos(-Py/l_4)`
and `th_4 = asin(r_23/sin(th_3))` or its supplement. No equation holds only `th_3`, `th_4` and
the end-effector-pose, so deciding `th_4` means eliminating at least `th_5`, and the search runs
out of its 20 s budget there: 40 eliminations with `th_5`, 29 of them hitting the 2 s limit, and
it never reaches `th_2` or `d_1`. A 300 s budget does not help either: 211 eliminations with
`th_5`, 138 hitting the limit, 6 giving a linear result, and all 6 failing the numerical check,
so still nothing. Allowing two extra
unknowns, or a better guess at which equations decide the branch, are the open options; both
cost solve time on every robot with a genuine pair, since a genuine pair always runs to the
budget.

**Small subsets, not every equation at once.** On Wachtveitl, all 12 qualifying polynomials in
15 variables did not finish in minutes. Every deciding system found so far uses exactly one
more equation than there are unknowns to eliminate, so subsets of n to n+2 are tried, simplest
first.

**Two bugs found the day it was added.**

- *It never ran on most robots.* Unknowns unpickled from an FK cache written before
  `unknown.unsplit` existed have no such attribute; `_target()` raised, the leaf's catch-all
  printed "skipped", and `check_solution_sets` hides solve output. `getattr(u, 'unsplit',
  None)` fixed it, and Craig417 was resolved as a result.
- *The time limit did not cover the whole elimination.* A `SIGALRM` alarm wrapped only
  `sp.groebner`. On Panda one basis took 0.5 s and the back-substitution after it ran 420-470 s,
  so the Panda check went from 40 s to 8-26 min. Found by pickling the slow call's arguments
  from a full solve and replaying the single call (2 s to reproduce instead of 9 min). Now the
  whole elimination runs in a forked child that is killed at the limit; `test_disE` checks a
  sleep and a long C-level integer power are both stopped. Panda's check is now 1m34s.

## ikbtleaves/updateL.py, ikbtbasics/ik_classes.py

**Sign-duplicate equations were common.** Measured on the shipped robots: half of
KawasakiRS05L's `eqns_2u` and a quarter of ArmRobo's were sign duplicates. Beyond inflating
every list the solvers scan, they make a pair of equations look independent when the pair
carries no new information — exactly the precondition a future elimination leaf would test.

**The equation registry (`--long`, 2026-11-14).** Designs considered, in order:

- *A `source` attribute on each `kequation`.* Rejected: `scan_for_equations()` and `updateL`
  rebuild every equation object on every pass, so the attribute would need copying through
  ~10 sites, and a missed one silently loses the trail.
- *A random code per equation (a UUID).* Fine as a label, but it cannot FIND anything: the
  rebuilt object would get a new code. Assignment has to go through a content lookup anyway,
  and a random label also changes every run, so two reports of one robot would differ in
  every reference.
- *Chosen: a content key -> a counter id.* The key is `expand(LHS - RHS)`, sign ignored. It
  matched every solver's equation on the eight robots tried (the quick six, Craig417, Arm_3)
  with no solver edited: tan's `(RHS - LHS).collect()`, algebra's `kequation(0, tmp)` and
  m7's split sums are all rearrangements that `expand` undoes. Ids are a counter, assigned
  lazily at report time, so they are reproducible and run in report order.

`disambiguate`'s RESULT is not shown as an equation (it was, briefly): the deciding
expression IS the solution printed just below it. What it used — the equations Groebner
eliminated over — is what the reader cannot otherwise see, so that is what `u.decided_by`
holds.

---

## ikbtfunctions/progress.py

**Why the meter counts calls, not expression size.** The first design printed `sp.count_ops()`
of each expression before handing it to sympy, on the theory that size predicts runtime.
Measured over Puma, KR16 and KinovaLite, it does not:

| robot | wall | simplify calls | % wall in simplify | max count_ops |
|---|---|---|---|---|
| Puma | 13 s | 22 | 52% | 33 |
| KR16 | 40 s | 69 | 85% | 46 |
| KinovaLite | 49 s | 746 | 37% | 44 |

Every expression IKBT simplifies is under 50 ops on every robot, while the call count varies
34×. Size does not discriminate a 0.025 s call from a 2.3 s one, and it never grows, so
printing it before each call would be a constant.

**What the line replaced.** `comp_detect.read_pause = 2` slept two seconds per pass so a human
could read the status wall as it scrolled by. That cost ~18 s of an interactive Puma's ~27 s
and still did not say whether anything was improving.

**Never `\r`-animated.** The sum-of-angles progress bar collapses in `logs/robot_tests/<robot>.log`
into one unreadable multi-kilobyte line, which is what made Issue4's log useless for diagnosis.

## ikbtfunctions/texwidth.py

The two proxies that were tried and failed:

- **LaTeX string length** — a 439-character equation overflows while a 2030-character one fits.
  No threshold separates them, over 160 equations from four robots.
- **`sympy.count_ops`** — Brad's `th_3` is 25 ops with 12 in each `atan2` argument, under any
  sane trigger, yet its typeset line is 144 pt too wide. A trigger low enough to catch it
  doubles the definitions in reports that were already fine (Craig417 30 → 59).

Both fail for the same reason: ops and characters are properties of the *expression*, and
overflow is a property of the *typeset line*.

**Why one environment per equation** (`output_latex.py`). For an `align` block, pdflatex
reports the overfull box against the line where the environment *ends* — `\end{align}` — not
the row that is too wide. Measured on Craig417: a 297 pt overflow reported at `\end{align}`,
which folded the wrong equation and never converged. `dmath` reports the real line, which is
why Brad folded cleanly on the first try.

## ikbtfunctions/subexpressions.py

Every long solution is a **single top-level term**, which is why the split has to descend into
function arguments:

    Craig417 th_4    root=atan2   top-level terms=1   ops=87   deps=3
    Stanford th_6    root=atan2   top-level terms=1   ops=29   deps=3
    Stanford th_5    root=atan2   top-level terms=1   ops=20   deps=3

The `K_i` prefix is chosen at run time rather than fixed because `a_2` and `a_3` are DH link
lengths in 7 of the 32 robots and `a_1` in 4 — a report would otherwise define
`a_2 = <expression>` for an arm where `a_2` is also 0.432 m. `K` is free everywhere today, but
Wrist's joints are literally named `A`, `B` and `C`.

## ikbtfunctions/output_python.py

**The old return contract.** `ikin_*()` used to return each branch as an *unlabelled* list,
ordered by sorting the version names as strings and including the sum-of-angles variables. Puma
came back 7 wide in the order `['th_1','th_23','th_2','th_3','th_4','th_5','th_6']` — `th_23`
sorts between `th_1` and `th_2` — and nothing in the module recorded that, so a caller could
not tell which entry was which joint. The values were right; the contract was unusable.

Separately, the parameter declarations used to be printed *uninindented* inside the function
body, which closed the function early:

    l_1 = 2                 <- column 0, so the def ends here
        print ( " Caution ...
    IndentationError: unexpected indent

Every generated IK module was therefore unloadable, for every robot.

## ikbtfunctions/ik_robots.py

**Why Issue4 is out of the full test run** (BH, 2026-08-24). Excluded for run time, not for
its result, which is stable when it finishes: partial (hybrid) 1/7 via `Issue4_d_5_0`
(`d_5: 0.029 -> 0`). Its duration is not stable — on identical code at `PYTHONHASHSEED=0`:
97 s, 101 s, 187 s, 246 s, and twice over 1790 s, a factor of 18. Raising the batch timeout
from 900 to 1800 s did not settle it.

Suspected, **not** confirmed: `PYTHONHASHSEED` pins hashing of `str`/`bytes` only. `unknown`
and `Robot` use the default identity hash, which moves with memory layout, so a set of them
iterates in a different order run to run — and the solver would then break ties between
equally-ranked options differently, some choices far more expensive than others. Not yet
followed up.

The robot list also used to carry five duplicates and `Chair6DOF`, which had no definition
block at all and so fell through every `if(name == ...)` and died with an `UnboundLocalError`
on `variables`. A missing comma once concatenated `'Issue4'` and `'DZhang'` into one bogus
entry, making the second robot unselectable.

---

## scripts/robot_tests.py

**Why `DEFAULT_TIMEOUT` is 1800 s and not 900.** At 900 s the record was not reproducible.
Measured over two back-to-back full test runs (32 robots), every robot came in at 1.0–1.1× except
DZhang (20.7 s → 78.9 s, 3.8×) and Issue4, which landed at 187 s, 246 s and then >900 s on
identical code at `PYTHONHASHSEED=0`. Issue4 sat close enough to the ceiling that its recorded
*status* flipped between `partial (hybrid)` and `timeout` run to run — and status is compared,
so `--diff` reported a change that had not happened. A flaky check is worse than a slow one:
it trains you to ignore it. Issue4 is now in no test-robot-set (see `ik_robots.py` above).

**Why `methods` is recorded but not compared.** The choice between two equally-good solvers
moves with any change to the tree and has repeatedly moved without breaking anything, so
`changed-method` was the diff's most frequent and least informative verdict. What a leaf change
must not alter is the *answer*, which is what `n_solutions`, `written` and the closed-loop
counts cover. `wall_s` is not compared because run time is noise.

**`RECORD_VERSION = 2`** (2026-09-05), when `scripts/bt_path_gate.py` was absorbed:
`comp_det_ticks` went, `branch` / `written` / `written_derived` / `closed_loop` arrived, and
`methods` left the compared set. `bt_path_gate.py` had been this script with codegen turned on
— same fork-per-robot, same `PYTHONHASHSEED`, same fenced JSON, same crash capture, same log
directory, about 250 duplicated lines — so it became a flag, which also generalised its
artifact assertions from five hand-listed robots to all 32.

## scripts/expected.py

### Removed, 2026-10-15

**`EXPECT`, `UNCHECKABLE` and `judge_counts()` are gone, and so is the file** (BH: "eliminate
expected.py so that our tests do not HIDE flaws"). A table of accepted partial scores is a table of
hidden flaws: it let nine robots pass with spurious branches, and kept the two whose generated code
raises out of the default robot list altogether, which is also why `check_symbolic()` had never
been seen to crash on them. Every checker now applies the same two rules to every robot that
generated IK: every returned joint vector reproduces `T` (sound), and the joint vector `T` was built
from is among them (complete). Generated IK that cannot be run is a failure. The artifact rule
(`artifacts_owed()` and friends) was never an expectation table and moved into
`scripts/robot_tests.py`, its only user. A branch-count change is still visible, as
`changed-solutions` in `robot_tests --diff`.

At removal, 21 robots pass both rules and 11 fail. In python and C++ alike:

    sound fails:    Craig417 2/4, DZhang 1/2, Mackler13 1/4, MiniDD 1/4, Palm13 1/2,
                    Panda 8/16, Parkman13 1/4, Sims11 1/2, Wachtveitl 1/2
    cannot run:     JennyGuoSp24, UR5  (UnboundLocalError: a solution contains the
                    variable it solves for -- see Future Work in CLAUDE.md)

**Why the nine are unsound.** Measured over 200 random poses per robot from the generated code:
the true joint vector is among the returned rows **200 of 200 times for every one of the nine**,
so the set is always a superset, never wrong in place. The extra rows are combinations of
branches that satisfy the equation each variable was solved from but not the remaining ones:
`asin`/`pi - asin` pairs (MiniDD, Mackler13, Parkman13, DZhang), `+-sqrt` (Craig417, Panda) and
the `atan2(y,x)`/`atan2(-y,-x)` pair that `tan_solver` emits when the common factor of both
arguments is a still-unsolved joint of unknown sign. Eight of the nine have 4 or 5 DOF, where 12
matrix equations over-determine the unknowns and the unused ones are pure constraints; on a 6-DOF
arm the same `atan2` pair is the genuine wrist flip. For Sims11, Wachtveitl, Palm13, Craig417 and
Parkman13 every bad row has the orientation exact and misses on position only. Panda (6 DOF) is
the exception that rules out a solve-time fix: which 8 of its 16 rows are spurious changes with the
pose (rows 2, 6, 11, 15 are never right; row 1 is right at 60 poses of 100).

Four of the nine were resolved by the `disambiguate` leaf on 2026-10-16; see
[`ikbtleaves/disambiguate.py`](#ikbtleavesdisambiguatepy).

**The history the table carried**, kept here because it was only in comments:

- Chair_Helper went 2-of-4 to 2-of-2 when its always-wrong arcsin branch stopped being generated;
  `total` was in the table to catch exactly that kind of branch coming back.
- KinovaLite: one-variable since 2026-09-21, hybrid before, 8 of 8 both ways. The hybrid figures:
  eight Phase I seeds converging from 43-57 mm to 1e-12..1e-9 in 4 or 5 iterations, on a derived
  arm with `d_5` zeroed.
- ArmRobo (4/4) and KawasakiRS05L (2/2) were beyond IKBT before the one-variable path. Their low
  counts are measured, not settled: raising the sampling from 128 to 2048 samples finds no more.
- Arm_3: one-variable since 2026-10-09; before, it solved symbolically and raised
  UnboundLocalError (`th_23v1`, the self-reference defect).
- Raven-II: the only hybrid robot. Derived arm `a_5: 13 -> 0`, which solves 6/6 once the
  invariants know `sa_i**2 + ca_i**2 = 1` (`invariant_gen.twist_identities`); seed error 9.8 to
  1.6e-11.
- Axtman13 left KNOWN INCOMPLETE (1 of 2 -> 1 of 1) on 2026-10-09: with all 21 matrix-equation
  splits, `th_3` is solved by atan2 instead of arcsin and the spurious branch is gone.
- KR16 (4/4) and DZhang left UNCHECKABLE on 2026-09-29 when domain errors became NaN rather than
  raises; KR16's discriminant is -202.2 at the probe and its four real postures reach it to 5.6e-16.
- Panda: symbolic since 2026-10-08 (hybrid before); over 200 random poses the source joint vector
  was among the correct branches every time, and the hybrid found no posture the closed form misses.
- Mackler13 was once uncheckable over a stray `h`, which was a typo in its DH table.

### Before removal

It replaced three hand-maintained tables over overlapping sets of the same robots:

    check_solution_sets.KNOWN_COMPLETE          9 robots, "must be 100%"
    numerical_closed_loop_sol_check.KNOWN_GOOD  8 robots, "at least N"
    bt_path_gate.EXPECTED[*]['closed_loop']     5 robots, a copy of the above

`check_solution_sets` no longer consults `EXPECT` at all (BH, 2026-09-17). Its counts were
measured at ONE fixed probe pose, and it now runs several random ones, so a recorded count could
not be met or missed reproducibly. It also did not need them: the closed loop is its own oracle.
`EXPECT` survives in `numerical_closed_loop_sol_check`, which is what `robot_tests` calls and
is where the regression check belongs. The one thing lost is `total` — a *spurious branch coming
back* leaves `good` untouched — and that check stays with the generated-code test run.

**And it is now stricter than `EXPECT` ever was**: a version that does not reproduce the pose is a
FAILURE, not a recorded floor, so the eight KNOWN INCOMPLETE robots fail it. `EXPECT` asks "did
this get worse?"; the closed loop asks "is this right?", and for Craig417 and MiniDD the answer
has always been no (BH, 2026-09-17). The two checkers disagree about them on purpose.

Multi-pose turned up something the single fixed probe had hidden: Craig417 scores 2-of-4 at every
pose, but *which* two versions fail rotates with the pose — over six random poses all four rows
fail somewhere and only two at a time. So it is not two permanently broken branches; two of the
four combinations are spurious at any given configuration and which ones depends on where the arm
is. The checker reports this itself (`WHICH ones varies by pose`), because the counts alone cannot
distinguish the two stories and the count is what a single probe gave you.

The individual poses are deliberately NOT printed. A real defect shows at essentially every random
pose, so the list is the poses tested with extra steps; `--verbose` prints each `q` when a specific
failure has to be reproduced.

Puma appeared in all three, and one carried a comment saying its 8 had been copied by hand from
another. The counts were measured 2026-08-24 (the solution/version namespace fix), 2026-09-02
(KinovaLite, hybrid) and 2026-09-03 (Chair_Helper and ICP5p5_A21, when `Simu_Eqn_Sol` was
promoted).

## scripts/check_solution_sets.py

This gap is how the solution/version defect survived: `robot_tests.py` reported Puma as
"solved 7/7" while not one of its eight solution versions could even be *evaluated* — every one
referenced a `th_1s1` that nothing ever assigns.

## ikbtleaves/sincos_solver.py, sinANDcos_solver.py, algebra_solver.py, tan_solver.py, two_eqn_m7.py

**The UR5 tautology, from the solvers' side.** The equation offered for `th_2` was
`0*sin(th_2) + 0*cos(th_2) = 0` — both coefficients vanish identically once the robot's own FK
is substituted — so `atan2(-B, A)` was `atan2` of two rounding errors, all 8 solution versions
were wrong, and the robot was recorded as solved 9/9. Every solver now calls
`eqn_sanity.constrains()` before committing, and returns FAILURE so `b3.Priority` can fall
through to a transform that may restock `eqns_1u` with a real equation.

**`FAILURE`, not `assert`** (2026-08-28). Several of these leaves used to `assert()` on a shape
they could not decompose, which killed the *process* mid-solve. Two ways it bit:

- `sincos_solve`'s arcsin branch asserted where the arccos branch declined, so `sin(u)**2`
  crashed while `cos(u)**2` did not. Hardening the Wilds with `exclude=terms` made this *more*
  reachable, not less: the Wilds now correctly refuse shapes they previously matched
  degenerately.
- With `invariant_gen` enabled on UR5, the generator legitimately emits 2-unknown equations
  (`MAX_UNKNOWNS` is 2), `sincos_id` matched one for `th_3`, and `(LHS-B)/A` still held
  `cos(th_3)` and `sin(th_3+th_4)`.

Declining a job the leaf cannot do is not a bug worth throwing away a multi-minute solve for.

## ikbtfunctions/progress.py — no time estimate

There used to be one ("about 5 s more, at most 16 s"), extrapolated from cost per solved
variable. It was worse than silence, because the passes are nowhere near uniform: on Puma,
passes 1 and 5–8 take about a second each while 2–4 together take 2.7 minutes, so an estimate
formed after pass 1 said "about 6 s more" for a solve that ran 2.8 minutes.

## ikbtfunctions/subexpressions.py — `max_depth`

At 3 the walk stopped before the `sqrt` inside KinovaLite's `th_5`/`th_6`: the sqrt itself got
named but its argument never did, so eight definitions came out `K_n = sqrt(<forty terms>)` at
253 pt over (BH, 2026-09-04). Similarly, naming on the *original* size rather than the
already-split size, and naming the terms of a sum, both produced aggregator definitions like
`K_54 = K_a + K_b + K_c + K_d` — four names to reconstruct a sum that reads perfectly well
written out.

## scripts/check_solution_sets.py, scripts/expected.py

**Chair_Helper and ICP5p5_A21 became complete on 2026-09-03**, when `Simu_Eqn_Sol` was promoted
ahead of `sc_tan`: Chair_Helper 2-of-4 → 2-of-2, ICP5p5_A21 0-of-2 → 1-of-1. The arcsin branch
that was wrong at every pose is simply no longer generated. Recorded so that reverting the
order fails the check rather than quietly restoring the spurious solutions.

**Wrist was once listed as uncheckable**, on the grounds that `B` and `C` had no numeric values.
They are its *joint variables*, not parameters; what actually failed was `check_solution_sets`'
own copy of the joint-naming rule, which called them `'B + pi/2'` and `'C + pi/2'` after their
DH cells. Wrist checks 2/2 since that copy was deleted in favour of `numeric_ik.joint_symbols()`.

**Mackler13 was uncheckable until 2026-09-05** — its FK carried a stray `h` and `numeric_ik`
could not build a callable at all. That was a typo in the DH table (BH), not a solver defect;
correcting it and re-running was enough, and the FK cache self-healed without the pickle being
deleted by hand — `dh_tables_match()` saw the changed table and recomputed.

**Parkman13 crashed the report generator until 2026-09-05** (see the re-entry guard in
`kin_cl.set_solved`), so it had never been measured here at all.

**Five robots solve completely and their generated code cannot be run** (measured 2026-09-05,
all with tex+py+cpp written and status `solved`). They are deliberately not in `EXPECT`:

    Arm_3          UnboundLocalError: th_23v1  -- the solution CONTAINS the
    JennyGuoSp24   UnboundLocalError: th_3v1      variable it solves for
    UR5            asin/acos out of range, AND the same self-reference
    KR16           sqrt(): expected a nonnegative input, got -202.2
    DZhang         asin/acos: expected a number in range -1..1

DZhang's `h` is a real DH parameter (declared in `sp.var`, in `params`, `pvals[h]=1`) and is not
the problem; its failure is the asin/acos range error alone.

---

# Native C++ code generation (2026-09-29)

## What the old generator actually produced

`output_cpp.py` was rewritten from nothing rather than repaired. The case for that is a
measurement, not an opinion. Every `.cpp` in `CodeGen/Cpp/` at the time, through
`g++ -fsyntax-only`:

| | count |
|---|---|
| clean as shipped | **1 of 26** — Wrist, the only arm with no parameters |
| clean after substituting `XXXXX` → `1.0` | 15 of 26 |
| still broken with parameters supplied | **11 of 26** |

Six divergences from the Python generator, each independent, none a typo:

1. **Missing semicolon.** `c.line('argument = ' + str(node.argument))` emitted no `;`. 7 robots.
2. **`arccos` / `arcsin` emitted as C++ function names.** `node.solvemethod` was printed
   verbatim; `<math.h>` spells them `acos` / `asin`.
3. **The arcsine argument used the UNVERSIONED symbol.** C++ emitted
   `argument = r_13*sin(th_1) - r_23*cos(th_1)` where Python emitted
   `th_5v1 = acos(r_13*sin(th_1v1) - r_23*cos(th_1v1))`. `th_1` does not exist, so it did not
   compile — and had it compiled, all four versions of `th_5` would have shared one argument and
   the `-acos(...)` branches would have lost their sign. **A wrong answer, not just a broken
   build.** Python avoids it by reading `solEqnVer.RHS`, which is versioned, rather than
   `node.argument`, which is not.
4. **`**` survived** on compound bases. The hand-rolled regex handled `x**2` and `sin(x)**2` but
   not `(Px - a_1)**2`. Arm_3 and UR5 shipped invalid C++.
5. **`double pi = 3.1415926`** — eight digits, injecting ~3.6e-8 into any solution containing
   `pi/2`.
6. **Parameters were never given their values**, even for the 28 robots whose `pvals` are
   complete. This one is why none of the other five had ever been noticed: no generated file
   could be compiled, so no automated check of the C++ was possible at all.

Defects 2, 4 and 5 are retired by using `sp.cxxcode` instead of a regex over printed Python —
the direct counterpart of the `sp.pycode` the Python generator already uses.

## `Cpp_src/` is source

The shared numerics (types, pose error, a 6x6 solve, damped least squares, the 1-D search) are
hand-written C++ headers that the generator **reads and inlines**, so a generated `.cpp` stays
self-contained. This is the `LaTex_src/IK_preamble.tex` arrangement, adopted for the same
reason and one more: a header is independently compilable, so the numerics can be unit-tested
as C++ rather than only through a generated file. The alternative — a `POSE_ERROR_CORE`-style
Python string literal, which is the literal Python precedent — cannot be.

**The search is generic in C++ where Python emits it per robot.** `output_onevar_python`
emits ~470 lines with the robot's name in every function because a generated Python module
stands on numpy alone and has no library to call. In C++, `Cpp_src/` *is* that library, so
`ikbt_search.h` is written once and takes the two robot-specific pieces as `std::function`
callbacks. Same algorithm, one copy.

## Measurements

- **Expression printer** (`scripts/cpp_expr_check`): 19 expressions, 222 evaluations,
  **0 disagreements, worst relative difference exactly 0**. The two printers are fed the same
  sympy expression and the same substitutions.
- **Symbolic path**: Puma, 8 of 8 branches reproduce the pose, worst FK error 4.4e-16, and the
  C++ and Python solution lists agree **bit for bit**.
- **FK and Jacobian**: elementwise agreement with the Python modules, **0.00e+00** on every
  robot tried.
- **Damped least squares** pinned against `numeric_ik.solve_numeric()`: refined `q` within
  1e-13, metric within 1e-13, and **identical iteration counts** on every trial. The iteration
  count is the sharp part of that pin — it catches a damping schedule that drifted, which a
  converged answer would hide.
- **One-variable search**, C-Arm over 4 random reachable poses: **28 of 28 roots matched,
  none missing, none extra**, worst FK error 1.8e-14. The per-pose count varied 4/8/8/8, which
  is the arm and not the search. **9 ms per pose**, against 0.14 s for the Python.

## The arcsine domain: check at the point of use, and let NaN travel

### Why an out-of-domain arccosine happens at all on a REACHABLE pose

Worth stating plainly, because the closed-loop checks build every target as `T = FK(q)` and
it looks at first as though an out-of-range arccosine should therefore be impossible.

**"The pose is reachable" means at least one joint vector exists. It does not mean every
enumerated branch exists.** Three separate reasons, all normal:

1. **On the hybrid path the closed form belongs to a different arm.** `T` comes from the FK of
   the TRUE arm; Phase I evaluates the SIMPLIFIED one, which is a displaced robot. Measured on
   Panda (2026-09-29), over three random reachable poses, the two arms' end effectors sit
   1.9 mm, **39 mm** and 11 mm apart at the same joint values. At the 39 mm pose the simplified
   arm's closed form has a branch whose arccosine argument is **1.113** — it is simply being
   asked for a pose outside its own workspace. That is the hybrid method working as designed;
   correcting exactly that displacement is what Phase II is for.
2. **IKBT does not discard spurious branches.** It enumerates combinations of each unknown's
   solution branches without checking them against the original equations — which is why
   checked mode flags a branch that misses T, and why `expected.EXPECT` records robots
   whose branches legitimately do not all reproduce the pose.
3. **A posture can fail to exist at a pose the arm reaches.** Elbow-up may exist where
   elbow-down does not. The arccosine leaving `[-1, 1]` is the *correct signal* that this
   branch has no solution here. On the one-variable path this is constant and relied upon: the
   search samples the assumed variable over the whole circle, most values have no solution, and
   the domain-edge probe exists precisely to hunt roots at the finite/infinite transitions.

So the guard firing was never the bug. The bug was that the module **raised** instead of
reporting.

### The design, after BH's question

BH, 2026-09-29: *"why not just write a domain-checked version of acos() (e.g. acos_dc()) and
use it for all acos() invocations in the code?"* — which is right, and is what it does now.

The first attempt hoisted the guard out of the expression:

    if (solvable_pose and abs(<argument>) > 1):
        solvable_pose = False
    else:
        th_5v1 = acos(<argument>)

That makes `<argument>` a thing the generator has to re-derive, which is a separate problem
that can be got wrong — and was. It was pulled out of the **printed** RHS with a greedy
`re.search(r'\((.*)\)', ...)`, so for `acos(x) + atan2(y, z)` the test was on
`(x) + atan2(y, z)`, the wrong quantity; for a sum of two arcsines it tested neither. Worse,
three independent `if`s meant a RHS holding both an arcsine and an `atan2` emitted the guarded
assignment **and** an unguarded one, and the unguarded one, being second, won.

**A check at the point of use cannot be written down wrong.** There is no argument to extract,
so there is no argument to extract wrongly, and every arccosine is covered however many there
are and however deeply nested.

**The contract is NaN, not an exception**, and reachability is decided once, at the end, from
the answer itself. C++ gets this for free — `std::acos` already returns NaN out of domain,
quietly. Python does not, so `output_python.dc_rewrite()` swaps every `acos`/`asin` for
`acos_dc`/`asin_dc`, emitted into each generated module. Two mechanisms reaching one behaviour
is exactly the kind of thing that drifts, so `scripts/cpp_expr_check` asserts it: eight cases,
including the literal 1.113 that raised, required to give the same answer in both languages.

**It also retired a failure mode that was not about arccosine.** A tripped guard left the
variable UNBOUND, so the next line that read it raised `UnboundLocalError` rather than
reporting the pose unreachable. NaN propagates instead.

Behaviour is otherwise unchanged: one bad branch still discards them all. Reporting *which*
branches exist, rather than all-or-nothing, is a real improvement and is deliberately not part
of this change — see "Still open" in CLAUDE.md for the index-stability catch that makes it
less trivial than it looks.

### Square root, and what it unlocked

`sqrt` has the identical asymmetry and got the identical treatment: `math.sqrt(-202.2)` raises
`ValueError`, `std::sqrt(-202.2)` returns NaN. A negative discriminant means that BRANCH has no
solution at that pose — the same statement an out-of-range arccosine makes.

It is matched as a POWER, not a function: sympy has no `sqrt` Function, `sqrt(x)` is
`Pow(x, 1/2)`, so `.replace(sp.sqrt, ...)` matches nothing. Only the exponents ±1/2 are
rewritten; a survey of the generated corpus (2026-09-29) found no other fractional power —
the only exponent that appears is `**2`.

**KR16 was in `expected.UNCHECKABLE` for precisely that raise** (`sqrt(): expected a
nonnegative input, got -202.2`). Fixing it turned the crash into an honest `unreachable`
report — and looking at *why* produced the case for per-branch reporting:

    KR16 at the probe pose, as shipped : False (unreachable)
    with the all-or-nothing rule off  : 4 branches exist, 4 do not
       branches that exist    : [0, 3, 4, 7]
       worst FK round-trip error over the 4 that exist: 5.55e-16

Four exact postures were being discarded because four others did not exist. With per-branch
returns KR16 checks **4 of 4 at 5.6e-16, bit-exact between the languages**, and both it and
DZhang (1 of 2) left `UNCHECKABLE`. The list is down from five to three.

**The three that remain are one solver defect, not three.** Arm_3, JennyGuoSp24 and UR5 emit a
solution for a variable that CONTAINS that variable —
`th_23v1 = atan2(..., ... + a_3*sin(th_23v1 - th_2v1))`. No domain check reaches that. UR5's
recorded failure used to read "asin/acos out of range, AND the same self-reference"; the first
half is fixed, so what is left is the self-reference alone.

Worth knowing what the C++ does with them, because it is NOT what was expected: it **compiles
and runs**, and returns no finite branch. Every solved variable is declared up front and
initialised to NaN, so the self-reference reads NaN and the row comes back NaN. An earlier note here said C++
would catch this at compile time as an undeclared name — that was true of the OLD generator,
which emitted the unversioned symbol, and is not true now.

**Fixed 2026-10-15: the self-reference was `two_eqn_m7` reading coefficients it could not see.**
`invariant_gen.best_form()` substitutes `th_23 -> th_2 + th_3` on purpose when that leaves fewer
unknowns, and on UR5 it produced the textbook elbow pair, legitimately in `th_2` alone once `th_3`
is solved:  `0 = a_2*sin(th_2) + a_3*sin(th_2 + th_3) - ...`.  `simu_id` flattened it with
`.expand()`, which leaves `sin(th_2 + th_3)` whole, so `.coeff(sin(th_2))` missed that term and
`simu_solver` put it into the "constant" C -- `th_2` and all.  JennyGuoSp24's `th_3` was the same
leaf on the same shape.  Collapsing the sum back to `th_23` was considered and rejected:  it
would make a one-unknown equation a two-unknown one and throw the solve away.  Instead
`split_sums()` expands every sin/cos of a sum containing the unknown before the coefficients
are read (A = a_2 + a_3*cos(th_3), B = a_3*sin(th_3)), and `_partner_of()` refuses a pair
whose remainder still contains it.  Both robots now pass both closed-loop checks.  The report's
TikZ figure drops self edges (it must, to layer by depth), which is why the defect was visible
only in the edge listing;  `robot_tests` now fails any `edge X X` in `graphs/`.

### Per-branch rows, every one in place

`ikin_<R>()` and `ikin_<R>_given()` both return EVERY row in a FIXED position, NaN and all
(since v3.0.1;  `ikin_<R>()` used to drop its NaN rows). `IK_onevar<R>` calls `ikin_<R>_given()`
at hundreds of values of the assumed variable and builds one error curve per branch, **indexed
by position**: dropping a row at some values and not others would stitch one branch's error onto
another's curve, and would wreck the per-branch domain edges that `_hunt_edges` finds roots at.
Checked mode needs the same of `ikin_<R>()`, since its slot b is symbolic mode's row b. C-Arm
returns 28 of 28 roots over four poses, none missing, none extra, worst FK 1.81e-14.

## One deliberate divergence from the Python generator

**Every solution variable is initialised to NaN.** Python leaves a skipped branch's variable
unbound and raises `UnboundLocalError` if anything reads it; an uninitialised `double` is
undefined behaviour and reads as plausible garbage, which is strictly worse. Nothing should
ever observe one — a pose that skipped an assignment has `solvable_pose` false and returns no
rows — but if the discipline ever slips, NaN makes it loud.

## A latent Python bug this turned up

`output_numeric_common.ALLOWED_FUNCS` held `'abs'`, but the check compares
`type(f).__name__` for each sympy `Function` atom and sympy's absolute value is the class
`Abs`. No function is ever named lowercase `abs`, so that entry matched nothing and `expr_py()`
**refused every expression containing an absolute value** — although `sp.pycode` emits a
perfectly good `abs(x)` for it. Found by `cpp_expr_check`, which prints the same expression
through both languages and so notices when one of them declines. Fixed.

# Eigen for the C++ types (2026-10-08)

## Why the hand-written types went

The first C++ generator held to "C++11, standard library only": `Mat4` was
`std::array<std::array<double,4>,4>`, `JointVec` a `std::vector<double>`, and the only linear
algebra was a 40-line Gaussian elimination in `ikbt_linalg.h`. That was enough for the
*generator*, which fills in matrix entries and does one 6x6 solve per DLS step. It was not enough
for an *application*. The first attempt to build one on the generated code needed a vector
norm, an approximate comparison and a matrix inverse straight away, and each would have been one
more hand-written function in `ikbt_types.h`: the start of a linear algebra library, one helper
at a time.

**Decision:** the types are Eigen's (`Matrix4d`, `VectorXd`, `MatrixXd`). Eigen 3.4.0 is
**vendored** in `Cpp_src/third_party/eigen3/`, so the rule that a generated artifact must not make
the user install anything still holds, and so does "no `-I`". Eigen is header-only, and its
headers include each other relatively, which is the same mechanism `Cpp_src/` already relied on.
Rejected alternatives: Armadillo (needs LAPACK/BLAS at link time, which is the build complexity
the rule exists to avoid); GLM (graphics-sized fixed matrices only, no dynamic `JointVec`); an
opt-in adapter header that converts at the boundary (two type systems, and a conversion on every
call).

**C++17, not C++11.** A fixed-size Eigen type in a `std::vector` or a struct needs
over-aligned allocation. Before C++17 that means `aligned_allocator` and
`EIGEN_MAKE_ALIGNED_OPERATOR_NEW` everywhere a user might store one, or a crash that depends on
the allocator. C++17's aligned `operator new` removes the problem, so `ikbt_types.h` `#error`s
under anything older rather than leave that trap in place.

**What stayed hand-written.** `pose_error()` is not `Eigen::AngleAxisd`, because that takes the
angle from an arccosine (see "The arcsine domain" above for why that floor matters to the
search), and its axis choice near theta = pi differs from the python twin's. The DLS step uses
`partialPivLu()`, not LDLT, although `JJ' + lam^2 I` is SPD: `--dls` pins the iteration count
against numpy, and LU with partial pivoting is the factorisation `np.linalg.solve` uses.

**`-DIKBT_SYSTEM_EIGEN`** swaps the vendored copy for `<Eigen/Dense>` from the include path, for
an application that already has its own Eigen. Two Eigens in one program would share include
guards and silently mix versions.

## Measurements

Before/after on the same commit's solves: HEAD regenerated in a separate worktree, the
refactor regenerated in place, both from scratch over all 32 robots.

- **Generated output, all 31 robots with C++**, 4 seeded joint vectors each, through the same
  driver compiled against both type systems: `fk()`, `jacobian()`, `ikin()`, `ikin_given()`,
  `ikin_approx()` and the one-variable `solve()` (roots, errors, sample counts) are
  **bit-identical**. The hybrid `refine_all()` differs by at most 1.6e-14 in `q`, with the same
  iteration counts, convergence flags and reasons. Bit-identical is better than predicted: the
  expressions are untouched, and `T(i, j) = ...` stores exactly what `T[i][j] = ...` did.
- **`cpp_closed_loop_check --all --keep`**: the result table is identical line for line,
  including python agreement 0.00e+00 on every symbolic robot and the one-variable and hybrid
  match counts (C-Arm 28/28, KinovaLite 40/40, ArmRobo 16/16, KawasakiRS05L 14/14, Panda 12/12).
- **`--fk --all`**: identical, digit for digit. **`--dls --all`**: still 0 iteration mismatches
  against numpy on all 32 robots; worst `|dq|` moved from 2.6e-13 to 1.0e-12 (KinovaLite).
- **`pose_error()` old vs new**, 292 poses: worst 3.4e-15 on random poses, 6e-17 near the
  identity. The one larger value, 5.1e-11, is at theta = pi - 2e-6, just above the switch to the
  theta ~ pi branch, where the axis is `skew / (2 sin eps)` and amplifies last-bit rounding by
  ~1/eps in either implementation. It comes from Eigen ordering a 3x3 product's sums differently,
  not from a change of formula.
- **6x6 solve**, old Gaussian elimination vs `partialPivLu()`: agree to ~1e-15 relative on
  well-conditioned systems and 7e-14 on rank-5 `JJ'` with lam = 1e-12, where both are equally
  inaccurate. Both report the exactly singular system as singular.
- **DLS old vs new header**, 6 robots x 45 seeds at three perturbation sizes: 270 of 270 agree on
  convergence, 268 on iteration count; converged answers within 2.8e-13. The two count
  differences (55 vs 53, 83 vs 81) are stalls that reach `lam_max` at the same metric.
- **Self-tests** (`-DIKBT_MAIN`), all 31: no warnings under `-Wall -Wextra`; output identical to
  the old build for 30, and for Panda except two 1e-16 error values.
- **Compile time**, `g++ -O2 -c`: 0.2-0.5 s per robot file became 0.8-2.1 s (Panda the
  largest). `cpp_closed_loop_check --all --keep --compile-only` went from 8.4 s to 31 s.
- **Vendoring**: no system Eigen on the test machine, so every build above used the vendored
  copy. A robot directory copied elsewhere with `Cpp_src/` at the same depth builds with the
  plain command; `-std=c++14` stops at the `#error`.

# Degenerate cases: checked and repaired IK modes (2026-12-04, v3.0.1)

Design: `IKdocs/degeneracy_fix_plan.md`. These are the numbers and the
decisions it did not already hold.

## Tolerances, relative to the arm's length L

Over 26 symbolic robots and the four `--degenerate` target families, a joint-solution-vector
that is right has `fk_error` at most 5.7e-8 L, and one that is wrong at least 6e-4 L. So
`ACCEPT_TOL` = 1e-6 L sits two decades from each. `WATCH_TOL` = 1e-8: the digits a watch value
loses are about 1e-16 / value, so a branch flagged there is still good to about 1e-8, well inside
`ACCEPT_TOL`.

## What the modes do, measured

On every one of the 26 robots, in both languages, repaired mode recovers the generating
joint-pose at every regular target and returns a valid vector at every singular one, and
nothing it returns misses T without saying so. Puma with the tool pointing down: symbolic mode
wrong in 320 of 320 rows and missing the generating joint-pose at 40 of 40 targets; repaired
mode 0 and 0. On random targets repair never runs.

| per call | python | C++ |
|---|---|---|
| checked mode, random targets (worst robot's mean) | 1.3 ms | 0.07 ms |
| repaired mode, degenerate targets (worst robot and family's mean) | 118 ms | 2.0 ms |
| repaired mode, slowest single call | 416 ms | 5 ms |
| Puma, repaired, tool-down targets (mean) | 45 ms | 0.6 ms |

## Decisions

**A spurious branch away from any degenerate condition is left alone, with its warning.**
DZhang, Mackler13, MiniDD, Panda and Parkman13 return closed-form rows that never reach T (204
to 512 of them over 80 random targets). Repairing those would mean a multistart on every call,
on every target, to replace rows the "FK check failed" warning already marks. Repair runs only
at a degenerate target or where no slot is right.

**`x / den_w(D)`, not `x * inv(D)`.** The first version of the guard returned 1/D, so the
guarded copy computed `x * (1/D)` where `ikin` computes `x / D`. The two round differently in
the last bit, and at a degenerate condition that difference is amplified: JennyGuoSp24 gave
`th_3` = 0 in symbolic mode and pi/2 in checked mode at 6 slots of its pi/2 targets, Panda
differed at 132. `den_w` returns D itself, and the two modes now agree to the last bit in both
languages.

**The zero search of the report's Degenerate conditions section is bounded.** It drives a watch
value to the bottom (to step 1e-15, not to 1e-9), because some watch values are quadratic in
the distance from their condition (Wrist's C: hypot = cos(B)^2), and stopping at 1e-9 left the
joint-pose 3e-5 away, where cond(J) was 1e4 and an arm singularity read as "formula only". But
a watch value that only tends to zero as a prismatic joint goes to infinity (Chair_Helper's
th_2, through `Px - l_1` with d_1 free) improved at every step, so the step never shrank: three
robots hung for 30 minutes at codegen. The search now stays in the box `_random_q` samples and
makes at most 20000 moves; it takes about 1 s per robot.

**`cond()` in C++ uses JacobiSVD with the full-pivoting QR preconditioner.** The default
(column-pivoting) one draws GCC's `-Wmaybe-uninitialized` from inside Eigen, which would have put
a warning on every symbolic robot's build. Full pivoting is also the most accurate of the three,
and agrees with numpy's SVD to at most 2.4e-10, relative, over the robot set.

# The closest end-effector-pose, and L_reach (2026-12-05, stage S3c)

Design: `IKdocs/manip_subspace.md` §3, `IKdocs/redundancy_design.md` §1.1, §4.5. The numbers
and the decisions they did not already hold.

## One length: L_reach

Every length IKBT measures against is now `dh_analysis.L_reach()`, half the arm stretched out:
the rotation weight (`W_ROT`, one L_reach per radian), the tolerances relative to the arm
(`ACCEPT_TOL`, `POLISH_TOL`, the one-variable `ACCEPT_TOL`), the scale of a watch value, the
range a prismatic joint is sampled over, and the simplification ranking. It replaced the median
of the nonzero constant |a|, |d|. Over `ROBOT_LIST` the two differ by factors from 0.5 (Bartell,
Srisuan11) to 5.8 (UR5, 0.102 -> 0.596); for Raven-II they are equal (0.2415), so the hybrid
branch's chosen simplification could not move. The full test run against the checked-in record:
**32 robots, all unchanged**, so this declared record change turned out to move nothing the
record holds.

## The metric is the norm of the residual, and DLS stops at a minimum

The scalar metric was `||dp|| + w_rot*theta` and the step minimised `||e||^2`. At a target the
arm cannot reach their minima are at different joint-poses, so it is now `||e||` itself. The
full test run with this as well: still 32 unchanged.

**`J'e` is the exact gradient** of `||e||^2 / 2` with the geometric Jacobian, rotation rows
included, because the rotation vector phi satisfies `phi' dphi = phi' omega`. So "the gradient
is zero" is a test of the real minimum. Relative, `||J'e|| / (||J||_F ||e||)`:

| arm, off-subspace target | floor reached | old stop | new stop |
|---|---|---|---|
| ICP5p5_A21 (5 targets) | 4e-12 .. 3e-9 | `lam_max` after 51-63, or 19-21 | `stationary`, 12-20 |
| Brad (5 targets) | 2e-11 .. 3e-9 | `lam_max` after 49-57 | `stationary`, 13-16 |
| ArmRobo (3 not reachable) | 6e-9 .. 7e-9 | `lam_max`, `max_iter` (200) | `stationary`, 37-179 |

The distance at the new stop agrees with the old to every printed digit. **Two levels**, because
a step is accepted only when the metric drops, and a function-value test resolves a minimum only
to about sqrt(eps) ~ 1.5e-8: Brad's `--dls` trial 3 bottomed out at 1.16e-8, so C++ stopped
`stationary` and python `lam_max`. `STATIONARY_REL` = 1e-8 is checked every pass;
`STATIONARY_FLOOR` = 1e-6 is checked once no step improves (lam at `lam_max`), where a gradient
that small is a minimum and a larger one a real failure. The `--dls` pin now turns every other
trial of an arm with fewer than six joints off its subspace, and requires the same stop reason
and the same distance in both languages.

## The real part of the closed form: a seed, not the answer

Measured on eight symbolic arms with m < 6 (Brad, ICP5p5_A21, MiniDD, Mackler13, Frei13,
Craig417, Axtman13, Bartell), 40 targets each turned 0.3 rad and moved 0.1 L_reach off a
reachable end-effector-pose ("off"), and 40 with the position then scaled by 1.5 ("far"). The
closed form was evaluated in complex arithmetic (`cmath`, and atan2 continued as
`-i log((x + iy)/sqrt(x^2 + y^2))`), and DLS run from the real part of every branch:

- **FK(Re q) is never close enough to skip DLS.** It is a median 1.2 to 5.5 times farther from
  T than the minimum DLS reaches from it, and within 1e-3 L_reach of that minimum for 0-3% of
  branches (Brad, at 25-33%, is the exception).
- **Branches that do not exist at T matter.** On far targets the best answer came from the real
  part of a branch the real closed form returns as NaN at 53-57% of targets (MiniDD, Mackler13,
  Frei13), 28% (Craig417). An off-subspace target alone vanishes fewer branches (7-30%).
- The branch seeds reach the best of 40 random starts at 90-100% of targets, so `closest_<R>`
  keeps a 32-start multistart behind them.

## closest_<R>: measured

| | |
|---|---|
| python, per call (8 robots, reachable / off / far, median) | 12-76 / 17-104 / 17-171 ms |
| C++, per call (MiniDD, 60 off / far targets) | 1.0 ms mean, 2.4 ms worst |
| nearest returned vs. 40 independent random starts (480 targets) | never beaten |
| C++ vs python, slot by slot (`--closest`, 8 robots) | distance <= 1e-14 L_reach, joints <= 2.1e-7 |

**Levenberg-Marquardt converges only linearly at a large residual**: the term it leaves out of
the Hessian is the residual times the curvature of FK. The distance settles to four digits in
about 50 iterations while the joint-pose creeps on, reaching `stationary` after 240 to 810 (Puma
off-subspace, Mackler13 far). With a budget of 200 per seed, 61 of the ~1,570 joint-solution-vectors returned for those 480
targets carried a "stopped short of a minimum" warning; at `CLOSEST_ITER` = 1000, 8. Those 8 are far targets
where every branch falls into the same valley, flat enough that the joint-pose is still moving
at 1000; the distance agrees with the multistart. A multistart seed gets `MULTISTART_ITER` (100)
and the long budget only if it is already nearer than everything found, which keeps a call's
worst case bounded.

## Decisions

**`closest_<R>` is in `IK_checked<R>.py`, a function of its own**, not a file `IK_closest<R>.py`
or a section of `IK_equations<R>.py` (BH, 2026-12-05). That module already had FK, the pinned DLS, the multistart and the dict; a new
file would have been one more artifact for every symbolic robot. Not a mode of `solve_<R>`,
because the vectors mean something different (nearest, not exact). It is written for every
symbolic robot, not only m < 6: an out-of-reach target on a six-joint arm has a nearest
end-effector-pose too.

**The complex closed form is the guarded body, rebound.** `_ikin_complex_<R>` is the same text
as `_ikin_dc_<R>`, with the guards and sin, cos, sqrt, atan2 rebound as locals to complex
continuations. In C++ the guards are renamed (`acos_c`, ...), because the double overload would
win for an argument that is still a double, and every integer is printed as a double: `2*x` and
`1 + x` do not compile when x is a `std::complex<double>`.

# Chart singularities: locate, seed, polish (2026-12-05, stage S4a)

Design: `IKdocs/redundancy_design.md` §4.6. The one-variable search's fourth mechanism, the
numbers that shaped it, and what it does not cover.

## The gap, and what closed it

C-Arm with `th_6` assumed, 25 targets built with th_2 at ε from ±π/2 (and 25 random): is the
generating joint-pose among the roots returned?

| | random | ε 1e-1 | 1e-2 | 1e-3 | 1e-4 | 1e-6 | 1e-9 | python s/target |
|---|---|---|---|---|---|---|---|---|
| before S4 | 24 | 24 | 24 | **12** | **7** | | | 0.11 |
| seed = lowest ladder sample | 25 | 25 | 25 | 19 | 16 | | | 0.24 |
| seeds = ladder minima | 25 | 25 | 25 | 21 | 22 | | | 0.26 |
| seeds = every 3rd ladder sample | 25 | 25 | 25 | 25 | 25 | 25 | 25 | 0.42 |
| as built (stride 6, breaks located once) | 25 | | | 25 | | 25 | 25 | 0.24 |

The first three rows use one set of targets (seed 0), the fourth two further sets (seeds 1 and
2, the same at both), the last seed 1. Counts per target stay 4, 8 or 12 (the arm's), with no
pair of returned joint-solution-vectors closer than 2.3e-3 and nothing unsound.

**Why the seeds are ladder samples, not dips of the error.** Two roots can sit on the same side
of the pole (C-Arm: 1e-3 and 2e-3 from it), and the lowest sample leads only to the wider basin.
And a root δ from the pole sits in a basin about δ² wide in ψ: along the halving ladder the error
rises monotonically toward the pole and shows no dip at all. But every joint other than the one
with the pole is already right at those samples. DLS on the true arm from each ladder sample
m = 0..39 (offset step·2⁻ᵐ), five missed targets:

```
offset 1.0e-03   ooooooQQQQQQQQQQQQQQQQQQQQQQQQQooooo...o
offset 2.1e-03   ooooQQQQQQQQQQQQQQQQQQQQQooooooooooooooo
offset 8.3e-04   ooooooQQQQQQQQQQQQQQQQQQQQoooooooooooooo      Q  reaches the generating joint-pose
offset 4.5e-03   oooQQQQQQQQQQQQQQQQQQoooooooooooQooooooo      o  reaches another root
offset 9.1e-04   ooooooQQQQQQQQQQQQQQQQQQQQQooooooQQooooo      .  reaches nothing
```

A window of 18-25 consecutive samples, so every 6th sample (`SEED_STRIDE`) puts at least three
seeds in it; the local minima of the error along the ladder are seeds as well.

**Finish from the wrapped joints.** A seed beside a pole starts with that joint near 1/δ, and the
first damped steps threw C-Arm's revolute joints out to 6e4 rad, where sin and cos are good to
~1e-11: the polish stalled at 7e-12, passing `ACCEPT_TOL` but 3e-6 in the joints from the same
root polished from another seed, so the dedup kept both (two near-duplicates at ε = 1e-9). An
accepted polish short of `POLISH_TOL` is finished from its wrapped joints, in a step or two.

**A polished root must converge** (`POLISH_ACCEPT` = 1e-9 L_reach, 1000× tighter than
`ACCEPT_TOL`). ArmRobo's break `sin(th_3) = 0` is also an arm singularity (cond(J) 1e7-1e18
beside it), where damped least squares slides toward the singular set and stops at points that
are not solutions, fk_error ~4e-8 each, passing `ACCEPT_TOL`: 40 such "roots" over 10 targets
before the rule, none after. A genuine root beside a pole polishes to ~1e-15.

**Revolute joints compared modulo 2π.** The closed form can return an angle outside [-π, π)
(ArmRobo: th_2 = 3.8116, th_4 = 3.1426) and a polished root is wrapped, so one posture came back
twice; and C++ and python kept different representatives of the pair (KinovaLite). The search
now de-duplicates modulo 2π and returns revolute joints in [-π, π), in both languages.

**Breaks are located once per target.** Re-locating them at every rung of the doubling ladder
called `watch_given` 77,000 times for 8 C-Arm targets; a sign change of a smooth denominator and
the V of an atan2's hypot both show on the first grid.

## Cost

| C-Arm, per target | before S4 | as built |
|---|---|---|
| python | 0.11 s | 0.24 s |
| C++ | 1.3 ms | 5 ms |

What remains is the polish itself: about half its first-stage DLS runs start from seeds that
never converge. A cheaper test of a seed before polishing it is the place to look.

## Where else it was measured

`numerical_closed_loop_sol_check --breaks` builds targets beside each break that moves with the
assumed variable, generically (`near_break_targets()`: one joint scanned for a sign change of a
denominator of the generating joint-pose's own branch):

- **C-Arm**: 10 of 10 at ε = 1e-2, 1e-3, 1e-6, 1e-9.
- **ArmRobo**: every regular target found; from ε = 1e-6 in, every target is arm-singular, and
  each gets a valid joint-solution-vector.
- **KawasakiRS05L, KinovaLite**: their denominators are sin(th_4) with th_4 from an arccosine,
  never negative, so no sign change: the zero is a domain edge, which the edge probe covers.
  **Arm_3**: no denominator.

C++ against python at random and near-break poses (`cpp_closed_loop_check --onevar`): the same
root sets on all five robots.

## Not covered

- **A break of T alone.** ArmRobo's d_6 has `r_23` in a denominator: a degenerate condition of
  the target, the same at every value of the assumed variable, so no grid locates it. Since
  r_23 = −sin th_3 · sin th_4, it has two parts: sin th_3 = 0 is an arm singularity (cond(J)
  1e16–1e17); sin th_4 = 0 is formula only (cond(J) median 30, as at random joint-poses). On the
  second, with th_4 set ε from 0 or π at 20 random joint-poses (|sin th_3| > 0.3), against a
  150-start DLS enumeration of the true arm (2026-12-06):

  | ε | generating joint-pose found | full set found | worst fk_error |
  |---|---|---|---|
  | 1e-2 … 1e-8 | 20 | 20 | 1e-13 … 1.3e-9 |
  | 1e-9 | 19 | 15 | 1.2e-7 |
  | 1e-10 | 6 | 1 | 2.8e-7 |
  | 1e-12, 0 | 0 (nothing returned) | 0 | — |

  Every root returned passed `ACCEPT_TOL`: incomplete, never wrong. The cause is precision, not
  the grid: at the exact root, d_6 = (Py + l_2 + l_3 cos th_3)/r_23 carries an error of about
  1e-16/|r_23|. All 32 axis-aligned targets with `r_23` exactly 0 returned nothing. Polishing the
  search's own roots recovered none of the missing postures; one search at a target moved 1e-7
  off T, its roots polished against T, recovered the full set at every ε (also at 1e-5 and 1e-3),
  at 4–5× the cost. Adopted as the one-variable path's repaired mode (S4d, 2026-12-07), and
  repair runs only when asked for, so the cost falls only on those calls.
  At r_23 = 0 the base-y row gives cos th_3 = −(Py + l_2)/l_3 from T alone, which is what
  a special-case branch would use.
- **An atan2 swing on its own** (y and x → 0 together) needs no toy: its error stays unimodal
  around the root, and golden section finds it, as it finds a bare 1/cos. The pole with an error
  rising as 1/distance is the form the search missed, and the toy (`test_ovgI`) is that form.


# Warning codes, and the warning at a degenerate condition of T alone (2026-12-06, stage S4c)

The plan for degenerate conditions is fix or warn (roadmap S4). This stage builds the warning half.

## Codes, not sentences

`warnings` used to hold free text with numbers in it ("arm singular: cond_J 1e+16, ..."), different
in each path and each language. Every one of those numbers already had a key of its own (`cond_J`,
`fk_error`, `watch`, `undefined`, `n_samples`), so a warning is now a code from `WARNING_CODES`
(`solution_keys.py`), and a caller can test for it with `in`. Four free-text details were dropped,
not moved to keys: the branch a `duplicate` repeats (compare `q`), the DLS stop reason behind
`dls_stopped_short` and `not_converged`, the iteration count of a repair, and the exception text
behind the hybrid `bad_seed`. No caller read any of them. Neither the checked-in record nor any
test read warning text; one checker did (`--closest` matched "short of"), and now matches
`dls_stopped_short`.

## Which watch values belong to T alone

Classified at codegen from the guarded closed form's own definitions, in solve order
(`psi_dependent()`): a version moves with ψ if its expression mentions ψ or a version that does.
That is the solution graph, read from the same expressions the code is written from. A version
referred to but not defined counts as moving, so a gap can only lose a warning, never raise a
false one. On ArmRobo it picks exactly the two `r_23` denominators of d_6 out of twelve watch
values; d_6's numerator moves with th_3, its denominator does not.

## Reading them at run time

A watch value of T alone is the same at every ψ, so `solve_<R>` evaluates `watch_<R>_given` at
`TARGET_PROBES` (8) fixed values and keeps the smallest finite magnitude: eight closed-form
evaluations, nothing beside the search's own cost, and no second guarded function to emit in two
languages. Several values rather than one, because a branch undefined at one ψ (an arcsine out of
range upstream) would leave the watch NaN there.

## Measured on ArmRobo

Targets ε from r_23 = 0 (th_4 at 0 or π plus ε, |sin th_3| > 0.3), six per ε, python:

| ε | warned | generating joint-pose found |
|---|---|---|
| 1e-2, 1e-6 | 0 of 6 | 6 of 6 |
| 1e-8 | 6 of 6 | 6 of 6 |
| 1e-9 | 6 of 6 | 5 of 6 |
| 1e-12, 0 | 6 of 6 (one dict, `exists` False) | 0 of 6 |

The warning starts at |r_23| < 1e-8, one decade before postures go missing: no miss was unwarned.
C++ gives the same dict count, existence and warnings as python at six targets from 0 to 1e-2.
`--breaks` on ArmRobo, T-alone rows at ε = 1e-2, 1e-3, 1e-6, 1e-9: every regular target's generating
joint-pose found except one at 1e-9, which was warned.

`--breaks` measures only regular targets beside a break of T alone. ArmRobo's r_23 also vanishes
with sin th_3, which is an arm singularity (cond(J) ~1e12 at 1e-6 from it) and a break that moves
with th_3. There the search returns a near-continuum of points (59 at one target), two of them
1.3e-7 off: inside the search's `ACCEPT_TOL` (3e-7 L-weighted), outside the checker's elementwise
1e-7. The rows for breaks that move with ψ already cover that locus.


# Special cases: a feasibility probe (2026-12-06)

IKFast-style special cases (solve the arm again on a clean degenerate condition) were built as
stage S4b, then deferred on 2026-12-07 in favour of perturb-and-polish on both paths
(`degeneracy_fix_plan.md` §3.4, "How this relates to IKFast"). The code is parked on branch
`S4b-special-cases`; these two sections are the measurements behind the decision.

A throwaway probe reloaded a robot (`fresh_problem()`), substituted a condition into every matrix
equation and sum-of-angles definition, took any fixed joint out of the unknowns, and ticked
`build_default_bt(codegen=False)`: no solver changed, nothing written.

| case | result | time |
|---|---|---|
| Stanford, th_1 = π/2 | th_2 = atan2(−Py, Pz − l_1), no cos th_1 denominator; d_3 = Py/sin th_2 has a denominator of its own | 23 s |
| ArmRobo, r_23 = 0 | fully symbolic, no assumed variable: th_3 = ±acos(−(Py + l_2)/l_3), th_4 ∈ {0, π}; but d_6 = (…)/(sin th_3 sin th_4), 0/0 at both th_4 | 49 s |
| ArmRobo, r_23 = 0 and th_4 = 0 | d_6 = Px r_13 + Pz r_33 − l_1 sin th_2; but th_3 = atan2(0, 0) = `nan`, from 0 = K sin th_3 and 0 = K cos th_3, K = r_13 cos th_12 + r_33 sin th_12 | 41 s |

The solver cannot know what the condition implies, so it may solve a joint from an equation that
is empty on the condition. Hence the check (`validate_special`, on the parked branch): a special
case is kept only if it reproduces random joint-poses that satisfy the condition.

The probe also found that `kin_cl.py` reaches `get_deps` and `Node` only through a circular chain
of `import *` (`solutionGraphV3` -> `ik_classes`): a script that imports `ikbtleaves.onevar_ik`
before `ikbtfunctions.ik_driver` gets a `NameError` in `set_solved()`. Every real run imports in
the working order (`ikSolver.py`); the probe was changed to match. Not fixed.


# Special cases in repaired mode: Stanford (2026-12-06)

## The tree half

`build_default_bt(special=True)` on Stanford: four clean conditions (th_1 = ±π/2 for th_2's
`cos(th_1)` denominator, th_2 = ±π/2 for d_3's `cos(th_2)`), each special solve checked against
8 random joint-poses on its condition, all four kept; the th_6 atan2 condition is not clean (its
zero is at th_4 = π, but its watch value does not vanish at every joint-pose with th_4 = π).
165 s for the main solve and the four special solves. The main solution comes back unchanged (6/6,
8 rows): `restore_main` restores the whole unscoped blackboard, because a failed special solve
leaves flags (`no_progress`) that `run_solver` reads.

## Which slot a special row fills

First tried: credit each special row to the branch whose row at a target moved PERTURB off T is
nearest, the rule perturb-and-polish uses for its own finds. On Stanford at th_1 = ±π/2 it left 4
and 8 slots wrong in 10 targets: beside a pole the broken branches' moved rows are erratic (th_2
jumps toward ±π/2), so the nearest moved row was a healthy branch's, all four special rows became
alternates of slots that were already right, and perturb-and-polish then skipped the seeds that
would have fixed the broken slots, as duplicates. What works: offer a special row only to slots
its condition broke (watch value below `WATCH_TOL` and failing the FK check), paired one to one,
nearest first.

## Measured

Stanford, 10 targets per row, other joints random, repaired mode with and without its special
cases:

| joint at ±π/2 + ε | ε | generating joint-pose | slots left wrong | worst fk_error, special / without |
|---|---|---|---|---|
| th_1 | 0 | 10/10 both, `source` special | 0 both | 5.1e-13 / 8.8e-13 |
| th_1 | 1e-12 | 10/10 both | 0 both | 1.3e-12 / 6.5e-13 |
| th_2 | 0 | 10/10 both | 0 both | 4.2e-15 / 1.4e-12 |
| th_2 | 1e-12 | 10/10 both | 0 both | 1.2e-6 / 1.2e-6 |

From ε = 1e-9 the closed form's own slots are right and no special case is used. Cost is the same
as perturb-and-polish alone (50-80 ms python at ε = 0). On the symbolic path repaired mode already
recovered these targets, so a special case buys an exact closed form, not correctness. The
one-variable path, where a special case was expected to matter, got perturb-and-polish instead
(S4d): on ArmRobo at r_23 = 0 it finds every generating joint-pose. C++ and python agree at 48 of
48 targets (generating joint-pose found, number of special vectors, slots left wrong).


# Design rationale moved from CLAUDE.md (2026-12-07)

CLAUDE.md was cut to a short orientation on 2026-12-07. The paragraphs below are the
reasoning and measurements it carried, moved here word for word so that nothing was lost.
They describe the design as it stood that day.

## The rank gate: why first, and how it is exact

**THE RANK GATE NEEDS ONLY THE DH TABLE, SO IT GOES FIRST** (`IKdocs/redundancy_design.md` §3.3). A
redundant arm is often a mistake -- a 7th DH row typed by accident, two joints on one axis -- and
the user wants to hear so before the minutes of FK, not after a symbolic solve that cannot finish.
The Jacobian is the geometric one, from frames multiplied out of the DH rows at four random joint-poses,
so it reads any number of rows. **Exact rational arithmetic, no tolerance**: a revolute joint is
sampled through its half-angle, so its cos and sin are rationals, and lengths are the rationals
their decimals spell; an arm with an alpha that is not a multiple of pi/2 (Craig417, Raven-II) is
done in 60-digit floats instead. A parameter with no `pvals` entry gets a random rational, not 1.0,
since two lengths both set to 1.0 is a coincidence that could drop the rank.
`python3 -m scripts.subspace_report` tabulates n, m, kr and the banner's cause for every robot, and
exits 1 if a robot in `ROBOT_LIST` is not square. Every branch of `Analysis` is admitted by
`is_square` or `is_redundant`, so a redundant arm never reaches a solver that would misread it: it
goes to `numeric_only`, which until the redundant solver exists says so and writes nothing, and
`load_kinematics` does not load it. A caller that brings its own Robot (`run_solver(R, unknowns, bt)`,
as the test scripts do) still gets the gate, read from `R.Mech`, and `load_kinematics` keeps that
Robot. The report's introduction states n and m.

## Why every path writes FK_numeric

**EVERY PATH EMITS `FK_numeric<Robot>` FOR THE TRUE ARM, IN BOTH LANGUAGES.** The report has a
Forward Kinematics section and a Jacobian section whichever path wrote it, so the generated code
does too, and the three file sets differ only where the methods genuinely differ. The symbolic
path does not *need* them to reach its answer, but whoever calls that answer does: round-tripping
a joint vector through FK is how a posture gets checked, and the Jacobian is what anything with a
velocity in it starts from. `ik_driver.emit_fk_modules()` is the one place that writes them; a
DERIVED arm still gets FK only (`jacobian=False`), since its Jacobian is never wanted. On the
symbolic path the call degrades to a warning, on fkOnly.py's precedent — a robot whose `pvals` are
incomplete is still a perfectly good symbolic solve, and a solve that took minutes must not be lost
over a bonus artifact. On the other two paths the modules are called by the generated entry point,
so a failure there is a broken artifact and is left to raise.

## Numerical IK: the step and the stopping test

`dq = J'(JJ' + lam^2 I)^-1 e`, with the residual `e = [dp ; w_rot*theta*axis]` and the scalar
metric `||e||`, its 2-norm, so the step and the stopping test minimise the same thing. The
Jacobian's rotation rows are scaled by `w_rot` to match. It converges quadratically, and it
converges at the wrist singularity `th_5 = 0` where an undamped Newton step does not exist —
which is what the damping is for. At a target the arm cannot reach it stops as **`stationary`**,
where the relative gradient `||J'e|| / (||J|| ||e||)` falls below 1e-8 (or below 1e-6 once no
step improves), and the metric is the distance left: an answer, not a failure. Convergence data:
@IKdocs/DEV_NOTES.md.

## Hybrid: file names and the two entry points

`FK_numeric*`, not `FK_equations*`: `output_python.output_FK_python_code()` already owns that name —
it is what `fkOnly.py` writes, and it is a different artifact (a readable module-level dump of the
symbolic `T_06` with dummy joint values, not a numeric callable). Sharing the filename would mean
whichever ran last silently replaced the other.
 

**code generated by the hybrid path has two entry points, because a seed is a choice.**

```python
ikin_Raven_II_approx(T)          # PHASE I   -> the approximate arm's B rows, NaN rows in place: the seeds
refine_seed_Raven_II(T, q_seed)  # PHASE IIa -> one dict, DLS against the TRUE arm
refine_all_Raven_II(T)           # PHASE II  -> Phase IIa over every row, dict b from row b
```


**Phase IIa takes a seed, not an index** — it is the operational call, and the seed is normally
the branch nearest where the arm is now. Phase II is its wrapper over a seed list, for learning
once which postures the true arm can actually reach.

The branches are different postures — elbow up or down, wrist flipped — not different spellings of one
answer, and which is wanted depends on obstacles, joint limits and where the arm is now. None of that
is known here, and damped least squares should stay in the basin of the seed it is given, so the choice of
index *is* the choice of posture. Folding the two calls into one would pick a posture on the user's
behalf from information IKBT does not have.

## The one-variable branch: ranking, retries, and the conditional closed form

**NOTHING ABOUT THE ROBOT CHANGES.**  The DH table, the FK and the equations stay the true arm's;  the only
edit is removing one entry from the `unknowns` list.  `count_unknowns()` reads that list, so the symbol
becomes a constant everywhere at once, and `comp_det` — which iterates the same list — comes to mean "all
the others are solved".  No derived robot and no second FK, which is what separates this from
`install_simplified`.  It is also why this branch precedes hybrid: its answer is about the REAL arm.

`onevar_rank` measures, for every unknown, how many equations declaring it known would restock, and ranks by
**L1 count first** (then L2, then `count_ops`, then chain position).  L1 leads because a solver leaf can only
start from an equation in one unknown, and a robot that fails symbolically usually has none — C-Arm has 0 of
63.  A candidate that restocks nothing is dropped;  the rest are tried best-first, capped at
`max_candidates` (3).  The measurement is one equation scan per unknown — milliseconds, no sympy solving —
against the minutes a symbolic attempt costs.  Sum-of-angles variables are ordinary candidates
(`th_34` ranks third on C-Arm): assuming th_3 + th_4 known is as legitimate a one-parameter family as
assuming a joint known.

`install_known` declares the next candidate known and installs the reduced problem, one candidate per tick,
FAILing when the list is exhausted — which is what closes the retry loop.  Each attempt **reloads the robot**
(`fresh_problem()`, 20-30 ms from the FK cache), because a failed attempt leaves `solved` flags, candidate
solution lists and `R.solveN` behind.

**WHAT COMES OUT IS A CONDITIONAL CLOSED FORM**, exact only where the assumed value is right.  C-Arm solves
all remaining variables in ~35 s with `th_6` assumed known, on the first candidate, with th_6 riding
through the equations as a parameter (e.g. `th_2 = atan2(r_31*s6 + r_32*c6, r_11*s6 + r_12*c6)`).  It must
never be written out as `IK_equations<Robot>.py`, which means an unconditional IK for that robot —
`report_gen` refuses on `onevar_source`, the same naming discipline the hybrid branch follows.

`IK_conditional`, never `IK_equations`: that name means an unconditional inverse kinematics for the
robot, and these equations hold only where the assumed value is right. `ikin_C_Arm_given(T, th_6)`
takes the assumed value as an **argument**, not a module constant — it is not a property of the arm,
it is what the search samples — and returns a **complete** joint vector with `th_6` in its own chain
position, so it can go straight into FK.

## The one-variable search: four ways a root hides, and the measurements

**The search** (`SEARCH_CORE` in `output_onevar_python.py`, emitted verbatim — a generated module
stands on numpy alone). Sampling is a **uniform grid**. **One error curve per solution branch** — the
branches are separate functions of the assumed variable with separate zeros and separate domains, and
mixing them would bracket minima no single branch has. Each bracketed minimum is refined by **golden
section**, and **a minimum is accepted only if it reaches zero**.

**THE RESOLUTION IS REACHED, NOT ASSUMED.** A root the grid steps over is a posture missing from the
answer with nothing to say it is missing, and **roots hide in four different ways**, so there are
four mechanisms — one general and three targeted at *where* narrow features actually are:

- a **doubling ladder**: scan at `N_SAMPLES`, then 2N, 4N, … up to `MAX_SAMPLES`, stopping when two
  successive resolutions agree about the whole set of postures. Doubling a uniform grid re-uses every
  coarse point exactly (both constants are powers of two, so `lo + span*(2k)/(2n)` is the *same float*
  as `lo + span*k/n`), and every sample's error is cached, so the ladder costs little more than its
  finest rung. This is the general mechanism, and it is **not proof**: two successive grids can step
  over the same pair, which a unit test demonstrates.
- a **local twin hunt** (`_hunt_near_<Robot>()`), for roots that come in close pairs: a root a grid
  hides is *by definition* within one grid step of a root the grid found, so every accepted root gets
  its neighbourhood re-scanned at 16× the resolution, and anything new found there is re-scanned 16×
  finer again. Cost goes with the number of roots, not the size of the domain.
- a **domain-edge probe** (`_hunt_edges_<Robot>()`), for the spikes neither of the above can reach.
  A basin can be narrower than any affordable grid, and when it is, it is pressed against the edge of
  the branch's domain — because that edge is where the closed form's denominators vanish and its
  arcsines leave range, so it is where the joint values, and the pose error built from them, move
  fastest. With `th_2` assumed, C-Arm's `d_1` went as `1/cos(th_2)`, with roots within **1e-3 of the
  edge `th_2 = ±π/2`** in a spike of slope 1000. Approaching from inside, the curve *rises* first, so
  the nearest sample is a local **maximum** that no scan brackets at any resolution (a uniform grid
  would need ~6000 points), and the twin hunt cannot see it. So: bisect every finite/infinite transition down to the
  edge, then walk back inward in **halving steps**. A geometric ladder resolves a feature at any scale
  for the price of its logarithm — 40 samples reach 1e-12 of the edge.
- **locate, seed, polish** (`_polish_breaks_<Robot>()`, stage S4a, `redundancy_design.md` §4.6), for
  a root beside a **pole** of the closed form, finite at every sample, so the edge probe never fires:
  a root δ from the pole sits in a basin about δ² wide and the error rises monotonically toward the
  pole. The pole is located on the closed form's own **watch values** (`watch_<Robot>_given()` in
  `IK_conditional<Robot>.py`, the guarded body of checked mode with `known` an input and a
  denominator's value **signed**): a denominator's sign change, bisected, or an atan2's hypot
  dipping to zero. Then every `SEED_STRIDE`-th sample of a halving ladder either side, and the
  ladder's error minima, seed damped least squares on the **true** arm. **A polished root must
  converge** (`POLISH_ACCEPT` = 1e-9 L_reach): one that stops short is at an arm singularity, where
  DLS stops at points that are not solutions. It comes back with `degenerate` True and the break in
  `watch`. Breaks are located once per target and polished once.

A returned solution carries the resolution it settled at in its `n_samples` key; reaching
`MAX_SAMPLES` means the answer was still changing, and its `warnings` say so.

Measured on C-Arm with `th_2` assumed, over 160 random reachable poses (three seeds), against an independent multistart
least-squares enumeration of the true arm's FK: **888 of 888 true solutions found, none spurious**,
worst round-trip pose error 2.4e-12, at 0.14 s per pose. With `th_6` assumed (what the tree picks),
the generating joint-pose is found at every target, random and with th_2 at 1e-3 … 1e-9 from the pole
±π/2 (25 of 25 each; before S4a, 12 and 7 of 25 at 1e-3 and 1e-4), at 0.24 s per pose in python and
5 ms in C++ (`numerical_closed_loop_sol_check --breaks`, DEV_NOTES).
The count per pose is legitimately 4 **or** 8 — real branches go complex as the pose moves, and that
is the arm, not the search. `python3 -m scripts.numerical_closed_loop_sol_check C-Arm` detects this
third path from `IK_onevar<name>.py` and checks **completeness** as well as soundness, as it does on
the other two paths; here completeness is what the search exists to get right.

Joint ranges stay out of the search: they are one range test applied to the accepted joint vectors
afterwards. Revolute joints are compared modulo 2π when de-duplicating, and returned in [-π, π).

## The one-variable search near a degenerate condition of T alone

**A degenerate condition of T alone is warned about, and repaired on request** (stage S4). A watch value
that does not move with the assumed variable (ArmRobo's d_6 divides by `r_23`) is the same at every
value the search tries, so no grid locates it, and near it the closed form loses precision
everywhere: postures go missing from |r_23| ≈ 1e-9, and from 1e-12 none is found (DEV_NOTES).
`target_watches()` (`output_checked_python.py`) picks those watch values at codegen by following
the closed form's own definitions in solve order (`psi_dependent()`): `sin(th_3v1)` is constant in
ψ when th_3 was solved from T alone. They are emitted as `TARGET_WATCHES` / `watch_target()`;
`solve_<R>` reads them at `TARGET_PROBES` values and, below `WATCH_TOL`, puts `degenerate_target`
on every dict, the condition in `watch`, and where nothing was found returns one dict with `exists`
False, so `[]` keeps meaning nothing found AND nothing near. `solve_<R>(T, repair=True)` (C++
`solve(T, true)`) then does what the symbolic path's repaired mode does: it searches again at a
target moved `PERTURB` (1e-7) off the condition, and polishes every root found there, and the
search's own roots, back onto T on the true arm (`source` `'repaired'`; C++ `onevar_repair()` in
`ikbt_search.h`). On ArmRobo exactly at `r_23 = 0` it finds every generating joint-pose, where the
plain search finds none (`numerical_closed_loop_sol_check --breaks`).

## Checked mode: closest, the key table, guards, repair

**`closest` SEEDS FROM THE REAL PART OF THE CLOSED FORM IN COMPLEX ARITHMETIC**
(`_ikin_complex_<R>` / `ikin_complex()`, the guarded body with the guards rebound to complex
continuations), so a branch that does not exist at T still gives a start: B slots, branch order,
DLS from each to a local minimum, then a minimum from `q_current` and any nearer one a 32-start
multistart finds. The real part is a seed, never the answer (1.2-5x the distance it leads to;
DEV_NOTES).

**THE KEYS ARE ONE TABLE**, `ikbtfunctions/solution_keys.py`, **for all three paths**: checked
mode's `solve_<R>`, the one-variable `solve_<R>`, and the hybrid `refine_seed_<R>` /
`refine_all_<R>` return dicts with the eleven common keys plus their own path's keys
(`known_value`, `n_samples`; `q_seed`, `iterations`); C++ returns `ikbt::IKSolution`, with every
member, unset (NaN, -1, empty) where its path does not fill it. The generated
docstrings are written from it, and `TestSolver036` holds `ikbt::IKSolution` in
`Cpp_src/ikbt_types.h` to it member for member. **The USER_MANUAL is where the keys and codes are
defined for a reader** (*Return values*, *Warning codes*); every report's *Calling the IK* section
names its robot's calls and points there, and `TestSolver036` fails if the manual lacks a row for
any key or code. **`warnings` holds
CODES, from the table `WARNING_CODES` in the same file** (`fk_check_failed`, `arm_singular`,
`degenerate_target`, ...), each at most once, and no numbers: those have keys of their own. A
generated module writes one only through `_warn()` (C++ `ikbt::add_warning()`) and carries the
table as `WARNING_MEANING` (C++ `ikbt::warning_codes()`); `TestSolver036` holds the C++ table and
every code either language emits to the python one, and the USER_MANUAL prints it.

**THE CHECKED MODULE CARRIES ITS OWN GUARDED COPY OF THE CLOSED FORM**, written from the same
sympy expressions in the same run by `guarded_closed_form()`, which both languages share, so
symbolic mode stays exactly as it was. Every form that can degenerate goes through a guard that
also records a WATCH VALUE, its distance from the degenerate condition relative to a scale fixed
at codegen:

| form | guard | watch value |
|---|---|---|
| `x / D` | `x / den_w(D)` | \|D\| / scale |
| `atan2(y, x)` | `atan2_w(y, x)` | hypot(y, x) / scale |
| `acos(a)`, `asin(a)` | `acos_w`, `asin_w` | 1 - a² |
| `sqrt(u)` | `sqrt_w(u)` | u / scale |

An exact zero gives NaN: the joint is `undefined`. A negative domain watch means the branch does
not `exist`. Below `WATCH_TOL` (1e-8) the branch is `degenerate`. **`x / den_w(D)`, NEVER
`x * (1/D)`**: `den_w` returns D itself, so the guarded copy does the same division as `ikin`,
and the two agree to the last bit -- `x * (1/D)` rounds differently, and a degenerate condition
amplifies that into a different joint (JennyGuoSp24 gave 0 in one mode and pi/2 in the other).

Symbolic mode at an exact degenerate condition still gives what the formula gives: atan2(0, 0) = 0,
or `inf` from a division by zero (`ZeroDivisionError` in python when T holds plain floats rather
than numpy ones). That is what checked mode is for.

**REPAIR RUNS ONLY WHERE IT IS NEEDED**: at a degenerate target, or where no slot passes the FK
check (`ACCEPT_TOL` = 1e-6 L). A spurious branch away from any degenerate condition -- a closed-form
row that never reaches T, as on DZhang or Panda -- is left alone with its "FK check failed"
warning. Repaired vectors go back into the slot of the branch that seeded them; further ones go
into that slot's `alternates`. The random numbers restart on every call, so a call is
deterministic; the two languages draw different numbers, so their repaired modes agree in what
they find, not bit for bit. On random targets repair never runs.

## C++ code generation: design choices

**ONE FILE PER ROBOT: `CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp`,
in `namespace ikbt::<Robot>`.** It holds everything specific to that robot -- FK, Jacobian, and
whichever IK the tree found -- and nothing generic. So an application asks one question and gets
one answer:

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"
ikbt::Puma::ikin(T);
```

`output_cpp_robot.py` assembles it; `write_symbolic_cpp()`, `write_onevar_cpp()` and
`write_hybrid_cpp()` mirror `ik_driver`'s three `emit_*` functions.

**ONE TRANSLATION UNIT PER ROBOT** is what a caller compiles, so splitting a robot across
several `.cpp` files would buy nothing at build time: the pieces all need each other, and each
one would have to `#include` the next. One file also keeps `ikin()` out of global scope, where
two robots of equal DOF would collide at link time
(`multiple definition of ikin(double (*)[4], double (*)[6])`).

**THE NAMESPACE IS THE QUALIFICATION.** Inside `namespace ikbt::Raven_II` the true arm's functions
drop the `_Raven_II` a caller would otherwise type twice: `fk()`, `jacobian()`, `ikin()`,
`ikin_given()`, `solve()`, `refine_seed()`. The fixed-array wrapper is `ikin_array()`, so
`ikin` means one thing. A **derived** arm sharing that namespace keeps its suffix --
`fk_Raven_II_a_5_0()` -- because it is a different robot and a reader must not have to look
it up.

**WRITING `<Robot>.cpp` CLEARS SUPERSEDED NAMES** (`IK_equations*`, `IK_conditional*`,
`IK_onevar*`, `IK_hybrid_*`) from that robot's directory. Such a file compiles, looks current,
and will never be refreshed, which makes it the worst kind of leftover.
`FK_numeric<Robot>.h` is deliberately **not** cleared: `fkOnly.py` writes it.

**THE FILE SAYS WHICH PATH PRODUCED IT**, in `SOLUTION_PATH`, which
`cpp_closed_loop_check.detect_path()` reads. A file that says what it is cannot disagree with
itself.

**EVERY PYTHON GENERATOR FUNCTION HAS ONE C++ COUNTERPART, WRITTEN FROM IT.** The python side is
the specification, and the checks are what make "written from it" something asserted rather than
claimed. **The pairing is function to function, not file to file** -- python writes one module per
generated artifact, because a module is what you import;  C++ writes one file per robot, because
that is what you compile.  So each C++ function below writes a *section* of `<Robot>.cpp`.

| python | C++ | emits |
|---|---|---|
| `output_python.output_python_code()` | `output_cpp.output_cpp_code()` | `ikin()` / `ikin_given()` |
| `output_numeric_common.write_fk_module()` | `output_cpp_common.fk_body_cpp()` | `fk()` / `jacobian()` / `cond()` |
| `output_checked_python.write_checked_module()` | `output_cpp_checked.write_checked_cpp()` | `solve(T, repair)` |
| `output_hybrid_python.write_hybrid_top()` | `output_cpp_hybrid.write_hybrid_top_cpp()` | `ikin_approx()` / `refine_seed()` |
| `output_onevar_python.write_onevar_top()` | `output_cpp_onevar.write_onevar_top_cpp()` | `solve()` |
| -- | `output_cpp_robot.py` | the file around them |
| `output_numeric_common.expr_py()` (`sp.pycode`) | `output_cpp_common.expr_cpp()` (`sp.cxxcode`) | one expression |

`output_cpp_common.write_fk_module_cpp()` still writes a standalone `FK_numeric<R>.h`, for the
three callers that want FK on its own: `fkOnly.py`, and the `--fk` and `--dls` probes in
`cpp_closed_loop_check`. **`fkOnly.py` deliberately does not write `<Robot>.cpp`** -- it knows
only the forward kinematics, and letting it would mean running it after a solve silently
discarded that solve's IK.

**C++17, THE STANDARD LIBRARY AND A VENDORED EIGEN** — no Boost, no build system, no `-I`:
`g++ -std=c++17 -O2 file.cpp -o x -lm`. Same rule as "a generated python module stands on
numpy alone": a generated artifact must not make the user install anything, which is why Eigen
(header-only) ships inside `Cpp_src/third_party/eigen3/` and `ikbt_types.h` reaches it by a
relative `#include`. The types ARE Eigen's, **spelled out with no aliases** --
`Eigen::Matrix4d`, `Eigen::VectorXd`, `Eigen::MatrixXd`, `std::vector<Eigen::VectorXd>` -- so a
reader sees Eigen in every signature, because an application calling the generated code needs norms, products and inverses, and
hand-rolled types meant rewriting them. C++17 because a fixed-size Eigen type in a `std::vector`
or struct needs aligned `operator new`; `ikbt_types.h` `#error`s under anything older.
**ONE EIGEN PER PROGRAM, AND THE APPLICATION'S WINS**: `ikbt_types.h` includes `<Eigen/Dense>` when
Eigen is already included or `__has_include(<Eigen/Dense>)` finds one (ROS, CMake), else the
vendored copy; `-DIKBT_SYSTEM_EIGEN` / `-DIKBT_VENDORED_EIGEN` force either. Eigen's module guards
are the same in every 3.x, so a second copy would be silently half-skipped, mixing versions.
The DLS step is `partialPivLu()` -- the factorisation numpy's `solve` uses -- because
`--dls` pins it against python iteration for iteration. `pose_error()` stays hand-written and is
not `Eigen::AngleAxisd`, which takes the angle from an arccosine.

**`sp.cxxcode`, NOT A REGEX OVER PRINTED PYTHON.** Post-processing `x**2` into `x*x` with a
regex handles `x**2` and `sin(x)**2` and silently leaves `(Px - a_1)**2` as invalid C++.
`sp.cxxcode` is a real C++ printer: `std::pow`, `std::fabs`, `M_PI` at full precision, and
`(1.0/3.0)` for every Rational so there is no integer-division hazard.

**`#ifdef IKBT_MAIN` is the C++ spelling of `if __name__ == "__main__":`** — behind an ifdef and
not unconditional so a generated file can be linked into a program, or alongside another robot,
without two `main()`s. There is **one per robot**, it sits outside both namespaces (because
`::main` can be nowhere else) and reaches back in with a `using namespace ikbt::<Robot>;`.

**A parameter with no `pvals` entry is emitted as `XXXXX`** — a deliberate compile stop, so
`g++` names the line and a missing link length cannot be silently defaulted. Parameters the
robot *does* have values for are baked in, exactly as python does.

**The one-variable search is GENERIC C++** (`Cpp_src/ikbt_search.h`), where python emits ~470
lines per robot. Python has no choice — a generated module there has no library to call — but
here `Cpp_src/` is that library, so the algorithm is written once and takes "what does the
closed form give at this value" and "how wrong is it" as callbacks. All four root-finding
mechanisms port across unchanged, because each finds cases the others cannot: the doubling
ladder, the local twin hunt, the domain-edge probe, and locate-seed-polish, which takes the
generated `watch_given()` and the true arm's `fk()` / `jacobian()` through a `PolishConfig`
(`polish_config()`). Its guards are overloads of checked mode's, chosen by the `GivenWatch`
buffer, so the generator prints the same guarded text for both.

**EVERY DOMAIN-RESTRICTED FUNCTION IS CHECKED AT THE POINT OF USE, AND RETURNS NaN.**
There are three of them -- `acos`, `asin` and `sqrt` -- and they make the same statement when
their argument leaves the domain: *this branch has no solution at this pose*. A negative
discriminant says exactly what an out-of-range arccosine says.

Python raises on all three; C++ returns NaN on all three. So `output_python.dc_rewrite()` swaps
them for `acos_dc`/`asin_dc`/`sqrt_dc`, and the C++ needs no rewrite at all. There is no hoisted
`if (fabs(argument) > 1)` in either language: a check at the point of use cannot be written
down wrong, where a hoisted one has to re-derive the argument -- a separate problem that can be
got wrong. `scripts/cpp_expr_check` checks that the two languages agree, case by case, rather
than assuming two mechanisms stay in step.

`sqrt` is matched as a POWER, not a function: sympy has no `sqrt` Function, `sqrt(x)` is
`Pow(x, 1/2)`. Only the two exponents that print as a square root are rewritten; generated code
contains no other fractional power.

**EVERY ENTRY POINT KEEPS EVERY ROW IN PLACE, NaN AND ALL**, in both languages. `ikin_<R>()`
and `ikin_<R>_given()` return B rows, and row b is branch b at every target; a non-finite row
is a branch that does not exist there (or a formula undefined there), and the caller rejects
it with `np.all(np.isfinite(q))` / `q.allFinite()`. Position is what the callers index by:
`IK_onevar<R>` builds ONE ERROR CURVE PER BRANCH from `ikin_<R>_given()` at hundreds of values,
and checked mode's slot b is symbolic mode's row b. Rejecting row by row, never the whole set,
keeps exact answers -- KR16 at the probe pose has four postures reproducing it to 5.6e-16 and
four that do not exist.

**AN OUT-OF-DOMAIN ARCCOSINE IS NORMAL, EVEN ON A REACHABLE POSE.** "Reachable" means at least
one joint vector exists, not that every enumerated branch exists: IKBT discards a spurious
branch only where `disambiguate` can resolve it, a posture can fail to exist at a pose the arm reaches, and on the hybrid
path the closed form belongs to a *displaced* arm that genuinely cannot reach everything the
true one can (Raven-II's derived arm puts the tool 13 mm off at every joint vector). It is data, not a fault. Full
reasoning and the measurement: @IKdocs/DEV_NOTES.md.

**One deliberate divergence**: every solution variable is initialised to NaN, because an
uninitialised `double` is undefined behaviour where python's unbound local is an exception.
An out-of-domain arccosine produces the same value, so both arrive at the finiteness test by
one route.

## Report width fitting

A long equation can run off the right margin, so the report is written, **measured**, and the
equations that did not fit are re-written. `ik_driver.write_latex_fitted()` drives it.

**PREDICTING WIDTH DOES NOT WORK — MEASURE IT.** Character count and `count_ops` were both tried
and both failed on data: they are properties of the expression, and overflow is a property of the
typeset line. The numbers are in @IKdocs/DEV_NOTES.md.


**Every equation is emitted on its own source line, preceded by a `%%IKBT-EQ <lhs>` comment**, which is
what makes a reported line number attributable. It is also what makes a measured line length mean
anything: a whole `align` block on one source line would measure as one enormous line. 

**THE REMEDY IS `K_i` NAMING, applied where TeX says it is needed.** An equation measured too wide has
its pieces named whatever the dependency rule thinks, which shortens it without changing its shape. The
loop repeats while each pass turns up equations the previous one had not seen, since shortening one can
expose another.

## The long report

Optional (`ik_driver.LONG_REPORT`, default off, so the checked-in record does not move).  Under each
variable in "Solutions in Generic Form" the report prints the equation(s) it was solved
from and where each came from: **element (row, col) of a matrix equation**, written as its
split `(0T_i)^-1 T_d (jT_6)^-1 = iT_j` (`meqn_tex()`, from `kin_cl.MEQN_SPLITS`), or
**obtained by a transform** (an invariant, the parallel-triple law of cosines, an in-place
substitution) from parent equations, followed back `DERIVATION_DEPTH` (3) steps.  Each
equation is labelled `(E3)` by breqn's `number=`, and carries a `%%IKBT-EQ src:E3` marker,
so the width fitting shortens it like any other.

**`Robot`'s equation registry is KEYED BY CONTENT** (`ik_classes.py`, `Robot.eqn_id()`):
`expand(LHS - RHS)`, sign ignored.  `scan_for_equations()` and `updateL` rebuild every
`kequation` on every pass, so an attribute on the object would have to be copied through
each rebuild by hand;  a content key finds the same equation in whatever object, and
whichever way round, a solver wrote it -- so **no solver needed changing**.
`set_solved()` keeps `eqntosolve` / `secondeqn` as `u.derivation`;  `disambiguate`
adds `u.decided_by`.  A transform that MAKES an equation says how with `R.register()`.

**LAZY**:  nothing is looked up during a solve.  Ids are assigned when the report asks, so
`E1, E2, ...` run in report order;  a solve without `--long` pays only one `expand` per
equation a transform makes.  An element of
a matrix equation is the preferred explanation (it beats a transform's note), except for an
element a transform rewrote in place (`register(..., rewrites=True)`, `sub_transform`).
Sum-of-angles definitions are made when the FK is cached, so they are recognised by form.
Anything else unexplained is printed as "origin not recorded", with a warning in the log.
The registry is **not pickled** (`Robot.__getstate__`).

## The solution graph figure and the subway map

The report has always printed the dependency graph as a list of edges
(`Edge:th_4 depends on: th_23`), which is complete and nearly unreadable — the shape of the solve,
which variable unlocks which, is exactly what a list of pairs does not show. `solution_graph_tikz()`
draws it as a TikZ figure placed **before** the listing; the listing stays, because it is the exact data.

`\usepackage{tikz}` was already in `LaTex_src/IK_preamble.tex`, so no preamble change was needed.

- **Rows are dependency DEPTH, not solve order.** A variable sits one row below everything it needs, so
  every arrow runs downward. Those differ: the solver may reach `th_5` before `th_23` while `th_4` waits
  on both. Within a row the solve order is preserved, so it still reads left to right as the report
  discusses them.
- **Arrows point from a variable to what it DEPENDS ON**, matching the listing's own wording so the two
  cannot be read as contradicting each other. 

### The solution graph as a subway map (`scripts/tube_map.py`)

The TikZ figure above draws the VARIABLES.  This draws the **versions**, London-Underground style:

| map | solve |
|---|---|
| column (a "fare zone") | one dependency LEVEL, left to right — one variable or several |
| station | one version of that variable (`th_4v5`) |
| line, one colour each | one complete solution — one row of `solListMatrix` |

**A column is a depth, not a solve position, because THE SOLUTION GRAPH IS NOT A TREE.**  Arm_3
solves `th_2` and then `th_123` and neither depends on anything;  Puma's `th_2` and `th_4` are
likewise independent.  Which went first is an artifact of which leaf the BT happened to fire, so
`dependency_levels()` puts variables of equal depth in one shaded band under a bracket reading
*independent — solved in either order*.  Variables at the same depth cannot depend on each other
(a dependency would push the dependent one strictly deeper), so the bracket's claim is sound.
Each variable still carries its own "Nth solved" label, which is the way back to the report.

A line is a walk from the first variable solved to the last, calling at the version of each variable
that solution uses.  Where solutions agree they run together and the shared version is drawn as an
**interchange** (the white capsule);  where they differ they part.  All lines start from one unnamed
station: the state before anything is solved.  Past 13 solutions the 13 real line colours repeat
dashed, then dotted, then dash-dot — no robot has ever needed it.

**The script imports nothing from IKBT** — no sympy, no pickle, no solve.  Its whole input is
`graphs/<robot>_graph.txt`, written by `output_latex.py` alongside the report (columns, dependency
edges, and the version matrix, in ~25 inline lines).  So redrawing is free, and the drawing code
cannot break a solve.  It is run **by hand**;  nothing in the pipeline calls it.

Output is a static SVG — open it in a browser or Inkscape, and export from there if a raster is wanted.

**Free variables** (S5 step 5, 2026-12-07). The one-variable path's assumed variable and a redundant
arm's free joints are inputs to the closed form, so no edge and no row of the solution matrix
mentions them. `output_latex.free_variable_users()` reads their users off the solutions; the graph
file gets one `free <var>` line each, their edges, and their names in `deps=`. The tube map gives each
free variable a column of its own at the left (level 0, alone: every other variable starts at level
1) and a square-cornered station that every line calls at. The report's TikZ figure follows the same
rule, with a square box. `format 1` is kept: an older reader skips the `free` line.

## Shared C++ headers: one copy, relative includes

`Cpp_src/` **is** source too, on exactly that precedent: hand-written C++ headers
(`ikbt_types.h`, `ikbt_pose_error.h`, `ikbt_dls.h`, `ikbt_search.h`, `ikbt_checked.h`), plus a vendored, unmodified
Eigen 3.4.0 in `Cpp_src/third_party/eigen3/`, that a
generated `.cpp` reaches by a **relative `#include`** -- `../../../Cpp_src/ikbt_types.h` from a
robot's directory. They live apart from `CodeGen/Cpp/` so that `CodeGen/cleanCodeGenOutput`
cannot take them with it. Being real files rather than python string literals, they are
**independently compilable and therefore testable**, which a `POSE_ERROR_CORE`-style literal is
not.

**ONE COPY OF THE SHARED NUMERICS** for the whole package, so a fix to `ikbt_search.h` reaches
every robot already generated without regenerating anything. The path is computed with
`os.path.relpath` (`output_cpp_common.src_includes()`), not spelled out, because
`cpp_closed_loop_check` stages generated files into a temporary directory at no fixed depth.

Nothing here needs `-I`: `#include "..."` resolves against the **including file's own
directory**. The headers' own `#include "ikbt_*.h"` lines need no handling either — they are
siblings inside `Cpp_src/` and find each other there. A robot's directory must keep its
position relative to `Cpp_src/`; to build it elsewhere, carry `Cpp_src/` along at the same
depth.

## More than six joints (S6): measurements, 2026-12-08

**Timings, cold FK cache** (one core). RR7 (7 rows, 28 matrix equations): FK 16 s, sum-of-angles
scan about 8 min, invariant simplification about 25 min. Panda7 with Franka's flange row (8 rows,
36 equations): scan about 30 min, and the simplification ran for hours. Two of its first eight
matrix equations, $({}^0T_6)^{-1}T_d = {}^6T_8$ and $({}^0T_7)^{-1}T_d = {}^7T_8$, have 6 and 7
joints on the left, in raw invariants of up to 1525 operations. Hence `MAX_RAW_OPS = 700` (the
largest raw invariant on any ROBOT_LIST arm is 663, Raven-II), and the flange row was dropped. The
7-row Panda7 simplifies its invariants in about 10.5 min.

**Why Panda7 did not solve at first, in order.**
1. The free-joint ranking counted only new 1-unknown equations. On Panda7 no joint gives any (nor
   does the 6-joint Panda: no element equation has fewer than 3 unknowns; it starts from
   invariants). Fallback for redundant arms: rank by 3-unknown equations; th_7 gives 10, the most.
2. The invariants were mined from the first 8 splits, which all end at the last frame and carry
   th_7. `mined_meqns()` now mines the splits ending at the last frame that moves with an unknown
   (frame 6 when th_7 is free): Panda's own equations.
3. Those invariants are bigger than Panda's: the best, |P|² of $({}^0T_2)^{-1}T_d({}^6T_7)^{-1}$
   with one unknown, has 254 operations with the flange row and 184 without (Panda: 37, from
   split (1,6)), against `MAX_OPS = 80`. `MAX_OPS_LONG = 200` for arms of more than 6 rows.
   The alternative, not built: compute the wrist frame $T\,({}^6T_7(\theta_7))^{-1}$ numerically
   and give it fresh symbols, which makes the reduced problem exactly Panda's.

With all three, Panda7 solves in 16 min (pass 1, 15 min of it simplifying invariants), order
th_4, th_5, th_6, th_1, th_2, th_3, 16 branches. Closed-loop check: probe recovered, but 728 of
1476 joint vectors miss T. At a given th_7, branches 4-11 are exact (1e-16) and the other eight
miss by 0.68, as on the 6-joint Panda (checked-in record: 8 of 16 miss). 4 of the 28 optima miss T
by 5e-7: each sits where its branch stops being correct, where the merit is still rising, just
inside `ACCEPT_TOL` (6.4e-7).

**RailPanda8 (2026-12-09).** n = 8, kr = 2. Cold FK cache: FK and sum-of-angles scan about
33 min. Three things stood in the way, in order:
1. The free-joint ranking by 3-unknown equations put every pair containing th_3 first. th_3 is
   in the arm's only Pieper triple, the shoulder (joints 2, 3, 4), and those attempts solved
   nothing (28 s, 29 s, 29 min). `rank_by_restock` now ranks first by "the remaining arm keeps a
   Pieper triple", then by "the free joints sit at the ends of the chain", then by 3-unknown
   equations. d_1 + th_8 leaves exactly Panda; it ranked 22nd of 28 before, 2nd now, behind
   th_7 + th_8 (which keeps the triple too, and solves nothing in 19 min).
2. `mined_meqns()` trimmed constant rows only at the tool end. With the rail d_1 free, row 1 is
   constant too, and the invariants still carried it. It now trims both ends: splits (1,7)..(6,7),
   (2,6), (3,5), Panda's own pattern one frame along.
3. The invariant that unlocks the solve, |P|^2 of split (3,7) in th_5 alone, has 201 operations
   (Panda7's counterpart: 184): the rail adds -2*Py*l_1 and -2*Pz*d_1 on the known side.
   `MAX_OPS_LONG` went from 200 to 300.

Then it solves in 14.5 min with d_1 and th_8 free, order th_5, th_6, th_7, th_2, th_3, th_4, 16
branches. Closed-loop check: probe recovered; 132 of 280 joint vectors miss T. At the probe's free
values branches 4-11 are exact (2e-16) and the other eight miss by 0.9, as on Panda. All 16
optima reach T to 5e-15, none at a branch's edge.

A throwaway script that imports `onevar_ik` before `ik_driver` broke `kin_cl`: it receives
`get_deps`, `Node` and `Edge` through a loop of `import *` lines that works only in `ikSolver.py`'s
import order. `kin_cl` now calls `hf.get_deps`; `Node` and `Edge` still depend on the order.

**RR7** does not solve: fixing any one joint leaves a 6R arm with an offset at every joint, no
Pieper triple, and no 1-, 2- or 3-unknown equation for any candidate. It needs a search over the
free joint and one assumed joint together (`numeric_only`, still a stub). Left for later.

**6x6 minors of RR7's symbolic Jacobian** (Berkowitz determinant, not simplified, count_ops),
for the question whether a symbolic null vector is practical: in the hand frame 25k-471k per
minor (the Jacobian's entries total 2239); in frame 3, 13k-43k (entries 466). Each takes under
2 s to form.

**The first long test run (S6 step 4, 2026-12-11).** `robot_tests --long`, 3185 s for both arms
(warm FK caches). Panda7: th_7 free, 16 branches, 748 of 1476 joint-solution-vectors reach T.
RailPanda8: d_1 and th_8 free (candidate 2 of 3), 16 branches, 148 of 280. The same numbers as
the S6 step 3 measurements above; the misses are the extra ± square-root branches, as on Panda.
The run exits 1 on them, as the full test run does on Panda.

**Joint limits and the turn of an angle.** The closed form builds joints from sums
(th_1 = th_123 - th_2 - th_3), so its raw angles reach 5.8 rad on Planar4R. The joint-limit merit
scored those raw angles, and gave 0 to a joint-pose well inside its limits but one turn off. On
Planar4R with limits ±3.0, one target of eight returned a merit of 1.91 where 5.06 exists. The
merit now moves each revolute joint into [low, low + 2π) first (`wrap_from` in `REDUNDANT_CORE`),
`solve_<R>` returns that turn, and the eight targets match a brute-force scan of the free joint.
De-duplication of optima now measures a prismatic joint in units of L_reach.


## C++ for redundant arms (S7): measurements, 2026-12-13

**Agreement.** `cpp_closed_loop_check --redundant`, six targets per arm (two with joint limits):
Planar4R 12 of 12 optima matched, Planar5R 12, Panda7 100, RailPanda8 132; none missing or extra,
branches and merits equal (merit to 1e-9 relative). The C++ copies the python step for step,
including the order cells are visited in a piece (so a tie for a piece's best sample breaks the
same way) and python's `%` sign rule (`py_mod`), which is why the optima agree one for one.

**Speed** (one target, `-O2`): Planar4R about 2 ms against 31 ms in python; Planar5R (64 x 64
grid) 19 ms against 0.57 s; Panda7 37 ms against about 3.5 s; RailPanda8 86 ms against about
11 s. Compiling a long arm's file takes 12 s.

**Optima at a branch's edge.** On Panda7 and RailPanda8 a few optima stop where their branch
stops being correct, at a pose error of about 6e-7, just inside `ACCEPT_TOL` (1e-6 L_reach) and
outside the checkers' `TOL` (1e-7). Both languages return them, and both checkers flag them; it is
a property of the search (S6), not of the C++.

**One warning avoided.** Eigen's `JacobiSVD` with its default preconditioner trips a GCC
`-Wmaybe-uninitialized` false positive inside Eigen under `-Wall -Wextra`. Every SVD in
`ikbt_redundant.h` uses the `FullPivHouseholderQR` preconditioner, as the generated `cond()` does,
and the files compile without warnings.

