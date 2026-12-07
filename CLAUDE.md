# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

IKBT symbolically computes the forward kinematic equations (FK) and Jacobian matrix, and then
solves the closed-form inverse kinematics of a serial-chain manipulator.  The current version adds
a symbolic-numerical "hybrid" method for arms which IKBT cannot solve symbolically.  A behavior tree (BT)
selects among rule-based "solver leaves" (the algorithms a human expert would apply) and ticks repeatedly until
every joint variable is solved. Output is a LaTeX report plus generated Python and C++ code.  Theory of 
operation is documented in the peer-reviewed report:  @IKdocs/IKBT_JAIR_2019.pdf.

Dependencies: Python 3, `sympy`, `numpy` (LaTeX distribution needed only to compile the report). No packaging
files — everything runs from the repo root as modules.

**`IKdocs/TESTING.md` is the one-page orientation** — what to run, when, what each command asserts,
and where every log and artifact lands. Read it (especially "Testing Overview") before adding a test.

**`IKdocs/USER_MANUAL.pdf`** (source `LaTex_src/USER_MANUAL.tex`; rebuild the PDF after editing it,
build command in its header) is for the person *using* the outputs: which files a solve writes,
how to call each method's Python and C++, how to check them. Every report's last section,
*Files Produced for <Robot>* (`output_latex.generated_files_section()`), lists that robot's files
and points there; it follows the same rule as `robot_tests.artifacts_owed()` -- change both.

**`IKdocs/DEV_NOTES.md`** carries the rationale that does not belong inline in the source: measured
numbers, dated decisions, and designs that were tried and abandoned. Nothing there is needed to
read or change IKBT; it is where a "why is it like this?" question gets answered.  

## Terminology (must use)

Never write a bare "pose". In anything written for this project (explanations, comments, docs,
commit messages) say which one is meant:

- **joint-pose**: a joint vector `q`, a point in joint space.
- **end-effector-pose**: a 4x4 transform `T`, where the hand is in task space. `T = FK(q)`.
- **joint-solution-vector**: one complete joint vector `q` returned by an IK call for a given `T`
  (one per branch of the solution). Not "row", or "solution" on its own.
- **test-robot-set**: a hard-coded list of robot names that a test runs, with a comment saying
  why those robots (`ROBOT_LIST`, the full set; `QUICK_ROBOTS`, the quick set). A robot can be in
  several or none; its JSON file does not say which. **test run**: one `robot_tests` run over a
  test-robot-set (full test run, quick test run). **checked-in record**: the stored outcome of
  the full test run (`tests/records/full_run.json`, `.txt`), which `--diff` compares against; a
  stage's *declared record changes* are the entries it expects to change.
- **Never "baseline"**, and no "gate" for a test: say *checked-in record*, *quick test run*,
  *compile check*, *`--strict`* (exit 1 on any failure). "Gate" stays only for a condition that
  admits or blocks a branch of the tree (the rank gate, the hybrid branch's gate).
- **Never "sweep".** Say *test run* (running robots), *sampling* / *error curves* (the one-variable
  search's grid over the assumed variable), or *traverse the self-motion* (moving a redundant arm
  without moving its end-effector-pose).

## Commands

All commands must be run **from the repo root** (module imports are package-relative):

```bash
python3 ikSolver.py Wrist          # full IK solve (Wrist is the fast one; no arg -> Wrist)
python3 ikSolver.py Puma --long    # ... report shows where each solution came from (--longreport: same)
python3 ikSolver.py Stanford --special  # ... and solve again on each clean degenerate condition (S4b, in progress)
python3 fkOnly.py <RobotName>      # forward kinematics + Jacobian only (py, LaTeX, and C++)

python3 -m tests.leavestest        # main unit-test suite (basic classes + all leaves)
python3 -m tests.leavestest html   # same, writes an HTML report via HTMLTestRunner
python3 -m tests.helpertest        # helperfunctions only
python3 -m ikbtfunctions.ik_robots  # validate every Robot_Models/*.json
python3 -m ikbtleaves.sincos_solver  # run one leaf's self-test (every leaf file has a __main__)
python3 -m ikbtbasics.kin_cl         # basic kinematic classes self-test

python3 -m scripts.robot_tests --quick    # quick test run: every BT path, 6 robots, codegen + IK check
python3 -m scripts.robot_tests --quick --list  # what those six robots stand for
python3 -m scripts.robot_tests --full    # all 32, codegen + IK check, record the outcome
python3 -m scripts.robot_tests --full --diff  # ... and diff it against the checked-in record
python3 -m scripts.axis_triple_check       # DH joint-axis geometry vs. numeric FK (exit 1 on mismatch)
python3 -m scripts.subspace_report         # n, generic rank m, kr for every robot, from the DH tables

python3 -m scripts.tube_map Puma           # solution graph as a subway map -> graphs/Puma_tube.svg
python3 -m scripts.bt_diagram              # the BT itself, as slides -> IKdocs/IKBT_BT_p1..p3.svg

python3 -m scripts.check_solution_sets Puma                   # is the SYMBOLIC solution set correct? (10 random poses)
python3 -m scripts.check_solution_sets Puma --poses 20 --strict # ... exit 1 unless EVERY version reproduces EVERY pose
python3 -m scripts.numerical_closed_loop_sol_check Puma       # is the GENERATED python IK correct?
python3 -m scripts.numerical_closed_loop_sol_check Raven-II   # ... same command for a HYBRID robot
python3 -m scripts.numerical_closed_loop_sol_check Puma --degenerate  # all three IK modes at degenerate targets
python3 -m scripts.numerical_closed_loop_sol_check MiniDD --closest   # closest_<R>: sound, a local minimum, not beaten
python3 -m scripts.numerical_closed_loop_sol_check C-Arm --breaks     # one-variable search beside the poles of its closed form, and the T-alone warning

python3 -m scripts.cpp_expr_check                             # do the two expression printers agree?
python3 -m scripts.cpp_closed_loop_check --keep               # is the GENERATED C++ correct, and does it match the python?  (all 3 paths)
python3 -m scripts.cpp_closed_loop_check --all --compile-only # the compile check
python3 -m scripts.cpp_closed_loop_check --fk Puma            # FK/Jacobian, elementwise vs python
python3 -m scripts.cpp_closed_loop_check --dls Puma           # pin ikbt_dls.h against numeric_ik
python3 -m scripts.cpp_closed_loop_check --onevar C-Arm       # same root set as the python search?  (random and near-break poses)
python3 -m scripts.cpp_closed_loop_check --hybrid Raven-II    # same refined postures?
python3 -m scripts.cpp_closed_loop_check --degenerate Puma    # C++ checked mode = python's, repaired mode sound?
python3 -m scripts.cpp_closed_loop_check --closest MiniDD     # C++ closest() = python's, slot for slot?
```

How to compile the report: `cd LaTex && pdflatex ik_solution_<RobotName>.tex`  

After compiling a report, please remove all LaTex junk (.log, .bbl, etc etc files).  Leave only .tex and .pdf files. 

This package produces generated code artifacts, which are not source code for the project itself:
`fk_eqns/` (FK pickle cache), `CodeGen/Python/`, `CodeGen/Cpp/`,
`LaTex/` (everything in it), `logs/`, `graphs/`.

`LaTex_src/` **is** source: `IK_preamble.tex` and `IK_close.tex` are read and inlined by
`output_latex.py`, so a generated report is self-contained. They live apart from `LaTex/`
 so that wiping the reports cannot take the templates with them
(`LaTex_src/cleanLaTexFolder` does that wipe, from the repo root). `USER_MANUAL.tex` lives there
too, for the same reason; its PDF goes to `IKdocs/`.

`Robot_Models/` **is** source: one JSON file per robot, the robot definitions.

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

FK pickle cache directory (fk_eqns) or individual pickle files within it can be deleted at any time without penalty (except some added 
execution time). 

## Architecture

### Pipeline (`ikSolver.py` is the whole story, top to bottom)

Everything from step 2 on happens INSIDE the tree:  `ikSolver.py` calls `run_solver(name, None, bt)`,
and the blackboard starts from the robot's name.

1. `robot_params(name)` (`ikbtfunctions/ik_robots.py`) returns `[dh, vv, params, pvals, unknowns]` for a named
   robot, read from **`Robot_Models/<name>.json`**. To add a robot, add a file there; there is no python
   to edit (format: the docstring of `ik_robots.py`). **An invalid file stops the run**: `RobotModelError`
   lists every problem with what to change, and a mistyped name gets the closest names. **Every length is in
   metres**: `ikSolver.py` and `fkOnly.py` query an arm whose stretched-out length (sum of constant |a|, |d|)
   is outside 0.5-2.5 m, naming the cm/mm/inch reading that would fit, and wait for Enter at a terminal;
   a file whose unusual length is right says why in `"length_note"` (`ik_robots.length_check()`). Every
   report states the units beside the DH parameters. A file describes the robot only; which tests
   run it is a **test-robot-set**, a hard-coded list of names (`ROBOT_LIST`, the full set, is in
   `ik_robots.py`; each set's comment says why those robots).
2. **The rank gate**, `subspace_rank` (`ikbtleaves/redundancy.py`, on `ikbtbasics/subspace.py`): n joints,
   the generic rank m of the Jacobian, and kr = n - m, from the DH table alone, in well under a second
   (below). A redundant arm (kr > 0) gets the banner saying so and why, and goes no further.
3. `load_kinematics` calls `kinematics_pickle()` (`ikbtbasics/ik_classes.py`), which returns `[M, R, unknowns]` — a `mechanism`, a `Robot`, and
   the (possibly extended) unknown list. **It caches to `fk_eqns/<name>_pickle.p`.** FK computation and the
   sum-of-angles scan are slow, so they are done once. The cache is self-healing: a pickle that will not
   load, or whose DH table no longer matches, is silently recomputed and overwritten (`dh_tables_match()`). 
   Then `R.scan_for_equations(unknowns)` splits all   equations from the 4x4 matrix equations (each matrix element is an equation) into
   `L1`/`L2`/`L3p` (having 1, 2, and 3+ unknowns) — these go on the blackboard (`init_blackboard()`).
4. The BT is assembled by `bt_assembly.build_default_bt()` and ticked. The BT encodes the high level steps to 
produce a solution.
5. For a square arm (n = m), the BT implements three possible solution paths, tried in order. First, if it can find a symbolic solution to all unknowns, then it proceeds directly
to generate code and Latex output.  If that fails, the "one-variable" method declares ONE unknown to be a known parameter and solves
the rest of the arm symbolically -- the true arm, unmodified -- leaving a 1-D numerical search over that parameter.  If that fails too,
the "hybrid" method involves
1) finding a "low cost" modification to the DH parameters which creates a new solvable robot as close as possible to the original arm. 
2) Using the new solvable robot to get a set of approximate solutions.
3) Using a damped least squares numerical method to get the exact solution using FK and Jacobian Matrix of the original robot. 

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

### The behavior tree

`b3/` is a   locally modified copy of Behavior3Py (nodes return `b3.SUCCESS`/`FAILURE`/`RUNNING`; state
is stored on a `Blackboard`). 

**Node vocabulary.** `b3.Priority` is the standard **Selector** (a.k.a. Fallback) node: it ticks children in
order and stops at the first non-FAILURE. `b3.OrNode` is a local addition and is *not* a Selector — it
runs **all** its children and returns SUCCESS if any succeeded. `b3.Sequence` node tics each of its
children in order but if any of the children returns FAIL, it returns FAIL. It returns SUCCESS of all 
children succeed.
 

`pieper_geom_report` (`ikbtleaves/hybrid_ik.py`, was `no_pieper_id`) analyses the joint-axis geometry
and publishes `pieper_triples` / `pieper_ok` / `pieper_latex`.   Pieper's condition states that if three 
consecutive axes are parallel or if they intersect at a point, then there is a symbolic solution.  
Pieper's condition is sufficient for a solution but not necessary.
 

 The hybrid approach requires a `simplified arm` which is a set of DH parameters close to the original
 arm but containing a Pieper triple. 
`simplified_arm` ranks the DH changes that would give the arm a triple, cheapest first by task-space
displacement, and publishes `simplification_candidates` / `simplification_choice`. 

**The solver appears THREE TIMES**, over three separate leaf sets (renamed ` (onevar)` and ` (hybrid)`). One
*instance* in three tree slots really would collide — b3 keys per-node state on the blackboard by node id
and `bt_problems()` rejects it — but separate instances are legal and get that state fresh for free.
A node repeated by a LOOP is not the same thing and does not collide, which is why the one-variable branch
retries with a single solver instance.  
 

### Leaf conventions (`ikbtleaves/`)

Most solvers are an **ID node + solve node in a `b3.Sequence`**: the ID node scans the equation lists for a
pattern it can handle and stashes state on the blackboard, the solve node does the sympy work. Each leaf file
also contains a `test_<name>_id` action that fabricates a blackboard for unit testing, plus a
`TestSolverNNN(unittest.TestCase)` class. `TEMPLATE_solver.pyX` is the starting point for a new leaf (the `X`
keeps it out of the import system). All leaves have a `BHdebug` flag, wired to commented-out per-robot debug
blocks in `ikSolver.py`.

Non-solver leaves: `assigner_leaf` (round-robins `curr_unk` over unsolved unknowns, but see **Offer a
determined variable first** below), `rank_leaf` (when both
tan and sin/cos solved a variable, picks fewer solutions / fewer dependencies, then calls `set_solved`),
`updateL` (re-scans equations and folds `R.kequation_aux_list` SOA definitions into L1/L2/L3p),
`comp_detect` (termination), `sum_id` (identifies sum-of-angles terms; the actual solving is left to the
algebra leaf), `sub_transform` / `x2y2_transform` (equation transforms, the latter is Craig eqn 4.65). 
`disambiguate` runs once after the symbolic loop, in all three branches: where an unknown has two
solutions, it searches the equations NO leaf used (Groebner elimination, small subsets, 2 s per try,
20 s per unknown) for one expression that decides the branch, checks it numerically at random
joint-poses, and replaces the pair. Always SUCCESS; a pair it cannot resolve stays.

**THE RULE, precisely.** An unsolved unknown is **determined** when `Robot.kequation_aux_list` holds a
*definition* of it — an equation whose LHS is that unknown's own symbol and whose RHS is free of
transcendental functions and mentions only joint variables that are **already solved**.  

### Numerical IK (`ikbtbasics/numeric_ik.py`)

The hybrid method's correction step: damped least squares (Levenberg-Marquardt) refining a closed-form seed
against the true arm's FK. **Standalone** — it takes an FK callable, a Jacobian callable, a seed and a
target pose, and knows nothing about the tree, so it is validated on robots that already solve
exactly (perturb a known-good pose, confirm it comes back) with no dependence on the hybrid branch.

`dq = J'(JJ' + lam^2 I)^-1 e`, with the residual `e = [dp ; w_rot*theta*axis]` and the scalar
metric `||e||`, its 2-norm, so the step and the stopping test minimise the same thing. The
Jacobian's rotation rows are scaled by `w_rot` to match. It converges quadratically, and it
converges at the wrist singularity `th_5 = 0` where an undamped Newton step does not exist —
which is what the damping is for. At a target the arm cannot reach it stops as **`stationary`**,
where the relative gradient `||J'e|| / (||J|| ||e||)` falls below 1e-8 (or below 1e-6 once no
step improves), and the metric is the distance left: an answer, not a failure. Convergence data:
@IKdocs/DEV_NOTES.md.

**ONE LENGTH, `L_reach`** (`dh_analysis.L_reach()`, `numeric_ik.L_reach(M)`): half the arm
stretched out, the sum of |a| and |d| over the constant DH cells, all rows. It is `w_rot` (one
L_reach per radian) in every generated module and both languages, and every tolerance, watch
scale and sampling range that must scale with the arm. `w_rot` has no default in the numerics.

Two non-obvious requirements, both learned the hard way:

- **Everything flushes** (`_say()`). Python buffers stdout when it is not a terminal, so under
  `> log` or `| tee` nothing appears until the program exits — a long solve prints nothing for
  12 minutes and then everything at once.
- **Reporting may never break a solve.** `pass_done()` and `finished()` catch their own errors and
  print a warning instead: they are called on every pass, and a solve that took minutes must not be
  thrown away because a status line would not format.

Output is **line-oriented, never `\r`-animated** — a `\r` progress bar collapses in a captured log
into one unreadable multi-kilobyte line. Do not add animation.

### Null space, guards and merits (`ikbtbasics/nullspace.py`)

Numeric tools for a redundant arm at one joint-pose, from its Jacobian alone (no closed form, no
target, no branch): `null_basis()` gives **N = dq/dpsi = [I ; -J_s^-1 J_p]**, the null-space basis in
the coordinates of the free joints psi, which is exactly the derivative of the closed form q(psi);
`cond_pair()` the two advisory guards, **cond(J_m)** (is the ARM near a singularity) and
**cond(J_s)** (is psi a good COORDINATE here -- a chart singularity, which cond(J) cannot see);
`manipulability()` Yoshikawa's w over the m nonzero singular values; `jl_merit()` the product of
smootherstep joint-limit merits, flat over the middle 80% of each range. `nullspace()` and `merit()`
scale the rotation rows by `w_rot` first, as `cond_<R>` and the DLS do, so a threshold means the
same on a metre and a millimetre model; N does not depend on the scaling. For m < 6, J_m is
U_m^T J from the SVD. It is the **test oracle** for the generated `nullspace_<R>(q)` (stage S5),
validated on Planar4R by hand (the planar Jacobian, a finite difference of the hand-worked closed
form q(th_1), Cauchy-Binet) and on RR7, Panda7, RailPanda8 against the SVD null space.
`subspace.arm_numeric()` supplies FK and the geometric Jacobian straight from the DH table, for
arms with no `FK_numeric` module and any number of rows. Theory:
`IKdocs/redundant_arms_feasibility.md` §2-§6.

### Hybrid code generation (`ikbtfunctions/output_hybrid_python.py`)

What a hybrid solve delivers, for `Raven-II` (true) simplified to `Raven-II_a_5_0` (derived) --
the only robot in `ROBOT_LIST` that takes this path:

| file | describes | written by |
|---|---|---|
| `LaTex/ik_solution_Raven-II.tex` | **both arms** | `output_latex_solution(..., hybrid=, R_true=)` |
| `CodeGen/Python/IK_hybrid_Raven-II.py` | the two phases | `write_hybrid_top()` |
| `CodeGen/Python/FK_numericRaven-II.py` | true arm, FK **and Jacobian** | `write_fk_module(jacobian=True)` |
| `CodeGen/Python/IK_equationsRaven-II_a_5_0.py` | derived arm, closed form | `output_python.output_python_code()` |
| `CodeGen/Python/FK_numericRaven-II_a_5_0.py` | derived arm, FK | `write_fk_module(jacobian=False)` |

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
 

### The one-variable branch (`ikbtleaves/onevar_ik.py`)

The newest strategy, and the one tried **before** hybrid: declare ONE unknown to be a known parameter and
the rest of the arm solution often falls out symbolically.  Method and 1-D search from Friedman et al., 2010
(`IKdocs/`), whose arm is `Robot_Models/C-Arm.json`.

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
 
**What a one-variable solve delivers**, for e.g. `C-Arm` with `th_6` assumed known:

| file | describes | written by |
|---|---|---|
| `LaTex/ik_solution_C-Arm.tex` | the equations **and the assumption** | `output_latex_solution(..., onevar=)` |
| `CodeGen/Python/IK_onevarC-Arm.py` | the 1-D search — **the entry point** | `output_onevar_python.write_onevar_top()` |
| `CodeGen/Python/IK_conditionalC-Arm.py` | the closed form, `th_6` an argument, and its watch values | `output_python.output_python_code(..., known=)` |
| `CodeGen/Python/FK_numericC-Arm.py` | this arm's FK **and Jacobian** | `output_numeric_common.write_fk_module()` |

`IK_conditional`, never `IK_equations`: that name means an unconditional inverse kinematics for the
robot, and these equations hold only where the assumed value is right. `ikin_C_Arm_given(T, th_6)`
takes the assumed value as an **argument**, not a module constant — it is not a property of the arm,
it is what the search samples — and returns a **complete** joint vector with `th_6` in its own chain
position, so it can go straight into FK.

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

**A DEGENERATE CONDITION OF T ALONE IS WARNED ABOUT, NOT REPAIRED** (stage S4c). A watch value
that does not move with the assumed variable (ArmRobo's d_6 divides by `r_23`) is the same at every
value the search tries, so no grid locates it, and near it the closed form loses precision
everywhere: postures go missing from |r_23| ≈ 1e-9, and from 1e-12 none is found (DEV_NOTES).
`target_watches()` (`output_checked_python.py`) picks those watch values at codegen by following
the closed form's own definitions in solve order (`psi_dependent()`): `sin(th_3v1)` is constant in
ψ when th_3 was solved from T alone. They are emitted as `TARGET_WATCHES` / `watch_target()`;
`solve_<R>` reads them at `TARGET_PROBES` values and, below `WATCH_TOL`, puts `degenerate_target`
on every dict, the condition in `watch`, and where nothing was found returns one dict with `exists`
False, so `[]` keeps meaning nothing found AND nothing near. The fix for such a condition, where
it is clean, is a symbolic special-case branch (S4b).

`IK_onevar<Robot>.py`'s `__main__` picks a **random** pose and **prints its seed**; pass the seed back
(`python3 CodeGen/Python/IK_onevarC-Arm.py 12345`) to get that pose again. A fixed seed exercises one
pose forever and what goes wrong here is pose-dependent. It re-measures each solution's error from the
joint vector actually returned, rather than reprinting the number the search accepted.

### Three IK modes on the symbolic path (`output_checked_python.py`, `Cpp_src/ikbt_checked.h`)

A closed form can break where the arm is fine: a denominator vanishes, or both atan2 arguments do
(Diankov 2010, §4.1, "degenerate cases"), and there it returns a wrong joint-solution-vector or none.
Design and measurements: `IKdocs/degeneracy_fix_plan.md`.
A caller picks how much checking it wants:

| mode | python | C++ (`namespace ikbt::<R>`) | returns |
|---|---|---|---|
| **symbolic** | `ikin_<R>(T)` in `IK_equations<R>.py` | `ikin(T)` | the closed form's B rows, nothing else |
| **checked** | `solve_<R>(T)` in `IK_checked<R>.py` | `solve(T)` | the same B rows, each a dict / `ikbt::IKSolution` saying how far to trust it |
| **repaired** | `solve_<R>(T, repair=True)` | `solve(T, true)` | as checked, with wrong or undefined rows at a degenerate target replaced by perturb-and-polish on the true arm |
| **closest** | `closest_<R>(T)` in `IK_checked<R>.py` | `closest(T)` | for a T the arm cannot reach (m < 6, or out of reach): the vectors whose FK comes nearest T, `fk_error` the distance left |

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

`cond_<R>(q)` (python `FK_numeric<R>.py`, C++ `cond()`) is the Jacobian's condition number with the
rotation rows scaled by `w_rot` = L_reach, so it does not change with the arm's size.

**SPECIAL CASES** (stage S4b, `IKdocs/redundancy_design.md` §4.7; `ikbtleaves/special_cases.py`;
on only with `ikSolver.py --special` while the stage is built). A formula-only degenerate condition
is **clean** when the formula breaks whenever one joint is at one value, whatever the others do
(`degenerate_conditions.clean_joint_values()`: random joint-poses with that joint held there, the
watch value below 1e-10 at every one). After the main solve, `build_special_cases()` solves the arm
again on each clean condition (substitute, drop the joint from the unknowns, a fourth solver
instance), keeps a result only if it reproduces random joint-poses on the condition, and puts the
main solution back exactly (`restore_main` restores the whole unscoped blackboard). **Only
`repair=True` uses them** (BH, 2026-12-06), in both languages: where a special case's watch values
are below `WATCH_TOL` its rows are repair's first seeds, `source` `'special'`, code `special_case`.
**A SPECIAL ROW FILLS A SLOT ITS CONDITION BROKE**, paired one to one, nearest first: crediting rows
by the nearest moved-target row, as perturb-and-polish credits its own finds, put all four of a
Stanford case's rows into slots that were already right, because beside a pole the broken
branches' moved rows are erratic (DEV_NOTES). The report gains a *Special cases* section.

**The report gains two sections** from `degenerate_conditions.py`: *Calling the IK* (the three
modes, and a reference to the USER_MANUAL for the keys and warning codes) and *Degenerate conditions* (every watch value, its condition written
out, a plain reading where the condition uses only T, and its class found numerically: **arm
singularity** where cond(J) is huge at a zero of it, **formula only** where the arm is regular
there, or **no zero found**). The same list goes to `graphs/<R>_degenerate.txt`.

### C++ code generation (`ikbtfunctions/output_cpp*.py`, `Cpp_src/`)

**`IKdocs/CPP_API.md` is the caller's reference** -- every type and function in `Cpp_src/` and in
the generated file, where each lives, what each solve path puts in it, and a compiled-and-run
example program per path. Written for someone calling the generated C++ from an application of
their own; read it before changing a generated signature.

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

### Latex output: Equations that fit the page (`ikbtfunctions/texwidth.py`)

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


### The long report: where each solution came from (`--long`, `--longreport`)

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

### The solution graph as a figure (`ikbtfunctions/graph2latex.py`)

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
 
### Closed Loop Testing
`scripts/numerical_closed_loop_sol_check.py` thoroughly tests a robot by 1) solving by either method
2) choosing some reachable end effector configurations 3) enumerating all IK solutions for a configurations
4) re running the IK solutions through FK and comparing with the reachable EE configuration of step 2 within
a numerical tolerance, and 5) confirming the joint vector of step 2 is itself among the returned solutions.
For a perfect result, all returned IK solutions (vector of computed joint values)
must match the selected EE configuration of step 2 (**sound**), and one of them must be the original
joint vector (**complete**).  Either failure fails the robot, on every path.
 
`scripts/numerical_closed_loop_sol_check.py` covers **all three paths from one command**. 

**Solutions vs. versions.** A variable has *solutions* (e.g. the two branches of an `asin`) and *versions* —
one per combination of its own solutions with those of everything it depends on.  For example, see `IKdocs/solExamp.tex'.


`create_solution_set()` builds a rectangular array of solutions.  
`solListMatrix` (rows = complete valid solution vectors, cols = unknowns in solve order) directly, 
 

**THE TWO NAMESPACES MUST STAY SEPARATE.** A *solution* name is `th_1s2` (branch 2 of `th_1`'s own equation);
a *version* name is `th_1v5` (row 5 of the solution matrix).  

 

## git etiquette

Please keep commit messages to 5 lines or less. 

# Future Work   

## Still open

Degenerate conditions are **fixed or warned about** (`IKdocs/IKBT4_status_and_roadmap.md`, S4).
The warning half is built (S4c: warning codes, `degenerate_target`); next, before S5:

1. **Fix** (stage S4b). Where a degenerate condition is clean (a joint value, or an equality in T
   alone, such as ArmRobo's `r_23 = 0`), re-solve under it and emit the branch, as IKFast does.
   It uses S4c's `psi_dependent()`.
