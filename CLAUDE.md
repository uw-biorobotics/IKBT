# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

IKBT computes the forward kinematics (FK) and Jacobian of a serial-chain manipulator symbolically,
then solves its inverse kinematics (IK) in closed form. A behavior tree (BT) picks among rule-based
"solver leaves" (the algorithms a human expert would apply) and ticks until every joint variable
is solved. For arms with no full closed form there are two fallbacks: a one-variable search and a
symbolic-numerical "hybrid" method. Output is a LaTeX report plus generated Python and C++ code.
Theory: Zhang and Hannaford, "IKBT: Solving Symbolic Inverse Kinematics with Behavior Tree",
JAIR 65 (2019), <https://www.jair.org/index.php/jair/article/view/11592>.

Dependencies: Python 3, `sympy`, `numpy` (a LaTeX distribution only to compile reports). No
packaging; everything runs from the repo root as modules.

## Writing: plain language, for a kinematics graduate student

Everything written for this project -- docs, comments, docstrings, commit messages, and this file --
is read by a robot-kinematics graduate student who has not read the code. Write for that reader:

- Say what a thing does and why, in ordinary sentences. Define a term the first time it is used.
- Prefer one concrete example (a robot, a joint, a number) to several qualifications.
- Be brief. Cut what the reader does not need to use or change the code; measurements, dated
  decisions and abandoned designs go in `../IKBTbackground/DEV_NOTES.md` (outside this repo).
- No ALL-CAPS slogans, no private shorthand ("slot", "rung", "the fourth mechanism") without a
  plain explanation beside it.
- Prefer the simple method that handles most cases and says when it cannot, over a complete one
  that is hard to explain. "Done is better than perfect": a piece can be improved later.

## Where the other documents are

| document | for |
|---|---|
| `IKdocs/TESTING.md` | what to run, when, what each check asserts, where logs land. Read "Testing Overview" before adding a test. |
| `IKdocs/USER_MANUAL.pdf` (source `LaTex_src/USER_MANUAL.tex`, build command in its header; rebuild after editing) | the person *using* the outputs: which files a solve writes, how to call them, the return keys and warning codes |
| `IKdocs/CPP_API.md` | every C++ type and function, with an example program per solve path. Read before changing a generated C++ signature. |
| `IKdocs/IKBT_prompt_history.md` | every prompt typed to Claude Code on this project, by date. A hook in `.claude/settings.local.json` appends each prompt to `IKdocs/prompt_log.jsonl`; `python3 -m scripts.prompt_history` rebuilds the .md from it |

Every report's last section, *Files Produced for <Robot>* (`output_latex.generated_files_section()`),
lists that robot's files and points to the USER_MANUAL. It follows the same rule as
`robot_tests.artifacts_owed()`: change both together.

**Background documents live outside this repo**, in `../IKBTbackground/` (to become a repo of its
own): design notes, the papers from the literature, and these four, which you will still want:

| document | for |
|---|---|
| `DEV_NOTES.md` | why things are the way they are: measurements, dated decisions, designs tried and abandoned |
| `IKBT4_status_and_roadmap.md` | the stage numbers (S0 ... S8) and what each delivers |
| `degeneracy_fix_plan.md` | the checked and repaired IK modes, and how repair relates to IKFast |
| `redundancy_design.md` | the plan for redundant arms (S5 onward) |

Nothing in this repo points to them: a user of IKBT does not have them. A code comment explains
itself in a sentence or two, and cites published work (author, venue, year) where that helps.

## Terminology (must use)

Never write a bare "pose". In anything written for this project, say which one is meant:

- **joint-pose**: a joint vector `q`, a point in joint space.
- **end-effector-pose**: a 4x4 transform `T`, where the hand is in task space. `T = FK(q)`.
- **joint-solution-vector**: one complete joint vector `q` returned by an IK call for a given `T`
  (one per branch of the solution). Not "row", or "solution" on its own.
- **test-robot-set**: a hard-coded list of robot names that a test runs, with a comment saying
  why those robots (`ROBOT_LIST`, the full set; `QUICK_ROBOTS`, the quick set; `LONG_ROBOTS`,
  the arms with more than 6 joints, slow, with their own record `tests/records/long_run.json`). A robot can be in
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
- **Name work by its roadmap stage** (`../IKBTbackground/IKBT4_status_and_roadmap.md`): "S5", a sub-stage
  "S4a", and a step inside a stage "S5 step 4". Never a bare "step 4", in messages, commits or docs.
- A variable's **solutions** (`th_1s2`: branch 2 of its own equation) and **versions** (`th_1v5`:
  row 5 of the solution matrix, one per combination with what it depends on) are two separate
  namespaces. Never mix them. Example: `IKdocs/solExamp.tex`.

## Commands

All commands run **from the repo root** (imports are package-relative):

```bash
python3 ikSolver.py Wrist          # full IK solve (Wrist is the fast one; no arg -> Wrist)
python3 ikSolver.py Puma --long    # ... report shows where each solution came from (--longreport: same)
python3 fkOnly.py <RobotName>      # forward kinematics + Jacobian only (py, LaTeX, and C++)

python3 -m tests.leavestest        # main unit-test suite (basic classes + all leaves)
python3 -m tests.leavestest html   # same, writes an HTML report via HTMLTestRunner
python3 -m tests.helpertest        # helperfunctions only
python3 -m ikbtfunctions.ik_robots  # validate every Robot_Models/*.json
python3 -m ikbtleaves.sincos_solver  # run one leaf's self-test (every leaf file has a __main__)
python3 -m ikbtbasics.kin_cl         # basic kinematic classes self-test

python3 -m scripts.robot_tests --quick    # quick test run: every BT path, 7 robots, codegen + IK check
python3 -m scripts.robot_tests --quick --list  # what those seven robots stand for
python3 -m scripts.robot_tests --full    # all 35, codegen + IK check, record the outcome
python3 -m scripts.robot_tests --full --diff  # ... and diff it against the checked-in record
python3 -m scripts.robot_tests --long --diff  # arms with more than 6 joints (15+ min each), own record
python3 -m scripts.axis_triple_check       # DH joint-axis geometry vs. numeric FK (exit 1 on mismatch)
python3 -m scripts.subspace_report         # n, generic rank m, kr for every robot, from the DH tables

python3 -m scripts.tube_map Puma           # solution graph as a subway map -> graphs/Puma_tube.svg
python3 -m scripts.bt_diagram              # the BT itself, as slides -> graphs/IKBT_BT_p1..p3.svg

python3 -m scripts.check_solution_sets Puma                   # is the SYMBOLIC solution set correct? (10 random poses)
python3 -m scripts.check_solution_sets Puma --poses 20 --strict # ... exit 1 unless EVERY version reproduces EVERY pose
python3 -m scripts.numerical_closed_loop_sol_check Puma       # is the GENERATED python IK correct? (any path)
python3 -m scripts.numerical_closed_loop_sol_check Puma --degenerate  # all three IK modes at degenerate targets
python3 -m scripts.numerical_closed_loop_sol_check MiniDD --closest   # closest_<R>: sound, a local minimum, not beaten
python3 -m scripts.numerical_closed_loop_sol_check C-Arm --breaks     # one-variable search beside the poles of its closed form, and repair
python3 -m scripts.numerical_closed_loop_sol_check Planar4R           # redundant: optima reach T, J N = 0, each a local maximum

python3 -m scripts.cpp_expr_check                             # do the two expression printers agree?
python3 -m scripts.cpp_closed_loop_check --keep               # is the GENERATED C++ correct, and does it match the python?  (every path)
python3 -m scripts.cpp_closed_loop_check --all --compile-only # the compile check
python3 -m scripts.cpp_closed_loop_check --fk Puma            # FK/Jacobian, elementwise vs python
python3 -m scripts.cpp_closed_loop_check --dls Puma           # pin ikbt_dls.h against numeric_ik
python3 -m scripts.cpp_closed_loop_check --onevar C-Arm       # same root set as the python search?
python3 -m scripts.cpp_closed_loop_check --hybrid Raven-II    # same refined postures?
python3 -m scripts.cpp_closed_loop_check --degenerate Puma    # C++ checked mode = python's, repaired mode sound?
python3 -m scripts.cpp_closed_loop_check --closest MiniDD     # C++ closest() = python's?
python3 -m scripts.cpp_closed_loop_check --redundant Planar4R # C++ solve() = python's optima?
```

To compile a report: `cd LaTex && pdflatex ik_solution_<RobotName>.tex`. Afterwards remove the
LaTeX by-products (.log, .aux, .bbl, ...); leave only .tex and .pdf.

## Source and generated files

**Generated** (not project source; safe to delete and regenerate): `fk_eqns/` (FK pickle cache,
any file can be deleted at the cost of recomputing it), `CodeGen/Python/`, `CodeGen/Cpp/`,
`LaTex/`, `logs/`, `graphs/`.

**Source:**

- `Robot_Models/`: one JSON file per robot. To add a robot, add a file; there is no python to
  edit (format: the docstring of `ikbtfunctions/ik_robots.py`). A file ends at the last joint's
  frame: no fixed row for a flange or tool. As usual in IK, the caller applies those offsets
  (Panda's flange, then a gripper bolted to it): to place the tool at `T_tool`, solve for
  `T = T_tool * (T_offset)^-1`, where `T_offset` is the fixed transform from the last joint's
  frame to the tool.
- `LaTex_src/`: `IK_preamble.tex` and `IK_close.tex`, which `output_latex.py` inlines into each
  report, and `USER_MANUAL.tex`. They are kept out of `LaTex/` so wiping the reports
  (`LaTex_src/cleanLaTexFolder`) cannot take them.
- `Cpp_src/`: the hand-written C++ headers (`ikbt_types.h`, `ikbt_pose_error.h`, `ikbt_dls.h`,
  `ikbt_search.h`, `ikbt_checked.h`, `ikbt_redundant.h`) and a vendored, unmodified Eigen 3.4.0 in
  `Cpp_src/third_party/eigen3/`. There is one copy for the whole package: a generated `.cpp`
  includes them by a relative path (`../../../Cpp_src/ikbt_types.h`, computed by
  `output_cpp_common.src_includes()`), so a fix to a header reaches every robot without
  regenerating. A robot's directory must keep its position relative to `Cpp_src/`.

## Architecture

### Pipeline

`ikSolver.py` calls `run_solver(name, None, bt)`; everything below happens inside the tree.

1. **Load the robot.** `robot_params(name)` (`ikbtfunctions/ik_robots.py`) reads
   `Robot_Models/<name>.json` and returns `[dh, vv, params, pvals, unknowns]`. An invalid file
   stops the run with a list of what to fix; a mistyped name gets the closest names. Lengths are
   in meters: an arm whose stretched-out length is outside 0.5-2.5 m triggers a query naming the
   cm/mm/inch reading that would fit, unless the file explains itself in `"length_note"`.
2. **The rank gate** (`ikbtleaves/redundancy.py`, `ikbtbasics/subspace.py`): from the DH table
   alone, in under a second, it finds n joints, the generic Jacobian rank m, and kr = n - m. A
   redundant arm (kr > 0) is often a typing mistake, so it gets a banner saying why, then goes to
   the redundant path (below). The report states n and m.
3. **Load the kinematics.** `kinematics_pickle()` (`ikbtbasics/ik_classes.py`) returns a
   `mechanism`, a `Robot` and the unknowns, and caches them in `fk_eqns/<name>_pickle.p`, because
   FK and the sum-of-angles scan are slow. A stale or unreadable pickle is recomputed silently.
   `R.scan_for_equations()` sorts the matrix-equation elements into `L1`/`L2`/`L3p` (one, two,
   three or more unknowns) on the blackboard.
4. **Solve.** `bt_assembly.build_default_bt()` builds the tree. A redundant arm takes the
   redundant path (below). For a square arm (n = m) it tries three paths in order:
   - **symbolic**: every unknown in closed form;
   - **one-variable**: assume one unknown known, solve the rest symbolically, and search over the
     assumed value numerically (below);
   - **hybrid**: find a small change to the DH table that makes the arm solvable (a "simplified
     arm"), solve that, and refine its answers on the true arm by damped least squares (below).
5. **Write the outputs**: the LaTeX report and generated Python and C++.

Every path writes `FK_numeric<Robot>` (FK, Jacobian and `cond`) for the true arm in both languages,
through `ik_driver.emit_fk_modules()`. On the symbolic path a failure there (incomplete `pvals`) is
only a warning, so a long solve is not lost; on the other two paths the generated IK needs it.

### The behavior tree (`b3/`, `ikbtleaves/`)

`b3/` is a locally modified copy of Behavior3Py: nodes return `SUCCESS`/`FAILURE`/`RUNNING`, and
state lives on a `Blackboard`.

- `b3.Priority` is a Selector (Fallback): ticks children in order, stops at the first non-FAILURE.
- `b3.Sequence` ticks children in order and fails as soon as one fails.
- `b3.OrNode` (local) is *not* a Selector: it runs **all** its children and succeeds if any did.

The solver subtree appears three times, as three separate instances (the copies are renamed
` (onevar)` and ` (hybrid)`). b3 keys per-node state by node id, so one instance in two places would
collide, and `bt_problems()` rejects that. A node repeated by a loop is fine.

**Leaves.** Most solvers are an ID node plus a solve node in a `b3.Sequence`: the ID node finds an
equation pattern it can handle, the solve node does the sympy work. Each leaf file has a
`test_<name>_id` action that fakes a blackboard, a `TestSolverNNN` unittest class, a `__main__`, and
a `BHdebug` flag. Start a new leaf from `TEMPLATE_solver.pyX`.

Non-solver leaves: `assigner_leaf` (picks the next unknown to work on, offering a *determined* one
first: one whose definition in `Robot.kequation_aux_list` has a transcendental-free right side
mentioning only solved joints), `rank_leaf` (when two methods solved a variable, keeps the one with
fewer solutions and dependencies), `updateL` (re-scans the equations), `comp_detect` (termination),
`sum_id` (spots sum-of-angles terms), `sub_transform` / `x2y2_transform` (equation transforms; the
latter is Craig eqn 4.65), `cs_elim_transform` (below), and `disambiguate`, which runs once after
the symbolic loop and tries to replace a pair of solutions by the one that the unused equations
select.

`cs_elim_transform` takes two equations in x and y that are both linear in cos y and sin y, solves
them for cos y and sin y (Cramer's rule), and uses cos² + sin² = 1 to leave one equation in x. It
keeps the result only if it is linear in cos x, sin x, or a quadratic form p c² + q cs + r s² + k
(no linear terms), which `cs_quad_solver` solves through tan x. Test robots T6_080, T6_044 and
T6_054 solve in closed form because of it. It is last in the solver Priority, but it fires on any
variable that no other leaf can solve on that pass, so it can also change robots that already solved
(Planar4R). It rejects a result of degree 4 in cos x, sin x, which T6_056 and T6_067 need.

`pieper_geom_report` (`ikbtleaves/hybrid_ik.py`) checks Pieper's condition (three consecutive axes
parallel or meeting at a point: sufficient, not necessary, for a closed form). `simplified_arm`
ranks the DH changes that would create such a triple, cheapest first by task-space displacement.

### The one-variable path (`ikbtleaves/onevar_ik.py`, `output_onevar_python.py`, `Cpp_src/ikbt_search.h`)

Method from Friedman et al., Applied Bionics and Biomechanics, 2010; its arm is `Robot_Models/C-Arm.json`. One unknown is
removed from the `unknowns` list, so it becomes a parameter everywhere, and the rest is solved
symbolically. The robot itself is unchanged, which is why this path runs before hybrid: its answers
are exact for the real arm. `onevar_rank` picks which unknown to assume (the one that gives the most
one-unknown equations); up to 3 candidates are tried, reloading the robot each time. Candidates are
joints only, never a sum of angles such as th_34: the search scans one joint over its range.

The result is a **conditional** closed form, correct only at the right value of the assumed
variable. So it is written as `IK_conditional<R>.py` (never `IK_equations<R>.py`, which means an
unconditional IK), with the assumed value as an argument of `ikin_<R>_given(T, value)`.
`IK_onevar<R>.py` is the entry point: `solve_<R>(T)` searches the assumed variable's range for the
values where the pose error is zero, one error curve per branch, and returns the joint-solution-
vectors found. A root can hide from a uniform grid in several ways (a close pair, a spike at a
domain edge, a basin beside a pole of the closed form), so the search refines its grid until two
resolutions agree and adds a targeted check for each case; details in `../IKBTbackground/DEV_NOTES.md`. Near a degenerate
condition of T alone (ArmRobo's `r_23 = 0`), every result carries the warning `degenerate_target`,
and `solve_<R>(T, repair=True)` re-runs the search just off the condition and polishes the roots
back onto T. The python search is emitted into each module (`SEARCH_CORE`); the C++ one is written
once, in `Cpp_src/ikbt_search.h`.

### The redundant path (`ikbtleaves/onevar_ik.py`, `output_redundant_python.py`, `Cpp_src/ikbt_redundant.h`)

A redundant arm (rank m < n joints) has infinitely many joint-poses per end-effector-pose. The tree
declares n - m joints free (the one-variable leaves with `free = True`) and solves the rest in
closed form; `IK_redundant<R>.py`'s `solve_<R>(T)` returns the best joint-poses by manipulability.
In C++, `solve(T)` returns an `ikbt::IKFamily`, the python family dict member for key; the search
is written once, in `Cpp_src/ikbt_redundant.h`, step for step like the python `REDUNDANT_CORE`.
The solve records `redundant_source`, never `onevar_source`. Test arms: Planar4R, Planar5R, Panda7,
RailPanda8.
Design: `../IKBTbackground/redundancy_design.md` §4.3 "As built".

### The hybrid path (`ikbtleaves/hybrid_ik.py`, `output_hybrid_python.py`)

For Raven-II (the only robot in `ROBOT_LIST` on this path) the simplified arm is
`Raven-II_a_5_0`. Its closed form gives seeds, and damped least squares refines them on the true
arm. Two entry points, because choosing a seed is choosing a posture (elbow up or down), which only
the caller can decide:

```python
ikin_Raven_II_approx(T)          # the simplified arm's B rows, NaN rows in place: the seeds
refine_seed_Raven_II(T, q_seed)  # one seed refined on the TRUE arm -> one dict
refine_all_Raven_II(T)           # every seed refined, dict b from row b
```

### Numerical tools (`ikbtbasics/numeric_ik.py`, `ikbtbasics/nullspace.py`)

`numeric_ik.solve_numeric()` is damped least squares (Levenberg-Marquardt):
`dq = J'(JJ' + lam^2 I)^-1 e`, with `e = [dp ; w_rot*theta*axis]`. It takes FK and Jacobian
callables and knows nothing about the tree. At a target the arm cannot reach it stops as
`stationary`, and the remaining error is the distance: an answer, not a failure.

**One length, `L_reach`** (`numeric_ik.L_reach(M)`): half the arm stretched out, the sum of |a| and
|d| over the constant DH cells. It is `w_rot` (meters per radian) everywhere, and every tolerance
that must scale with the arm is a multiple of it.

`nullspace.py` holds tools for redundant arms at one joint-pose: the null-space basis in the
coordinates of the free joints, the two condition-number guards, manipulability and a joint-limit
merit. It is the test oracle for S5. Theory: `../IKBTbackground/redundant_arms_feasibility.md`.

### IK modes and return values (`output_checked_python.py`, `Cpp_src/ikbt_checked.h`)

A closed form can break where the arm itself is fine: a denominator vanishes, or both atan2
arguments do (Diankov 2010, §4.1). On the symbolic path a caller chooses how much checking to get:

| mode | python | C++ (`namespace ikbt::<R>`) | returns |
|---|---|---|---|
| symbolic | `ikin_<R>(T)` in `IK_equations<R>.py` | `ikin(T)` | the closed form's B rows |
| checked | `solve_<R>(T)` in `IK_checked<R>.py` | `solve(T)` | the same rows as dicts saying how far to trust each |
| repaired | `solve_<R>(T, repair=True)` | `solve(T, true)` | as checked; at a degenerate target, wrong rows replaced by perturb-and-polish on the true arm |
| closest | `closest_<R>(T)` | `closest(T)` | for a T the arm cannot reach: the joint-poses whose FK comes nearest |

The checked module carries its own guarded copy of the closed form (`guarded_closed_form()`, shared
by both languages). Each guard records a **watch value**, how far its formula is from breaking;
below `WATCH_TOL` (1e-8) the row is marked `degenerate`. The report lists every such condition in
its *Degenerate conditions* section.

**A branch that does not exist comes back as NaN.** Besides an arccosine out of range, this
happens at an `atan2(y, x)` whose two arguments came from different equations: on a wrong root of
an earlier variable, y² + x² is no longer k² and the row misses T (test robot T4_002, whose th_2
has two arcsine roots but whose arm has one solution). After a symbolic solve,
`ikbtfunctions/atan2_check.py` finds such atan2s numerically and writes them as
`atan2_chk(y, x, k2)`, NaN when y² + x² ≠ k2; an arm without them keeps its code. Not on the
one-variable or hybrid paths, where the closed form is evaluated away from its own solutions.

**One key table for every path**: `ikbtfunctions/solution_keys.py` defines the dict keys and the
warning codes (`warnings` holds codes such as `fk_check_failed`, never free text). C++ returns
`ikbt::IKSolution` with the same members. `TestSolver036` holds the C++ struct, the C++ code table
and the USER_MANUAL tables to it, so change them together.

### C++ code generation (`ikbtfunctions/output_cpp*.py`)

One file per robot, `CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp`, in `namespace ikbt::<Robot>`, holding
FK, Jacobian and whichever IK the tree found:

```cpp
#include "CodeGen/Cpp/PumaCppCode/Puma.cpp"
ikbt::Puma::ikin(T);
```

Build with `g++ -std=c++17 -O2 file.cpp -o x -lm`: the standard library and the vendored Eigen
only, no `-I`. Expressions are printed by `sp.cxxcode`. `#ifdef IKBT_MAIN` guards each file's
`main()`. `SOLUTION_PATH` in the file says which path produced it.

Each python generator function has one C++ counterpart written from it; the python is the
specification, and `cpp_closed_loop_check` checks they agree:

| python | C++ | emits |
|---|---|---|
| `output_python.output_python_code()` | `output_cpp.output_cpp_code()` | `ikin()` / `ikin_given()` |
| `output_numeric_common.write_fk_module()` | `output_cpp_common.fk_body_cpp()` | `fk()` / `jacobian()` / `cond()` |
| `output_checked_python.write_checked_module()` | `output_cpp_checked.write_checked_cpp()` | `solve(T, repair)` |
| `output_hybrid_python.write_hybrid_top()` | `output_cpp_hybrid.write_hybrid_top_cpp()` | `ikin_approx()` / `refine_seed()` |
| `output_onevar_python.write_onevar_top()` | `output_cpp_onevar.write_onevar_top_cpp()` | `solve(T, repair)` |
| `output_redundant_python.write_redundant_top()` | `output_cpp_redundant.write_redundant_top_cpp()` | `solve()` / `nullspace()` |
| -- | `output_cpp_robot.py` | the file around them |
| `output_numeric_common.expr_py()` | `output_cpp_common.expr_cpp()` | one expression |

### Report extras

- **Width fitting** (`ikbtfunctions/texwidth.py`): the report is compiled, equations TeX says are
  too wide are shortened by naming sub-expressions `K_i`, and the loop repeats. Width is measured,
  not predicted. Each equation sits on its own source line after a `%%IKBT-EQ <lhs>` marker.
- **Long report** (`--long`): under each variable, the equations it was solved from and where they
  came from (a matrix-equation element, or a transform), via `Robot`'s content-keyed equation
  registry (`Robot.eqn_id()`, `R.register()`). Off by default.
- **Solution graph** (`graph2latex.py`): a TikZ figure of which variable depends on which, rows by
  dependency depth, arrows toward what a variable depends on.
- **Subway map** (`scripts/tube_map.py`, run by hand): one coloured line per joint-solution-vector
  through the versions of each variable. It reads only `graphs/<robot>_graph.txt`.

### Closed-loop testing

`scripts/numerical_closed_loop_sol_check.py` tests any path with one command: pick joint-poses,
compute T = FK(q), run the generated IK, and require that every returned joint-solution-vector
reproduces T (**sound**) and that the original q is among them (**complete**). Either failure fails
the robot. `scripts/cpp_closed_loop_check.py` does the same for C++ and compares it with python.

## Rules that are easy to break

- **Output is flushed and line-oriented.** Use `_say()`-style flushed prints; python buffers stdout
  under `> log` or `| tee`. Never animate with `\r`: it turns into one huge line in a log. Test
  scripts print "xx% complete" lines.
- **Reporting never breaks a solve.** Status and report helpers (`pass_done()`, `finished()`)
  catch their own errors and warn: a solve that took minutes must not be lost to a format error.
- **Every IK entry point keeps every branch in its place, NaN included**, in both languages. Row b
  is branch b at every target; callers reject a non-finite row with `np.all(np.isfinite(q))` /
  `q.allFinite()`. An out-of-domain arccosine is normal, even at a reachable T.
- **`acos`, `asin`, `sqrt` are checked where they are used** and give NaN out of domain
  (`output_python.dc_rewrite()` in python; C++ does it natively). No hoisted range tests.
- **The guarded copy divides as `x / den_w(D)`, never `x * (1/D)`**, so it agrees with `ikin` to the
  last bit.
- **A parameter with no `pvals` entry is emitted in C++ as `XXXXX`**, a deliberate compile error.
- **`fkOnly.py` never writes `<Robot>.cpp`** (it would discard a solve's IK); it writes
  `FK_numeric<R>.h` instead. Writing `<Robot>.cpp` deletes superseded files from that robot's
  directory.
- **`FK_numeric*`, not `FK_equations*`**, for the numeric FK modules: `fkOnly.py` already writes
  `FK_equations<R>.py`, a different artifact.

## git etiquette

Keep commit messages to 5 lines or less.

## Still open

The redundant solver is built in Python and C++. Planar4R and Planar5R are in `ROBOT_LIST`; Panda7
(th_7 free) and RailPanda8 (d_1 and th_8 free) solve and are in `LONG_ROBOTS`. RR7 has no closed form
with any joint free and waits for `numeric_only`, after 4.0. S7 (C++) is built; its declared record
change (`cpp_robot` for the four redundant arms) still needs a full and a long test run. Next: S8,
the release (`../IKBTbackground/IKBT4_status_and_roadmap.md`).

Deferred: IKFast-style symbolic special-case branches (solve the arm again on a clean degenerate
condition). A working start is parked on branch `S4b-special-cases`; on Stanford it gave no
measurable gain over perturb-and-polish, so it waits until a robot needs it.
