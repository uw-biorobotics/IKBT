# Testing IKBT

## Testing overview:

Key thing to keep in mind is that failure of solvers is a normal outcome.  Many otherwise-practical robot
designs do not have known analytical, symbolic, solutions.  Testing therefore must focus on 1) Unit tests 
of modules, and 2) ability to solve robots that IKBT has already solved in earlier verions.

Some of the robots with known solutions which are correctly solved (as a fully symbolic solution) as of
now are

* Puma, Stanford, Chair_Helper, KawasakiRS007L

Verification of symbolic functionality can be demonstrating that these 4 robots still get a complete solution, 
generate the LaTex report, etc.   Fully closed loop testing is the most rigorous validation and this is available
(see below).  




## End-effector-pose, joint-pose, seed

Three words used throughout the checks below.  Keep them apart:

| term | space | meaning |
|---|---|---|
| **end-effector-pose** | task space | `T = FK(q0)`, a 4×4 transform:  where the hand is.  The checks make one from a random joint vector `q0`, so the arm reaches it by construction. |
| **joint-pose** | joint space | a joint vector `q` with `FK(q) = T`.  An end-effector-pose usually has several — Puma up to 8 (shoulder left/right × elbow up/down × wrist flipped or not).  The closed form gives the exact set. |
| **seed** | joint space | a `q` that the hybrid method's *derived* arm's closed form gives for `T` (Phase I).  Only approximately a true joint-pose;  Phase II refines it into one. |

On the hybrid path the chain is **end-effector-pose → Phase I → seeds → Phase II → joint-poses**, and
`FK` always means the *true* arm's:  a seed is judged by where it puts the real robot.

Everything runs from the **repo root** — module imports are package-relative.

There are six questions worth asking of a change, and one command for each.

| # | question | command | takes |
|---|---|---|---|
| 1 | Do the classes and solver leaves still work? | `python3 -m tests.leavestest` | ~45 s |
| 2 | Is the tree still well-formed? | `python3 -m tests.bt_assembly_test` | ~5 s |
| 3 | Did any path through the tree stop delivering? | `python3 -m scripts.robot_tests --quick` | ~5 min |
| 4 | Did anything move, anywhere, on any robot? | `python3 -m scripts.robot_tests --full --diff` | hours |
| 4b | ... on the arms with more than 6 joints? | `python3 -m scripts.robot_tests --long --diff` | 15 min or more per arm |
| 5 | Does the generated C++ still say what the generated Python says? | `python3 -m scripts.cpp_closed_loop_check --strict --keep` | ~2 min |
| 6 | Does the hybrid method give the *right* answers, not just ones that reach the end-effector-pose? | `python3 -m scripts.hybrid_test` | ~3 min |

Run 1–3 after any edit. Run 4 before a commit that touches the tree, a solver
leaf, or the code generators. Run 5 after touching a code generator — it needs
artifacts on disk, so run it after 3 or 4, or drop `--keep` and let it solve.
Run 6 after touching the hybrid branch or its code generators.
Every C++ check **skips cleanly with no `g++`**, the way the report-fitting
pass degrades with no `pdflatex`. Every one compiles `-std=c++17` against the
Eigen vendored in `Cpp_src/third_party/eigen3/`, so no system Eigen is needed
or used.

Why a particular threshold, timeout or expected count is what it is:
[DEV_NOTES.md](DEV_NOTES.md).

---

## 1. Unit tests — `tests/leavestest.py`

Exercises the basic classes and **every solver leaf** directly, with fabricated
blackboards. Each leaf file `ikbtleaves/*.py` carries its own
`TestSolverNNN(unittest.TestCase)` and a `test_<name>_id` action that builds
the blackboard that leaf needs; `leavestest.py` collects them.

```bash
python3 -m tests.leavestest           # text output
python3 -m tests.leavestest html      # writes an HTML report
python3 -m tests.helpertest           # helper functions only
python3 -m ikbtleaves.sincos_solver   # one leaf's self-test
python3 -m ikbtbasics.kin_cl          # basic kinematic classes
```

Test-class numbers are **global** and referenced from `leavestest.py`. When you
add a leaf, take the next free number. A stand-in object living inside a leaf
file must be named `test_*`, or the leaf-inventory scan in
`bt_assembly_test.py` mistakes it for a real leaf.

`TestSolver035` (`output_checked_python.py`) builds two toy closed forms that
degenerate where the arm is regular, an atan2(0, 0) and a division by zero, and
shows symbolic mode wrong, checked mode flagging it and repaired mode right.
`TestSolver036` (`solution_keys.py`) holds `ikbt::IKSolution` in
`Cpp_src/ikbt_types.h` to the key table, member for member.
`TestSolver037` (`ikbtbasics/subspace.py`) checks the generic rank from the DH table against
arms whose rank is known: the five redundant test arms, square arms of 3 to 6 joints, the two whose
alpha is not a multiple of pi/2, each banner cause on an arm built to have it, and a table with no
`pvals`. `TestSolver038` (`ikbtleaves/redundancy.py`) runs the gate's leaves, and the rank gate
alone on every arm in `REDUNDANT_ROBOTS` (all five redundant test arms): each is found redundant in
seconds, without touching the FK.
`TestSolver039` (`ikbtbasics/nullspace.py`) checks the null-space basis, guards and merits on
Planar4R by hand (its planar Jacobian, a finite difference of its hand-worked closed form with
th_1 given, Cauchy-Binet), on Planar5R (kr = 2) and the three spatial test arms against the SVD
null space, for unit invariance, at a chart singularity that cond(J) does not see, and the
joint-limit merit's values and smoothness.

**This is where solver-method coverage belongs.** Re-solving a whole robot to
reach one leaf pays minutes for what a unit test buys in milliseconds.

## 2. Tree structure — `tests/bt_assembly_test.py`

Checks the tree is well-formed: no missing root, no empty composite, no class
used where an instance was meant, leaves paired with their ID nodes and in
order, no shared node or cycle, names unique, `codegen` off unless asked. It
also asserts the properties that are easy to undo by accident — that
`pieper_geom_report` **gates nothing**, that `report_gen` is last and shared,
that `simplified_arm` is the hybrid branch's gate, that the rank gate
(`subspace_rank`, then `load_kinematics`) heads the root and `Analysis` has two
branches, admitted once each by `is_redundant` and `is_square`, and that the tree contains
no `Inverter`.

The tree is the same for every robot, so this needs no robot and takes seconds.

## 3–4. Test runs — `scripts/robot_tests.py`

**One program answers all three end-to-end questions**, over a **test-robot-set**
(a hard-coded list of robot names): `--full` runs `ROBOT_LIST` (`ik_robots.py`), `--quick` runs
the seven `QUICK_ROBOTS`, one per path through the tree, and `--long` runs `LONG_ROBOTS`, the arms
with more than 6 joints (Panda7, RailPanda8), which take 15 minutes or more each. The long test
run has its own checked-in record, `tests/records/long_run.json` (and `.txt`; about 55 min for both
arms), and a per-robot limit of 4 h,
so the full test run and its record are the same whether or not it was run. A robot can be in several sets or in none;
each set's comment says why those robots. It forks one child per
robot (`PYTHONHASHSEED=0`), solves, and hands the result back as fenced JSON.

1. **What solves** — status, solved count, per-variable method, version count,
   whether the hybrid branch took over.
2. **What crashed** — a child that dies, calls `quit()`, or hangs comes back as
   a `crash` or `timeout` row with its traceback, and the test run carries on.
3. **Is the generated code correct** — with `--closed-loop`, every robot that
   produced artifacts is round-tripped through the code IKBT just wrote.

```bash
python3 -m scripts.robot_tests --quick            # 7 robots, one per tree path
python3 -m scripts.robot_tests --full            # all 34, codegen + IK check
python3 -m scripts.robot_tests --full --diff     # ... and compare to the record
python3 -m scripts.robot_tests --long --diff     # arms with more than 6 joints, own record
python3 -m scripts.robot_tests --robots Puma Wrist --codegen --closed-loop
python3 -m scripts.robot_tests --quick --list     # what the seven robots stand for
```

`--quick` is the fast one: the seven robots that cover the distinct **paths**
through the tree (symbolic 6-DOF, symbolic 5-DOF/prismatic, three one-variable
solves, hybrid-complete, redundant). It saves nothing and asserts everything.

**Most of a test run asserts nothing.** "Does not solve" is a legitimate entry —
most of `ROBOT_LIST` does not solve completely. Three things are asserted, all
*rules* applied to every robot alike; there is no per-robot table of accepted
results:

- **the artifacts a finished solve owes** (`artifacts_owed()` in
  `robot_tests.py`);
- **no variable depends on itself** -- an `edge X X` line in a freshly written
  `graphs/<robot>_graph.txt` (`self_edges()`). A solution containing its own
  unknown is not a solution, and the report's TikZ figure leaves such an edge
  out;
- **the closed-loop requirements**, for every robot that generated IK: every
  returned joint vector reproduces `T`, the probe joint vector is among them,
  and generated IK that cannot be run at all is a failure.

### Exit status

`0` = nothing to report. `1` = a rule was broken, or (with `--diff`)
something moved. `2` = the run was refused (e.g. diffing a codegen record
against a non-codegen one).

### The record and the diff

`--diff` classifies every robot as unchanged / newly-solved / newly-unsolved /
changed-status / changed-count / changed-artifacts / changed-simplification /
changed-solutions, most alarming first.

**`methods` is recorded but deliberately NOT compared.** Which of two
equally-good solvers wins moves with almost any change to the tree and has
repeatedly moved without breaking anything, so `changed-method` was the diff's
most frequent verdict and its least informative. A check whose usual answer is
known-benign is a check you learn to ignore. What a leaf change must not do is
change the *answer* — that is what `n_solutions`, the artifact lists and the
closed-loop counts are for. Wall time is not compared either.

`--timeout` (default 1800 s) is a **hang backstop, not a performance target**.
Slow robots vary by 4x run to run; at 900 s a robot's recorded *status* flipped
between `partial (hybrid)` and `timeout`, and a check that fails at random is
worse than a slow one.

## The correctness checkers

Both build a target the arm can certainly reach — `q → T = FK(q)` — solve IK at
`T`, and require `FK(each answer)` to reproduce `T`. Nothing has to be
hand-checked, and a failure is the solver's, never the target's.

| script | tests | stage |
|---|---|---|
| `scripts/check_solution_sets.py` | the **symbolic** solution set, in process (`R.FinalEqnMatrix`) | earlier |
| `scripts/numerical_closed_loop_sol_check.py` | the **generated Python**, imported and called | later |
| `scripts/cpp_closed_loop_check.py` | the **generated C++**, compiled and run | later |
| `scripts/cpp_expr_check.py` | one sympy expression through both printers | earliest |

```bash
python3 -m scripts.check_solution_sets Puma              # one robot, 10 random joint-poses
python3 -m scripts.check_solution_sets Puma Stanford --poses 20 --strict
python3 -m scripts.numerical_closed_loop_sol_check Puma
python3 -m scripts.numerical_closed_loop_sol_check --keep     # don't re-solve
```

The second one is what a test run calls (with `resolve=False`, so nothing is
solved twice). It covers **all three paths from one command**: `detect_path()`
reads which generated files are on disk, so you need a robot name and nothing
else. The hybrid check is
`q → T = FK_true(q) → Phase I → Phase II → FK_true(refined) == T` — **every
check goes through the TRUE arm's FK**, because judging Phase I against the
simplified arm would pass no matter how bad the approximation was.

The one-variable check is `q → T = FK(q) → solve_*(T) → FK(each found) == T`.

The redundant check (`IK_redundant<R>.py`, Planar4R and Planar5R) asks the same
two questions in the form they take on an arm with infinitely many answers.
**Sound:** every optimum reproduces `T`, and so does every branch of the closed
form at random free-joint values (over the whole range, and near each optimum).
**Complete:** the closed form at `q`'s own free-joint values returns `q`; the
optima are other joint-poses. Each optimum must also have `J N = 0` (its null
space keeps the hand still) and be a local maximum: moving its free joints by
±1e-3 does not raise the merit.

**Every path is held to the same two requirements**, and a robot failing either
one FAILS (exit 1):

- **sound** — every returned joint vector reproduces `T`. A partial score
  fails.
- **complete** — `q` itself is among the returned vectors (mod 2π on revolute
  joints, joint type read from the DH table's `vv`). `q` is the one solution
  known to exist: a closed form that excludes it has a wrong expression, a 1-D
  search that misses it stepped over its basin, and a hybrid that misses it had
  no seed in its basin. The note column says `probe recovered` or
  `PROBE NOT FOUND among N`.

**There is no expectation table.** `scripts/expected.py` recorded partial
scores as acceptable floors, and was removed on 2026-10-15 because a table of
accepted partial scores is a table of hidden flaws. With no robots named, the
checker runs all of `ROBOT_LIST`. A robot with generated IK that raises or
returns nothing FAILS; a robot with no generated IK is listed as not solved.
`robot_tests` applies exactly the same rules, and so does the C++ checker.
A change in a robot's branch count still shows up, as `changed-solutions` in
`robot_tests --diff`.

Keep the first one for **diagnosis**: when the generated code is wrong, it tells
you whether the fault is in the closed form or in the code generator.

**It takes a robot name and holds no expectation table.** The closed loop is its
own oracle — `T` came from `FK`, so a version that does not reproduce it is
wrong and no stored count is needed to say so — and running many robots belongs to
`robot_tests`, which calls the *second* script. It solves the robot **once**
and then evaluates the version matrix at several random joint-poses, because the
solve is independent of the end-effector-pose and is the only expensive step.

It fails on two defects:

- **a version that does not reproduce the end-effector-pose.** Every version, not most of
  them — a partial score is a failure here, so MiniDD (1-of-4) and the other
  robots with spurious branches do not pass.
  Why is diagnosed (2026-10-15, DEV_NOTES.md): the extra rows are combinations
  of branches that satisfy the equations each variable was solved from but not
  the rest, and the true solution is always among the rows. The `disambiguate`
  leaf (2026-10-16) removes them where an unused equation decides the branch
  symbolically; Palm13, Sims11, Wachtveitl and Craig417 pass because of it.
  A version that evaluates *complex* is excused — that joint-pose does not exist at that end-effector-pose.
- **two versions that are identical** — the same arm configuration — whether or
  not that configuration is correct (compared mod 2π on revolute joints, since
  `th` and `th + 2π` place the arm the same way). A repeated *right* one
  inflates the solution count; a repeated *wrong* one is two spurious branches
  that are not even distinct from each other.
  There is a known producer: at the tangency case `A²+B² == C²` the two
  `sinANDcos` branches coincide while `nsolutions` stays 2 — see
  `test_scB_tangency_duplicate_solutions`.

It also reports when **which versions fail depends on the end-effector-pose** — a stable
2-of-4 can mean two permanently broken branches or two-spurious-at-a-time with
the guilty pair rotating, and the counts cannot tell those apart. Craig417 was
the second kind, before `disambiguate` fixed it; MiniDD is now.

What it **cannot** see is a solution that is *missing*: every count it has
descends from the same leaves that built the solution set, so there is nothing
to disagree with. `numerical_closed_loop_sol_check`'s probe test is the check
that can.

## Degenerate targets — `--degenerate`

A closed form can be wrong where the arm is fine: at a **degenerate
condition** a denominator vanishes or both atan2 arguments do. Random targets
never land on one, so the checks above never see it. `--degenerate` builds
targets that do, in four families, each as `q0 → T = FK(q0)`:

| family | targets |
|---|---|
| `halfpi` | joints at multiples of π/2 (prismatic ones random), T snapped to exact 0 and ±1 |
| `axis` | the 24 axis-aligned rotations, at reachable positions |
| `down` | tool pointing straight down, random yaw |
| `random` | random joint-poses, the control |

```bash
python3 -m scripts.numerical_closed_loop_sol_check Puma --degenerate
python3 -m scripts.cpp_closed_loop_check Puma --degenerate
```

**The python one** (`scripts/degenerate_targets.py`) measures symbolic mode
(`ikin_<R>`) and then holds the generated `IK_checked<R>.py` to these rules;
any breach fails the robot:

- **slots** — every mode returns exactly B slots;
- **parity** — checked mode's slot b is symbolic mode's row b, NaN only where a
  guard fired;
- **flagged** — every wrong symbolic row carries a warning;
- **unsound** — no repaired slot misses T without a warning, and no alternate
  misses T at all;
- after repair, every regular target's `q0` is recovered and every singular
  target has a valid vector.

A spurious branch away from any degenerate condition stays wrong in repaired
mode, with its "FK check failed" warning; that is the design, not a breach. The
report line also gives the trigger rate (`repair ran at N`; on random targets
it should be 0) and the time per call of each mode.

**The C++ one** runs the same four families through the compiled `solve()`
and requires **checked mode to equal python's** slot for slot (q with NaN in
the same places, `exists`, `undefined`, `degenerate`) and the same soundness
and recovery from repaired mode. The two languages draw different random
numbers, so repaired mode is judged by what it finds, not compared value for
value.

## Unreachable targets — `--closest`

`closest_<R>(T)` (in `IK_checked<R>.py`, every symbolic robot) answers for a target the arm
cannot reach. `--closest` builds three kinds, each from a random reachable `T = FK(q0)`:
`reach` (T itself), `off` (the hand turned 0.3 rad and moved 0.1 L_reach, off the subspace of an
arm with fewer than six joints) and `far` (`off` with the position scaled by 1.5, out of reach).

```bash
python3 -m scripts.numerical_closed_loop_sol_check MiniDD --closest --keep
python3 -m scripts.cpp_closed_loop_check MiniDD --closest
```

**The python one** holds `closest_<R>` to an oracle that shares nothing with the generated
code (the FK from the pickle, `numeric_ik`'s DLS); any breach fails the robot:

- **unsound** — a returned `fk_error` is not the distance its q has;
- **not minimum** — a q with no warning gets nearer when one joint moves 1e-4 (rad, or
  L_reach for a prismatic joint) either way;
- **not nearest** — the nearest q returned loses to the best of 40 independent random starts
  without saying, in its warnings, that it stopped short of a minimum;
- **reachable** — a `reach` target is left at a distance above 1e-6 L_reach.

**The C++ one** requires the compiled `closest()` to equal python's slot for slot: slot b of
both is damped least squares from the same seed through the pinned DLS, so existence, distance
(to 1e-9 L_reach) and joints (to 1e-5: a minimum is flat, so its location is the soft part)
must agree. Beyond the B slots the multistart draws different random numbers in each language,
so only the nearest distance found is compared.

## Beside the poles of a one-variable closed form — `--breaks`

The one-variable search's fourth mechanism (locate, seed, polish) finds a root
beside a pole of the conditional closed form, where random targets land about 6
times in 10,000. `--breaks` builds targets there, generically:
`near_break_targets()` takes a random joint-pose, scans one joint at a time for
a sign change of a denominator watch value of that joint-pose's own branch --
one that moves with the assumed variable, by the generated classification
(`TARGET_WATCHES` in `IK_conditional<R>.py` lists the ones that do not) --
bisects to the zero and moves ε off it, for ε = 1e-2, 1e-3, 1e-6, 1e-9.

It then does the same beside a denominator of **T alone** (ArmRobo's d_6:
`r_23`), a degenerate condition of the target that no grid can locate. There
the search must either find the generating joint-pose or say it may not have:
every returned dict carries the warning `degenerate_target`, and an empty
answer is one dict with `exists` False. Each target is then solved again with
`repair=True`, which must find the generating joint-pose; these rows go down to
ε = 1e-12 and 0, where the plain search finds nothing. Only regular targets are measured in
these rows; where the arm is singular as well (ArmRobo's `r_23` also vanishes
with sin th_3, a break that moves with th_3), the rows above cover it.

```bash
python3 -m scripts.numerical_closed_loop_sol_check C-Arm --breaks --keep
```

A breach fails the robot: a regular target whose generating joint-pose is
missing, an arm-singular target (cond(J) > 1e8 at the generating joint-pose)
with no valid joint-solution-vector, any returned vector that misses T, or,
beside a break of T alone, a missed generating joint-pose without
`degenerate_target` on every dict, or one that `repair=True` does not find. A robot whose closed form has no such
denominator is reported, not failed. The search itself is unit-tested by
`test_ovgI` in `TestSolver029`: a toy root 1e-3 from a pole, which the search
first misses without watch values and then finds with them.

## The C++ checkers — `scripts/cpp_closed_loop_check.py`

The C++ generator is **derived from** the Python generator, and these checks
turn that phrase into something asserted rather than claimed. One script,
several questions:

```bash
python3 -m scripts.cpp_closed_loop_check --keep          # EVERY PATH, one command
python3 -m scripts.cpp_closed_loop_check --all --compile-only   # the compile check
python3 -m scripts.cpp_closed_loop_check --fk  Puma      # FK/Jacobian, elementwise
python3 -m scripts.cpp_closed_loop_check --dls Puma      # ikbt_dls.h vs numeric_ik
python3 -m scripts.cpp_closed_loop_check --onevar C-Arm  # that check on purpose, near-break poses too
python3 -m scripts.cpp_closed_loop_check --hybrid Raven-II  # ... and this one
python3 -m scripts.cpp_closed_loop_check --degenerate Puma  # checked / repaired modes
python3 -m scripts.cpp_closed_loop_check --closest MiniDD   # closest(), slot for slot
python3 -m scripts.cpp_closed_loop_check --redundant Planar4R  # same optima as python
python3 -m scripts.cpp_expr_check                        # the expression printer
```

Like the python checker, it covers **every path from one command**:
`detect_path()` reads the `SOLUTION_PATH` constant the generator writes into
`<Robot>.cpp`, so you need a robot name and nothing else.

**Soundness and fidelity are different questions, and both are asked.**
Soundness is the same closed loop as everywhere else: `q → T = FK(q) → compiled
ikin → FK(each branch) == T`. Fidelity is that the *same* end-effector-pose through the
generated Python gives the *same* rows in the *same* order to 1e-12, with NaN
in the same slots (both languages keep every branch in its slot). Fidelity
is the one that earns its keep — every permutation of a correct answer is still
a correct answer, so a round trip through FK cannot see a wrong column order, a
dropped branch or two versions swapped. Agreement can see all three. Measured
across the robot set, the two languages usually agree **bit for bit**.

On the one-variable path the distinction matters most: completeness is the
question that path exists to answer, and a search that quietly finds six of
eight roots round-trips perfectly. `--onevar` compares the whole root set, at
random poses and at regular poses built beside a break of the closed form
(`near_break_targets()`, below), where the generating joint-pose must be among
the C++ roots as well, and in repaired mode at poses on a condition of T alone
(ArmRobo's `r_23 = 0`). An arm-singular break pose is left out: both languages
return points of a near-continuum there.

`--redundant` (and the default run, for a robot whose `SOLUTION_PATH` is
`"redundant"`) gives the compiled `solve()` and the python `solve_<R>()` the same
six targets, `T = FK(q)` at random joint-poses, the last two with made-up joint
limits (revolute [-2.5, 2.0] rad, prismatic ±L_reach), so both merits are
compared. It requires the same optima in both languages (joint-poses within
1e-6, modulo 2π on revolute joints), the same branch and the same merit to
1e-9 relative for each, every C++ optimum to reproduce `T`, and `J N = 0` for
the C++ null space. With no robot named, `--redundant` runs every robot in
`ROBOT_LIST` whose C++ is on the redundant path.

**Three kinds of compile failure, and they mean different things.** `XXXXX` is
the deliberate compile stop for a parameter the robot has no `pvals` entry for.
`undeclared` is a solution referencing the variable it solves for — an
*upstream* solver defect, the same one Python reports as `UnboundLocalError`,
and a failure like any other; C++ catches it at compile time, which is the
better of the two. Anything else is this generator's fault.

`--fk` compares `fk()` and `jacobian()` elementwise and `cond()` relatively,
against the python `FK_numeric<robot>.py`.

`--dls` is a **pin**, not a check of an answer: `Cpp_src/ikbt_dls.h` is a copy
of `numeric_ik.solve_numeric()` two languages removed, so the refined joint
vector, the metric *and the iteration count* all have to match. The iteration
count is the sharp one — it catches a damping schedule that drifted, which a
converged answer would hide. On an arm with fewer than six joints every other
trial's target is turned off the subspace, where both languages must stop
`stationary` at the same distance, with the joints within 1e-5.

## The hybrid method on known answers — `scripts/hybrid_test.py`

```bash
python3 -m scripts.hybrid_test                        # Puma and KawasakiRS007L
python3 -m scripts.hybrid_test Puma --poses 50 --delta 0.01
python3 -m scripts.hybrid_test --no-cpp               # skip the C++ comparison
```

**Why it exists.** Raven-II is the only robot in `ROBOT_LIST` that needs the
hybrid method, and nobody knows its exact answer independently, so the closed
loop can say whether a refined answer *reaches* the end-effector-pose but not whether it is
*one of the right answers*. This test sends robots that **already solve
symbolically** down the hybrid branch on purpose
(`bt_assembly.build_hybrid_test_bt`), so their own closed form is the oracle.
The derived arm is the real one with every nonzero link length scaled by
`1 + delta` (`hybrid_ik.scaled_arm`, default 5%); scaling keeps every zero a
zero, so every Pieper triple survives and the derived arm still solves.

It runs under a **test alias**, `Puma_HT` (`ik_robots.HYBRID_TEST_SUFFIX`):
Puma's DH table under another name, so the test's report, code and FK pickle
never overwrite the real Puma's. Aliases are not in `ROBOT_LIST`, so no test run
picks them up.

### End-effector-poses, joint-poses and seeds

As defined at the top of this file ([End-effector-pose, joint-pose, seed](#end-effector-pose-joint-pose-seed)).
Here the derived arm is the true one with every link length scaled, each converged
refined joint-pose is compared with the robot's exact closed-form set, and the end-effector-poses
are 20 random ones by default.

### Why some end-effector-poses have no seeds

Phase I asks the **derived** arm to reach the **true** arm's end-effector-pose. If `T` is
outside the derived arm's workspace, every branch of its closed form leaves its
domain (an arccosine argument outside [−1, 1], a negative square root) and
Phase I returns nothing. Scaling every length up does not just enlarge the
workspace — it moves the **inner** boundaries outward too, so end-effector-poses just inside
the true arm's inner boundary fall into the derived arm's hole.

Measured on Puma, 20 end-effector-poses, `delta = 0.05`:  all 4 seedless ones fail the
same limit, the **shoulder offset** `d_3`. Puma's wrist center can never come
closer to the base axis than `d_3 = 0.1245`;  the scaled arm's limit is
`1.05 × d_3 = 0.1307`. At each of the 4 the wrist center sits at about
0.125 from the axis — inside the true arm's workspace, inside the scaled arm's
hole. The elbow's law-of-cosines limit was satisfied at all four;  the other 16
clear both limits and Phase I gave all 8 seeds.

That is a property of the **hybrid method**, not of this test: a derived arm
that is slightly *bigger* loses end-effector-poses near the true arm's inner boundaries, and
one that is slightly *smaller* (`--delta -0.05`) loses them near its outer
reach instead. A smaller `|delta|` narrows the band.

### What fails and what is reported

**Fails** (exit 1):  the hybrid solve does not finish;  a converged refined
joint-pose is **not** one of the exact ones (`unsound`);  or Phase I gave an end-effector-pose
seeds and none of them converged (`stuck`).

**Reported, not asserted:**  how many of the exact joint-poses some refined seed
reached (`exact: found/total`) — damped least squares stays in its seed's
basin, and two seeds can share one;  end-effector-poses with no seeds (`no seeds`), for the
reason above;  and whether `q0` itself was among the refined joint-poses
(`probe`). It also runs `cpp_closed_loop_check --hybrid` on each alias.

Measured 2026-10-09, 20 end-effector-poses, `delta = 0.05`:

| robot | exact joint-poses reached | unsound | no seeds | seeds converged | probe | C++ |
|---|---|---|---|---|---|---|
| Puma | 128 / 160 | 0 | 4 / 20 | 128 / 128 | 16 / 20 | agrees |
| KawasakiRS007L | 160 / 160 | 0 | 0 / 20 | 160 / 160 | 20 / 20 | agrees |

Puma's 32 missing joint-poses are exactly the 8 at each of the 4 seedless end-effector-poses.

## What a finished solve owes — `artifacts_owed()`

`robot_tests.py` holds the rule for which files a finished solve owes, by
path. It is a rule, not a per-robot table:

| path | under the true name | under the derived name |
|---|---|---|
| symbolic, complete | `tex`, `py`, `checked`, `fk`, `cpp_robot` | — |
| one variable, complete | `tex`, `onevar`, `cond`, `fk`, `cpp_robot` | — |
| hybrid, derived arm complete | `tex`, `hybrid`, `fk`, `cpp_robot` | `py`, `fk` |
| redundant, complete | `tex`, `redundant`, `cond`, `fk`, `cpp_robot` | — |
| anything incomplete | nothing | nothing |

`checked` is `IK_checked<robot>.py`, the checked and repaired IK modes; its C++
twin is `solve()` inside `<robot>.cpp`.

**Every path owes its C++ as well as its Python.** `cpp_robot` is the whole C++
deliverable: one `<Robot>.cpp` holding the forward kinematics, the Jacobian and
whichever inverse kinematics was found. A path that writes the Python and not
the C++ cannot pass. On the hybrid path the derived arm has no C++ file of its
own — its functions live inside the true robot's.

Sets are compared **exactly**: an unexpected artifact is a failure, not just a
missing one. The characteristic hybrid defect is an *extra* file — a simplified
arm's equations shipped under the real robot's name. The one-variable path has
its own version of that defect: `py` (`IK_equations<robot>.py`) would claim an
unconditional closed form for equations that hold only at the right value, so
it ships `cond` (`IK_conditional<robot>.py`) and never `py`.

## Other checks

```bash
python3 -m scripts.axis_triple_check      # DH joint-axis geometry vs numeric FK
python3 -m scripts.subspace_report        # n, m, kr for every robot;  exit 1 if a ROBOT_LIST robot is not square
python3 -m tests.test_chair_helper        # one robot, solved end to end
python3 -m ikbtfunctions.ik_robots        # validate every Robot_Models/*.json
```

**Robot models.** Every robot is a file, `Robot_Models/<name>.json`, and `robot_params()` refuses an
invalid one with `RobotModelError` (every problem, each with what to change). In a test run such a robot
comes back as a `crash` row with that message, and the run goes on. The one invalid file today,
`27W_5p3` (its DH uses `l_3` without declaring it, left as it is on purpose), is in no
test-robot-set. The loader's own unit test is `TestSolver034`
(`ik_robots.py`), in `leavestest`: every rule, did-you-mean, padding, and the meter check
(an out-of-range total names the unit that would fit, a `length_note` settles it, and every
shipped file is settled), on fabricated files.

## The cold FK cache — why one test is slower than the rest

`kinematics_pickle()` has two branches: load a usable pickle from `fk_eqns/`,
or compute the forward kinematics and the sum-of-angles scan from scratch. The
suite always finds a warm cache, so **nothing reaches the compute branch
unless a test forces it** — and a bug in the setup code there can survive
every run until `fk_eqns/` is wiped by hand.

`TestSolver030` (in `ikbtbasics/ik_classes.py`) covers it:

```bash
python3 -m ikbtbasics.ik_classes      # just this one, ~12 s
```

* **Brad** is the robot — 3 DOF so a cold FK is ~4 s, and it has a
  sum-of-angles variable (`th_23`) so it actually reaches the scan. Wrist and
  Chair_Helper are cheaper and would not: neither has one.
* It runs against a `TemporaryDirectory`, via `kinematics_pickle(...,
  pickle_dir=)`. **It never touches the repo's `fk_eqns/`** — nothing is moved
  aside, so there is no restore step and nothing is left displaced if the test
  dies half way.
* It also covers both staleness guards: a pickle with no `ndof`, and a changed
  DH table.

It is why `tests.leavestest` takes ~37 s. Wiping `fk_eqns/` to test the cold
path by hand is unnecessary, and costs 6x: the whole suite runs in ~131 s
against an empty cache.

## When a robot looks hung — `--perf`

```bash
python3 ikSolver.py <RobotName> --perf
```

A solve spends most of its wall clock inside `sp.simplify()`, and nothing can
print from inside a blocking sympy call. `--perf` turns on the sympy meter
(`ikbtfunctions/progress.py`), which wraps `sp.simplify` and `sp.trigsimp` and
adds two things to the normal output:

* a per-pass count — `sympy: 4 simplify calls, 0s in them (11% of wall)`;
* **the slow-call heartbeat**: any single call taking longer than 2 s is named
  on its own line as it happens. That line is the only sign of life during a
  long pass, and it is the reason the flag exists — a silent solver pinned at
  100% CPU is indistinguishable from a hung one, and has been reported as
  exactly that.

Off by default, because the extra lines bury the per-pass progress report. It
replaces a function inside sympy while it runs, so nothing turns it on but this
flag, and `disable_sympy_meter()` puts sympy back as it was.

## The long report — `--long`

```bash
python3 ikSolver.py <RobotName> --long        # --longreport is the same flag
```

Not part of a test run (which writes the default report, so its record does not
move). What to look for: the log must contain no `long report: no origin
recorded` / `no source equation recorded` line — each one is a solved variable
whose derivation the report cannot show — and the `.tex` must compile. Unit
coverage: `TestSolver033` (the registry, `ik_classes.py`) and
`TestSolver015.test_ltD_long_report_derivation` (`set_solved()` through to the
LaTeX, on Puma).

## Where the output goes

| path | what | keep? |
|---|---|---|
| `tests/records/full_run.json` | the record `--diff` compares against | **checked in** |
| `tests/records/full_run.txt` | the same, laid out for a person | **checked in** |
| `logs/robot_tests/<robot>.log` | one child's full stdout | generated |
| `LaTex/ik_solution_<robot>.tex` | the report | generated |
| `LaTex_src/IK_preamble.tex` | inlined into every report | **checked in** |
| `CodeGen/Python/IK_equations<robot>.py` | closed-form IK | generated |
| `CodeGen/Python/IK_hybrid_<robot>.py` | hybrid two-phase top level | generated |
| `CodeGen/Python/IK_onevar<robot>.py` | one-variable 1-D search (the entry point) | generated |
| `CodeGen/Python/IK_conditional<robot>.py` | closed form given one assumed value | generated |
| `CodeGen/Python/FK_numeric<robot>.py` | FK (+ Jacobian) callables | generated |
| `CodeGen/Cpp/<robot>CppCode/<robot>.cpp` | **all** C++ for one robot -- FK, Jacobian and whichever IK was found, in `namespace ikbt::<robot>` | generated |
| `CodeGen/Cpp/<robot>CppCode/FK_numeric<robot>.h` | FK alone, only if `fkOnly.py` has run | generated |
| `fk_eqns/<robot>_pickle.p` | FK cache | generated, safe to delete |
| any of the above for `<robot>_HT` | `scripts/hybrid_test.py`'s run of that robot down the hybrid branch | generated |

Artifacts are judged by **freshness, not existence** — `LaTex/` and `CodeGen/`
carry output from earlier sessions for most robots, so "the file is there"
proves nothing. Freshness is timed against the solve's own start.

Deleting `fk_eqns/` costs only time. The cache is self-healing: a pickle that
will not load, or whose DH table no longer matches, is silently recomputed.

## Things that will bite you

- **Run from the repo root.** Nothing else works.
- **`create_solution_set()` must run exactly once.** It appends, so a second
  call doubles the solution table. Either the tree calls it (`codegen=True`)
  or the caller does — never both.
- **A record captured with codegen on cannot be diffed against one captured
  with it off** — `n_solutions` and the artifact lists do not mean the same
  thing. `robot_tests` refuses rather than producing a nonsense diff.
- **`RECORD_VERSION` mismatches are rejected loudly.** Recapture the record
  rather than diffing across versions.
- **A `--robots` run never writes a checked-in record.** `robot_tests --robots A B ...`
  (with or without `--long`) leaves `full_run.json` and `long_run.json` alone and
  says so; pass `-o <scratch>/x.json` to keep its outcome.
- **`Issue4` is in no test-robot-set** — for wall time, not for solving. It
  is still runnable by name.

## Do not pipe a test run

```bash
python3 -m scripts.robot_tests --full            # good
python3 -m scripts.robot_tests --full | tee x.log # BAD: exit status is tee's
```

A test run signals failure through its **exit status**, and a pipeline reports the status of its last
command. Piping to `tee` therefore turns a failing check into a silent success — measured on
2026-09-05, when a test run that correctly exited 1 on `Parkman13` was reported as exit 0. Redirect
instead (`> full.log 2>&1`), or `set -o pipefail` first.
