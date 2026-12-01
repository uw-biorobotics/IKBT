# IKBT 4.0: where the planning stands, and the road to code

*2026-11-22, branch `KinRedunancy`.*

## How far ahead of the code are we?

**About 2,100 lines of design and theory, and no redundancy code.** Every change to source files
so far is a comment or docstring. The design is detailed enough to implement from: it specifies
modules, BT nodes, phases and tests. It has not yet been checked against a single redundant robot
in the tree.

| document | role | state |
|---|---|---|
| `redundant_arms_feasibility.md` | the theory: null space, guards, merits | done |
| `manip_subspace.md` | m < 6 arms, closest reachable end-effector-pose | done |
| `redundancy_design.md` | the build plan: workflow, BT, modules, phases P0–P5, P1s | done, reviewed |
| `self_motion_coordinates.tex` / `.pdf` | the argument for experts: joint charts, Proposition, free-joint selection, related work | 13 pages, ready for outside review |
| `degeneracy_fix_plan.md` | a v3.0 bug found along the way, and its fix | plan, prototype measured |

**What has been measured, not just designed:**

- m = n for all 32 current robots, computed from the DH tables alone, so 4.0 changes no existing
  robot.
- The free-joint ranking on C-Arm (it picks th_6, not Friedman's d_1).
- The one-variable search misses postures next to a pole of the closed form (13 of 25 targets
  within 1e-3).
- **The v3.0 symbolic IK returns wrong postures at degenerate targets**: tool straight down, joints
  at multiples of π/2, axis-aligned orientations. Perturb-and-polish fixes all 6-joint arms in a
  prototype.

All prototypes are throwaway scripts outside the repo.

**What is still assumed:** the real-part seed for targets off the subspace (§1.1 of the design), the
chart sampling and pieces for kr ≥ 2, 7-joint (n > 6) kinematics support, and the performance of
every piece.

## Road to 4.0

The order is: fix what 3.0 gets wrong, build the parts that need no symbolic work, then the solver.
Every step ends with `robot_baseline --full --diff` clean.

{BH:  Let's first set up some test cases for redundant arms.  Specifically we should have 
a 4-axis arm with parallel axes (m=2, n=4), and a 7-dof arm like the Robotics Research arm of the 1980's 
(or a modern Franka etc with 7DOF.)  These will be specific test cases for the new features. 

Robotics-Research Arm DH Parameters (Kreutz-Delgado et al. "KINEMATIC ANALYSIS OF 7 DOF ANTHROPOMORPHIC ARMS", 1990)

alphN-1,       aN-1,        dN,       \theta_N 
0                0           0      th1
-90             a1           0      th2
 90             a2          d3      th3
-90             a3           0      th4
 90             a4          d5      th5
-90             a5           0      th6
 90             a6           0      th7
 
 
 Also, a 4 link planar robot e.g.:
 
alphN-1,       aN-1,        dN,       \theta_N 
0              l1,          0,         th1
0              l2,          0,         th2
0              l3,          0,         th3
0              l4,          0,         th4
0               0,          0,          0
0               0,          0,          0
 }

1. **v3.0.1, degenerate cases** (`degeneracy_fix_plan.md`, D0–D4). {BH: see BH comments in degeneracy_fix_plan.md. Read and fix these first before continuing here. } Every row `ikin` returns is
   checked by FK, and repaired by perturb-and-polish. It goes on `release-3.0` and merges forward.
   It comes first because it fixes wrong answers users get today, and because 4.0's search reuses
   the same polish.
2. **Foundations, no symbolic work** (P0, P1, P2).
   - The rank gate and its banner, from the DH table alone.
   - The null-space and merit tools.
   - The closest end-effector-pose for m < 6.
   - Test arms: Planar4R and Planar6R.

   P0 is useful on its own: a mistaken DH table gets a plain explanation instead of minutes of
   futile search. {BH: don't understand this point.}
   
  2a.  
    {BH: additional objective below to enrich the output of IK for all modes}
   - Change IK return values in general to be a list of dictionaries.  One dict for each joint-solution-vector.
   
3. **Chart singularities** (P1s). The catalog of degenerate forms, the joint-space classifier, and
   find-then-polish in the one-variable search. This closes the near-pole gap. It shares its code
   with step 1.
4. **The redundant solver** (P3). The given-variable branch with p free joints, chosen by
   admissibility and solvability. `IK_conditional` takes p arguments. The search samples the chart
   and polishes without one. Planar4R is the first end-to-end solve.
5. **Seven joints** (P4). Kinematics with n rows, then a real arm (Panda or Kinova Gen3) solved end
   to end. This is the step that makes it 4.0.
6. **C++** (P5). The generic `ikbt_redundant.h` and the generated sections, checked against python
   as the other three paths are.
7. **Release.** Docs (USER_MANUAL, CPP_API, TESTING, CLAUDE.md), the full baseline, tag v4.0.

**In parallel with steps 2–4:** send `self_motion_coordinates.pdf` to the expert reviewers and
close its "to check" list (OpenRAVE source, Klein 1995, GeoFIK, Ostermeier). Their answers can
still change step 4.

**Housekeeping before any of this:** commit the current docs on `KinRedunancy`, and decide what
happens to the abandoned drilling note and the reference PDFs left untracked in `IKdocs/`.
