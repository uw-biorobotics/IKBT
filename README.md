# IKBT
A python based system for generating closed-form solutions to the manipulator inverse kinematics problem using
behavior trees for action selection. 
Solutions are symbolic where possible, and otherwise symbolic plus numerical, and are output as LaTex, Python, and C++.

# IKBT 3.0.1  Released 4-Dec-2026

**Degenerate cases.** A closed-form IK can fail where the arm itself is fine.
At some end-effector-poses a denominator in the formula is zero, or both
arguments of an atan2 are (tool pointing straight down, joints at multiples of
pi/2), and there the formula returns a wrong joint-solution-vector or none.
Symbolically solved arms now have **three IK modes**, in Python and C++:

* **symbolic**: `ikin_<R>(T)` / `ikin(T)`, the closed form, as before.
* **checked**: `solve_<R>(T)` in the new `IK_checked<R>.py` / `solve(T)`.
  Each branch carries its FK error, the Jacobian condition number, and a flag
  that says whether it is at or near a degenerate condition.
* **repaired**: `solve_<R>(T, repair=True)` / `solve(T, true)`. At a degenerate
  target, wrong or undefined branches are replaced by joint-solution-vectors
  polished numerically on the true arm (a few ms in C++).

The report gains two sections: *Calling the IK*, and *Degenerate conditions*,
which lists every condition under which the robot's formula degenerates and
says whether each is a singularity of the arm or of the formula only.
`python3 -m scripts.numerical_closed_loop_sol_check <R> --degenerate` (and the
same flag on `cpp_closed_loop_check`) tests all three modes at such targets;
every symbolically solved robot in the test set passes.

**Changed return value:** `ikin_<R>(T)` (and C++ `ikin(T)`) now returns
**every** branch, in a fixed order, with a NaN row where a branch does not
exist at T. It used to drop those rows, or return `False` when none existed.
Skip a row with `np.all(np.isfinite(q))` / `q.allFinite()`; code that indexed
the old, shorter list needs updating.

Also new since 3.0: the [User Manual](IKdocs/USER_MANUAL.pdf); the `--long`
report option (each solution shows the equations it came from); a drawing of
the behavior tree (`python3 -m scripts.bt_diagram`); clearer report text and
progress messages.

# New: User Manual (written with Claude help)  18-Nov-26

[User Manual 7-Nov-26](IKdocs/USER_MANUAL.pdf)

# Announcing IKBT 3.0  Released 31-Oct-2026

Developed as "IKBT2" (the release candidate below), released as 3.0 because tags v2.0-v2.3 were used in 2021.

The main new features are two new hybrid (symbolic + numerical) 
solvers which are tried if the symbolic solver cannot find a closed 
form solution:
* The "One-variable" method:  Sometimes if one joint variable is *assumed* to 
   be known, the others have a symbolic form (Friedman et al., 2010, see IKdocs/ folder). In this case the remaining joints are solved symbolically 
   and a 1-D search is performed on the "assumed" variable.
   
* The "Hybrid method": (see notes below)
   In this method, IKBT finds a solvable arm which is as close as possible to the true arm.  Then the solution becomes: 

   1. Get an exact IK solution set for the approximate arm.
   2. User selects one of the solutions as desired (or refines all of them).
   3. Selected solution seeds an accurate numerical solution to the true arm by a damped least squares method using the true arm's FK and Jacobian matrix.

* The top level of the BT automatically tries the three 
solvers in order to minimize the numerical portion of the 
solution. 

* Generated code will include the needed numerical algorithms as well as the symbolic solution.

* Python and C++ code are generated for all three methods, and the C++ is validated against the Python (see the C++ notes below).

* Release IKBT 3.0 has been validated on Puma (symbolic), C-Arm (one-variable) and Raven-II (hybrid):
every returned solution reproduces the target end-effector configuration, and none are missing, in both Python and C++.

* The rigorous "closed loop" test (described in the JAIR paper for Puma validation) is now automated and can be run for any solved robot.

    
#  28-Sept-2026

* **New branch dev_OneVarSolve merged into RelCandidate2** (now released on `main` as v3.0)
  Developed a major new feature for RelCandidate2: 

  One-Variable hybrid solution for faster and more robust numerical solution finding when no
  fully analytic solution can be found.  Based on Friedman et al., 2010 (see IKdocs/ folder).
  If fully symbolic solve fails, this **assumes** that one joint variable is known, which often unlocks the rest of the joint variables'  symbolic solutions.  
  
  First, all variables
  are ranked as candidates for the `known` value based on how many new one-unknown equations they create.  Then **IK becomes a 1D search** of the EE configuration produced by various values of
  the selected joint variable.

  So the top level of the BT is
  
    ```b3.Selector([ symbolic solver, one-variable solver, hybrid numerical solver]).```
  
  The three solvers are tried in order until one succeeds. 
  
  All the AI generated new code or modified code in this Release Candidate was manually
  reviewed in detail by BH.  Many of the AI generated comments and docstrings were 
  verbose, contained too much jargon, and described what "used to be there".   These
  were extensively edited.   
  
  Some code and data structures were deemed unnecessary and refactored out. 
  
  A big payoff of this AI enabled release is much more detailed tests.  This includes
  closed loop numerical testing of all the robots known to be solvable by this software
  (currently 31 robots!).
  

## Sept 2026: Release candidate for IKBT2 on branch RelCandidate2 (now released on `main` as v3.0).
  
* Summer of 2026 marks significant upgrades to IKBT resulting from a collaboration between Blake Hannaford and Claude Code Pro. 
* Key new feature:  IKBT2 introduces a new hybrid symbolic/numerical solver for arms which cannot be solved (by IKBT) symbolically.   In this method, IKBT finds a solvable arm which is as close as possible to the true arm.  Then the solution becomes: 
    1. Get an exact IK solution set for the approximate arm.
    2. User selects one of the solutions as desired.
    3. Selected solution seeds an accurate numerical solution to the true arm by a damped least squares method using the true arm's FK and Jacobian matrix. 
    
* Additionally, there are two new scripts for validation of symbolic solutions: `check_solution_sets.py`,
and `numerical_closed_loop_sol_check.py`.  
Both perform the full *closed-loop* solution validation: 
    1. Solves the IK symbolically (where possible)
    2. Chooses one or more random end-effector configurations
    3. Generates all IK solutions for each EE configuration.
    4. Evaluates the FK for each solution and verifies that each solution produces (matches) the input EE configuration. 
    
 The difference is that `check_solution_sets.py` checks the symbolic solution sets numerically by plugging in joint values and `numerical_closed_loop_sol_check.py` checks the numerical solutions returned by the *generated* python solution code.  These scripts automate the rigorous validation demonstrated for the Puma in our JAIR paper to easily apply it to any robot. 
 
For detailed usage, see `tests/TESTING_HOWTO.md`. 


* Native C++ code generation, for **every** solution path.  Each Python generator function has a
C++ counterpart written from it, so a symbolic, one-variable or hybrid solve now produces working
code in both languages.  Everything a robot needs is in one file,
`CodeGen/Cpp/<Robot>CppCode/<Robot>.cpp`.  The generated C++ is **C++17**, and its types are
[Eigen](https://eigen.tuxfamily.org)'s -- Eigen ships inside `Cpp_src/`, so there is nothing to
install, no build system and no `-I`:

```
> g++ -std=c++17 -O2 -DIKBT_MAIN CodeGen/Cpp/PumaCppCode/Puma.cpp -o ik && ./ik
```

`IKdocs/CPP_API.md` is the reference for calling it from an application.

The two languages are checked against each other rather than assumed to agree --
`scripts/cpp_closed_loop_check.py` runs the same robot at the same pose through both and
requires the same solution branches, in the same order.  Across the robot set they usually
agree bit for bit.  `scripts/cpp_expr_check.py` does the same one expression at a time.

The one-variable path's 1-D search runs about 15x faster in C++ (9 ms per pose on C-Arm,
against 0.14 s), finding the same root set.


* New Solution set visualization: London Tube Map output

The solutions to  a robot arm can be viewed as a London Tube Map!   After solving the robot, go 
into /graphs and run

```
> python3 ../scripts/tube_map.py ROBOTNAME_graph.txt 
```
That will generate a .svg vector graphics file which you can view in a browser or Inkscape. 

## August 2026

* Working with Claude to tighten the test coverage and fix a few bugs.  Now 27/27 tests passing.

## January 2026
* The change in solution set generation (see below) left a large amount of old code idle.   With the help of Claude Code
(my first Claude Code project), we have removed 667 lines of dead code.   All tests are now passing   and
Puma, Chair_Helper fully solved.    Please report any issues!  

## June 2024

* We have done a complete re-write of the solution set generation process with seemingly good results.
  We develop the table of solutions directly instead of relying on a solution graph,
  adding rows as each solved variable creates combinations [Explanation and Example](IKdocs/solExamp.pdf)  
* One of our main learnings earlier in this project was that robot kinematic equation solutions in general are NOT described 
by a tree structure!  Instead they are a more general graph.  Our previous solution
was overly complex due to lingering assumptions from the tree structure idea. 

* Current status is
that FK and IK solutions seem correct, latex output is correct and shows all versions.  A new section in the Latex output
also gives generic "textbook" style solutions without all the solution set permutations.
We have not yet done a full "closed loop" test on these new solution vectors as described in the JAIR paper.

* New solution version system is fully integrated with Latex, Cpp, and Python generation outputs.

* The new approach to solution sets is explained in a document [IKdocs/solExamp.pdf](IKdocs/solExamp.pdf).


## Jan 2024
* New feature: Can generate python code for Forward Kinematics only.  This code can be sub-optimal, and equations can be over complex
when the alpha parameter is not a nice multiple of pi/2 (sin(al) != {0,1}).  This is the case for a few robots like Raven-II.
Now in this case constants with the sine and cosine values of alpha are automatically created and swapped in to the FK equations.
Generated code initializes the new constants.   Try >python3 fkOnly \<RobotName\>.  Output is in the CodeGen directory.

## [Old News](IKdocs/oldNews.md)

# IKBT Overview
## Our contributions to automate closed-form kinematics solving are:
 1. We built an autonomous inverse kinematics solver (IKBT) using a behavior tree to organize solution algorithms. 
 1. We incorporated knowledge frequently used (by human experts) when solving inverse kinematics into a behavior tree. These rule-based solvers applicable to any serial-chain, non-redundant, robot arm.
 1. IKBT generates a dependency {\it graph} of joint variables after solving, generating all possible solutions. 
 1. IKBT provides convenience features such as automatic documentation of the solution in \LaTeX and automatic code generation in Python and C++. 
 1.  Implementation in a modern open-source, cross-platform, programming language (Python) with minimal dependencies outside of the standard Python distribution ({\tt sympy}).
 
# Track Project Forks
 * [ Current list of Forks ](https://techgaun.github.io/active-forks/index.html#uw-biorobotics/IKBT)

# Videos
 * [Introductory Video](https://youtu.be/bLTXuNZPR5k)  (6min)
 * [How to set up IKBT for your own robot arm](https://youtu.be/hXzY5vrvWkU) (6.5min)


# Details    

### Documenation:  
   * [ User Manual: using the generated code and reports ](IKdocs/USER_MANUAL.pdf)
   * [ Theory of Operation ](https://www.jair.org/index.php/jair/article/view/11592)
   * [ Major Classes ](IKdocs/classes.md)
   * [ Solution Set Generation Strategy Doc ](IKdocs/solExamp.pdf) (updated June 2024)

## How to cite: 

Zhang, Dianmu, and Blake Hannaford. "IKBT: solving symbolic inverse kinematics with behavior tree." Journal of Artificial Intelligence Research 65 (2019): 457-486.  [Link](https://www.jair.org/index.php/jair/article/view/11592)

Zhang, Dianmu, and Blake Hannaford. "IKBT: solving closed-form Inverse Kinematics with Behavior Tree." arXiv preprint arXiv:1711.05412 (2017).
[Link](http://arxiv.org/abs/1711.05412)

## Installation Dependencies

You need the following to be installed to run IKBT:

 * Python 3.8.x [(Python Installation)](https://edu.google.com/openonline/course-builder/docs/1.10/set-up-course-builder/check-for-python.html)
 * Sympy python package [(Installation instructions for all OS)](https://github.com/sympy/sympy/wiki/Download-Installation)
 * Latex package (for nice equation output - highly recommended) [(Install Latex)](https://www.latex-project.org/get/)
 
## Tested robots, DH parameters & other technical details to reproduce the results

A list of all DH parameters tested in the paper:
['Puma', 'Chair\_Helper', 'Wrist', 'MiniDD', 'Olson13','Stanford',
'Sims11', 'Srisuan11', 'Axtman13', 'Mackler13', 'Minder13', 'Palm13', 
'Parkman13', 'Frei13', 'Wachtveitl', 'Bartell', 'DZhang', 'Khat6DOF'.]

Many more robots have been added since the paper, including the arms that motivate the hybrid
solver (KinovaLite, Panda, ArmRobo) and several standard industrial arms (UR5, KR16, KawasakiRS007L).
For the current set see the files in `Robot_Models/`, or run

 > python3 -m scripts.robot_tests --list

We suggest you first run the Wrist since it is relatively fast:

 > python ikSolver.py Wrist 

To solve your own problem, add a file `Robot_Models/<YourRobot>.json`: copy an existing
one (Puma.json is a plain example) and edit it.  Then `python3 ikSolver.py YourRobot`.

    {
      "name": "YourRobot",            # must equal the file name
      "notes": ["where it came from"],
      "dh": [["0", "0", "d_1", "th_1"], ...],    # alpha_{i-1}, a_{i-1}, d_i, theta_i
      "vv": [1, 1, 1, 1, 1, 1],       # 1 rotary, 0 prismatic;  one entry per DH row
      "unknowns": ["th_1", ...],      # the joint variables, in chain order
      "params": ["d_1", ...],         # the constant symbols in the DH table
      "pvals": {"d_1": 0.6, ...},     # their numerical values (for verification and code)
      "joint_limits": null
    }

DH cells are strings, because a cell can be an expression ("B + pi/2", see Wrist.json).
Use a symbol in a, d cells and give its value in "pvals", not a number.  A table with
fewer than six rows is padded with fixed rows for you.  If the file has a mistake, IKBT
stops and lists every problem with what to change;  `python3 -m ikbtfunctions.ik_robots`
checks every file at once.

Pre-computed forward kinematics.

Sometimes computation of the forward kinematic equations (and their subsequent 
simplification) can be time consuming.   When debugging an inverse kinematics 
solution (for example modifying the BT), it can slow the cycle if these have to 
be redone each time.   Therefore, the software has a mechanism using Python 
"pickle" files, to cache the forward kinematics computation and not repeat it.
Forward kinematics pickle files are stored in the directory fk_eqns/.  This 
directory will be automatically created if you don't have it.  In some cases you 
may have to delete the pickle file for your robot.  To do that, >rm 
fk_eqns/NAME_pickle.p.  IKBT will generally tell you when you should do this, 
but it is OK to just >rm -rf fk_eqns/ .


