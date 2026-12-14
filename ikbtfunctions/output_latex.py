#!/usr/bin/python
#
#     Classes to generate LaTex outputs
#

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
# IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.


import sympy as sp
import shutil as sh
import os as os
import sys as sys
import pickle
import re
import ikbtbasics.pykinsym as pks
import ikbtbasics.kin_cl as kc
from   ikbtbasics.solutionGraphV3 import *
import ikbtbasics.matching as mtch
import ikbtbasics.numeric_ik as nik

import b3 as b3          # behavior trees

from   ikbtfunctions.helperfunctions import *
import ikbtfunctions.graph2latex as gl
#  FILE names keep the robot's real name;  FUNCTION names are py_identifier()'s
#  version of it.  For 'C-Arm' those differ ('IK_onevarC-Arm.py' holds
#  'solve_C_Arm'), so a report that used one spelling for both would name a
#  function that does not exist.
from   ikbtfunctions.output_python import py_identifier
from   ikbtfunctions.subexpressions import SubexprPool
import ikbtfunctions.texwidth as texwidth
from   ikbtfunctions.output_cpp_common import cpp_identifier
#from kin_cl import *


class LatexFile():
    def __init__(self,fname):
        self.filename = fname + '.tex'
        if self.filename.endswith('.tex.tex'):
            self.filename = self.filename[:-4]
        print('Creating Latex file: ',self.filename)
        self.preamble = [] # list of line strings
        self.sections = [] # list of lists of line strings
        self.close =    []  # list of line strings

        #  SOURCE, not output:  these two are read and INLINED here, so a
        #  generated report is self-contained.  They live in LaTex_src/ rather
        #  than beside the reports in LaTex/, which is wiped freely.
        f = open('LaTex_src/IK_preamble.tex','r')
        self.preamble = f.readlines()
        f.close()
        f = open('LaTex_src/IK_close.tex','r')
        self.close = f.readlines()
        f.close()

    #  output the final latex file
    def output(self):
        #  LaTex/ is generated output and NOT in a fresh clone -- unlike
        #  LaTex_src/ above, nothing in it is tracked.  Make it here, the way
        #  the fk_eqns/ cache and graphs/ and logs/ already make themselves.
        d = os.path.dirname(self.filename)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        f = open(self.filename,'w')
        plines(self.preamble,f)
        for s in self.sections:
            print('\n\n',file=f)
            plines(s,f)
        plines(self.close,f)
        f.close()


def plines(sl,f):
    for s in sl:
        print(s,end='\n',file=f)
    #print(sl, end='\n', file=f)


#
#      Generate a complete report in latex
#

#  Per BH:  every report the HYBRID method produces carries this, immediately
#  after the Introduction.  Kept as one constant rather than inlined so that
#  the wording is edited in one place and cannot drift between report kinds --
#  and so that turning it on for the symbolic reports too is a one-line change
#  at the call site, not a copy of the sentence.
AI_STATEMENT = (
    r'\paragraph{Statement of AI contributions} The hybrid solution method '
    r'used here and IKBT2 in general were produced by Blake Hannaford working '
    r'with support of Claude Code.')


#  Symbols kin_cl.forward_kinematics() INVENTS -- 'ca2', 'sa2' -- when a DH
#  twist angle is not a multiple of 90 degrees.
_GEN_ALPHA = re.compile(r'^(c|s)a(\d+)$')


def generated_alpha_defs(Robot):
    r"""The ca_i / sa_i this robot's FK invented, with what each one means.

       Returns [(name, 'cos'|'sin', alpha_expression), ...] in DH row order, or
       [] for the 30 of 32 robots that have none.

       WHY THEY EXIST (BH).  When a twist angle is a constant -- which it always
       is -- so are its sine and cosine.  Replacing sin(alpha)/cos(alpha) with a
       named constant therefore costs NO accuracy, and it buys two things:  the
       equations get shorter, and sympy has one atom to carry instead of a
       trig call to re-derive at every simplification.  That is why
       forward_kinematics() makes the substitution at all, and it only bothers
       when alpha is not a multiple of 90 degrees -- otherwise sin and cos
       already reduce to 0 or +-1 and there is nothing to gain.

       WHY THE REPORT MUST DECLARE THEM.  They are real parameters, in
       Mech.params and Mech.pvals, but they are created deep inside the FK
       computation and nothing has ever declared them to the reader.  Worse,
       sympy's LaTeX printer renders Symbol('sa2') as sa_{2}, which sits in the
       report looking like a member of the a_2 / d_2 family of LINK LENGTHS.
       On Craig417 that is actively misleading:  sa_2 is sin(pi/4) = 0.707,
       while a_2 is not a parameter of that robot at all.  (Spotted by BH in
       ik_solution_Craig417.pdf, 2026-09-03.)

       Only Craig417 (alpha = pi/4) and Raven-II generate any, which is why it
       went unnoticed:  every other robot's twists are 0 or +-90 degrees."""

    mech = getattr(Robot, 'Mech', None)
    if mech is None:
        return []

    out = []
    for prm in (getattr(mech, 'params', None) or []):
        m = _GEN_ALPHA.match(str(prm))
        if not m:
            continue
        try:
            alpha = mech.DH[int(m.group(2)), 0]      # the alpha_{i-1} column
        except Exception:
            continue
        out.append((str(prm), 'cos' if m.group(1) == 'c' else 'sin', alpha))

    #  Row order, cos before sin within a row -- the order a reader scanning
    #  the DH table would meet them.
    out.sort(key=lambda t: (int(_GEN_ALPHA.match(t[0]).group(2)), t[1]))
    return out


def alpha_definition_section(Robot, eol='\n'):
    r"""Declare the ca_i / sa_i.  '' when the robot generated none."""

    defs = generated_alpha_defs(Robot)
    if not defs:
        return ''

    sec = eol + r'\subsection{Twist-angle constants}' + eol
    sec += (r'This robot has a joint twist $\alpha$ that is not a multiple of'
            r' $90^{\circ}$, so $\sin\alpha$ and $\cos\alpha$ do not reduce to'
            r' $0$ or $\pm 1$.  Since a twist angle is a constant, so are its'
            r' sine and cosine, and the forward kinematics carries each as a'
            r' named constant instead:  this shortens the equations and helps'
            r' them simplify, with no loss of accuracy.' + eol + eol)
    sec += (r'\textbf{These are trigonometric functions of a twist ANGLE, not'
            r' link lengths.}  In particular $sa_{i}$ means $\sin\alpha_{i}$'
            r' and is unrelated to the link length $a_{i}$.' + eol)

    sec += r'\begin{center}\begin{tabular}{lll}' + eol
    sec += r'Symbol & Meaning & Value (4 d.p.) \\ \hline' + eol
    pvals = getattr(getattr(Robot, 'Mech', None), 'pvals', None) or {}
    for name, kind, alpha in defs:
        row = int(_GEN_ALPHA.match(name).group(2))
        fn = r'\cos' if kind == 'cos' else r'\sin'

        #  The VALUE THAT IS ACTUALLY USED, read back from pvals rather than
        #  recomputed here -- a table that recomputed could disagree with the
        #  model it claims to describe.  Rounded to 4 decimals for the page
        #  only;  full precision is what the kinematics carries.
        val = None
        for k, v in pvals.items():
            if str(k) == name:
                try:
                    val = '%.4f' % float(v)
                except (TypeError, ValueError):
                    val = r'\mathrm{%s}' % sp.latex(sp.sympify(str(v)))
                break
        if val is None:
            try:
                val = sp.latex(sp.simplify(getattr(sp, kind)(alpha)))
            except Exception:
                val = r'\mathrm{(symbolic)}'

        sec += ('$' + sp.latex(sp.Symbol(name)) + r'$ & $'
                + fn + r'\alpha_{' + str(row) + r'} = '
                + fn + r'\left(' + sp.latex(alpha) + r'\right)$ & $'
                + val + r'$ \\' + eol)
    sec += r'\end{tabular}\end{center}' + eol
    return sec


def eq_id(name):
    """The id a marker carries:  the LHS symbol, which is unique in the report."""
    return str(name)


def emit_equations(eqns, eol, force_align=False):
    r"""A variable's equations, ONE PER SOURCE LINE, each preceded by a marker.

       eqns       list of kc.kequation

       ONE EQUATION PER SOURCE LINE is what makes the line width measurement possible at
       all.  pdflatex reports an overfull box against a SOURCE LINE, and this
       generator used to put every version of a variable on one line separated
       by '\\' -- so eight equations shared one line number and there was no way
       to tell which of them was too wide.  It is also why raw line length was
       such a poor predictor:  the length being measured was the whole block's.

       The marker is a TeX comment, so it costs the reader nothing."""

    if not eqns:
        return ''

    out = ''
    keep = list(eqns)

    #  ONE ENVIRONMENT PER EQUATION, not one align block per variable.  This is
    #  what makes the width measurement attributable:  for an align block
    #  pdflatex reports the overfull box against '\end{align}', not the row
    #  that is too wide, so every equation in the block is blamed on whichever
    #  one sits last.  dmath reports the real line.
    #
    #  The cost is the '&' alignment between a variable's versions -- little,
    #  since each has its own left-hand side, and dmath breaks a long line at
    #  its operators, which align cannot do at all.
    for e in keep:
        out += texwidth.MARKER + eq_id(e.LHS) + eol
        #  c_4 for cos(th_4), as in the forward kinematics (display only)
        e = kc.kequation(e.LHS, kc.notation_squeeze(e.RHS))
        out += r'\begin{dmath} ' + str(e.LaTexOutput(False)) + r' \end{dmath}' + eol
    return out


def definition_block(defs, eol):
    r"""The `K_i = ...` definitions that go IMMEDIATELY ABOVE an equation.

       Each is its own dmath, so a definition that is still wide can break --
       and unlike the equation it was lifted out of, a definition is a plain
       sum or quotient rather than a function argument, so breqn can get at it.

       Printed above rather than below (BH):  the reader meets each name before
       the equation that uses it, and never has to scan forward to find out
       what a symbol means."""

    if not defs:
        return ''

    #  a blank line first, so the sentence starts its own paragraph rather
    #  than running on from 'Solution Method: ...'
    out = (eol + r'Writing, for brevity,' + eol)
    for sym, e in defs:
        out += (r'\begin{dmath} '
                + str(kc.kequation(sym, kc.notation_squeeze(e)).LaTexOutput(False))
                + r' \end{dmath}' + eol)
    return out


###################
#
#   THE LONG REPORT (ikSolver.py --long):  under each generic solution, the
#   equation(s) it was solved from and where each came from -- an element of
#   one of the matrix equations, or a transform of other equations, followed
#   back DERIVATION_DEPTH steps.  The provenance is Robot's equation registry
#   (ik_classes.py, Robot.eqn_id()).
#

DERIVATION_DEPTH = 3

LONG_REPORT_INTRO = r'''Under each variable is the equation it was solved from,
    and where that equation came from.  The matrix equations are
    $\left({}^{0}T_{i}\right)^{-1} T_d \left({}^{j}T_{6}\right)^{-1} = {}^{i}T_{j}$,
    where $T_d$ is the desired end-effector-pose (the matrix of $r_{ij}$ and
    $P_x, P_y, P_z$) and ${}^{i}T_{j} = {}^{i}T_{i+1} \cdots {}^{j-1}T_{j}$ is
    the product of the link transforms from frame $i$ to frame $j$;  each of
    their elements (row, column) is one scalar equation.  Equations are shown
    as the solver saw them, after sum-of-angles substitution.  An equation
    labelled (E3) is the same equation wherever that label appears.'''


def meqn_tex(R, k):
    r'''Matrix equation k, written as the split it is:
       $(0T_i)^{-1} T_d (jT_N)^{-1} = iT_j$, factors equal to I left out;
       N is the number of DH rows (6 for every arm of 6 joints or fewer).'''
    M = getattr(R, 'Mech', None)
    N = getattr(M, 'N', 6)
    splits = getattr(M, 'splits', None) or kc.meqn_splits(N)
    if len(R.mequation_list) != len(splits):
        return f'matrix equation {k + 1}'     # a test's hand-built list
    i, j = splits[k]
    lhs = ((r'\left({}^{0}T_{%d}\right)^{-1} ' % i if i > 0 else '')
           + 'T_d'
           + (r' \left({}^{%d}T_{%d}\right)^{-1}' % (j, N) if j < N else ''))
    return f'${lhs} = {{}}^{{{i}}}T_{{{j}}}$'


def source_equation_tex(R, rec, pool, force_ids, eol):
    '''One registry record:  where the equation came from, then the equation,
       with a marker so the width fitting can shorten it like any other.'''
    parents = ' and '.join(f'({p})' for p in rec.parents)
    if rec.origins:
        k, i, j = rec.origins[0]
        where = f'element ({i + 1}, {j + 1}) of {meqn_tex(R, k)}'
        others = len({o[0] for o in rec.origins}) - 1
        if others:
            where += (f' (and of {others} other matrix equation'
                      + ('s' if others > 1 else '') + ')')
    elif rec.how and (rec.parents or rec.meqn is not None):
        where = 'obtained by ' + rec.how
        if rec.meqn is not None:
            where += ', in ' + meqn_tex(R, rec.meqn)
        if parents:
            where += ', from ' + parents
    elif rec.how:
        where = rec.how
    else:
        where = 'origin not recorded'
        print(f'output_latex: long report: no origin recorded for {rec.eid}:'
              f' {rec.eqn}')

    out = r'\noindent ' + where[0].upper() + where[1:] + ':' + eol
    lhs, rhs = rec.eqn.LHS, rec.eqn.RHS
    src_id = 'src:' + rec.eid
    if src_id in force_ids:              # MEASURED too wide on a previous pass
        lhs, d1 = pool.split(lhs, force=True)
        rhs, d2 = pool.split(rhs, force=True)
        out += definition_block(d1 + d2, eol)
    out += texwidth.MARKER + src_id + eol
    #  breqn's number= puts the label where the equation number goes.
    out += (r'\begin{dmath}[number={' + rec.eid + '}] '
            + kc.kequation(lhs, rhs).LaTexOutput(False)
            + r' \end{dmath}' + eol)
    return out


def derivation_block(R, u, pool, force_ids, eol):
    '''The equations unknown u was solved from, and their ancestors.'''
    def ids(eqns):
        out = [R.eqn_id(e) for e in eqns]
        return list(dict.fromkeys(d for d in out if d))    # once each, in order

    direct = ids(getattr(u, 'derivation', []))
    decided = ids(getattr(u, 'decided_by', []))
    if not direct:
        print(f'output_latex: long report: no source equation recorded for {u.name}')
        return r'\noindent Source equation: not recorded.' + eol + eol

    shown = list(direct) + [d for d in decided if d not in direct]
    frontier = list(shown)
    for _ in range(DERIVATION_DEPTH):     # breadth first:  nearest first
        nxt = []
        for eid in frontier:
            for p in R.eqn_records[eid].parents:
                if p not in shown:
                    shown.append(p)
                    nxt.append(p)
        frontier = nxt

    out = r'\noindent Solved from ' + ' and '.join(f'({d})' for d in direct) + '.'
    if decided:
        out += (r'  Of the branches that gives, the one that holds was picked'
                r' by eliminating the other unknowns (Gr\"obner basis) from '
                + ' and '.join(f'({d})' for d in decided) + '.')
    out += eol + eol
    for eid in shown:
        out += source_equation_tex(R, R.eqn_records[eid], pool, force_ids, eol)
    return out + r'\noindent Solution:' + eol


def version_tex(vname):
    r"""One version name, typeset:  'th_23v12' -> '\theta_{23}v12'.

       THE BRACES MATTER.  A LaTeX subscript takes ONE token, so $th_23v12$
       sets only the 2 as a subscript and drops 3v12 onto the baseline --
       th_23 comes out looking like th_2 followed by a stray 3.  Every
       sum-of-angle variable has a multi-digit subscript, so this was wrong for
       exactly the variables whose identity is hardest to guess from context.

       The rest of the report runs names through the same two steps (see the
       unknowns and solutions sections);  the solution-set tables were built by
       string concatenation and never got either."""

    return theta_expand(re.sub(r'_(\d+)', r'_{\1}', vname))


def pose_columns(Robot):
    """Which solutionSet columns are real JOINTS.

       Returns (keep, joint_names, soa_names):  the column indices to show, the
       unknown names those columns hold, and the sum-of-angle names dropped.

       WHY DROP THEM.  A solution set is a set of POSES, and a pose is a value
       per joint.  th_23 is not a joint -- it is an intermediate the solver
       introduced, and it is fully determined by th_2 and th_3, which are both
       already in the row.  Showing it makes a 6-DOF arm's pose table 7 columns
       wide and invites the reader to count seven joints.

       This is the same rule the code generator already follows:  ikin_*()
       returns JOINT_NAMES and lists the sum-of-angle variables separately as
       AUX_NAMES, precisely because returning them made a 6-DOF arm come back 7
       wide.  The report and the generated code now answer "what is a pose"
       identically, which they did not before.

       Column i of a row belongs to solution_nodes[i]:  create_solution_set()
       adds one column per node, in that order.  The joints come from the DH
       table via numeric_ik.joint_symbols(), NOT from the unknown list, which
       is exactly the list that has been extended with the SOA variables."""

    order = [nd.unknown.name for nd in Robot.solution_nodes]
    jnames = [str(s) for s in nik.joint_symbols(Robot.Mech)]
    keep = [i for i, n in enumerate(order) if n in jnames]
    soa = [n for n in order if n not in jnames]
    return keep, [order[i] for i in keep], soa


def solution_rows(Robot, groups):
    """The solution set as an ORDERED list of rows.

       Robot.solListMatrix is a list and preserves the order create_solution_set()
       built;  solutionSet (which is what `groups` is) is a SET of tuples, so its
       iteration order moves with string hashing and the report stops being
       diffable from one run to the next.  The code generator was fixed to read
       solListMatrix for this reason;  the report was not, until now.

       Falls back to `groups` for a Robot that has no solListMatrix -- the V2
       callers, and any test that passes a solution set directly."""

    rows = getattr(Robot, 'solListMatrix', None)
    if rows:
        return [list(r) for r in rows]
    return [list(g) for g in groups]


def tex_name(n):
    """A robot name safe to typeset:  underscores are subscripts in math mode
       and an error in text mode, and every derived arm has several."""
    return n.replace('test: ', '').replace('_', r'\_')


def hybrid_true_arm_section(hybrid, R_true):
    r"""The part of a hybrid report that describes the arm the user ASKED for.

       hybrid   the blackboard's hybrid_source dict
       R_true   the true Robot, or None if it could not be loaded

       Returns a list of lines, or [] when there is nothing to say.

       WHY THIS SECTION EXISTS.  Everything else in the report is generated
       from Robot.Mech, and on the hybrid path that is the DERIVED arm --
       install_simplified swapped it before the second solver ran.  Without a
       section like this one the report would be a complete, correct,
       confident document about a robot nobody asked about, carrying the real
       robot's name on the title page.  That is the worst thing this method
       could produce, so the true arm is stated FIRST and the substitution is
       stated before any closed form appears.

       Written for the report's typical reader -- a robotics graduate student
       or engineer who wants to USE the result -- so it says what each step
       does for them, not how IKBT is built."""

    if not hybrid:
        return []

    eol = '\n'
    true_name = tex_name(hybrid.get('true_robot') or '?')
    derived = tex_name(hybrid.get('derived_robot') or '?')

    sec = r'\section{Read This First:  a Hybrid Solution}' + eol
    sec += (r'\textbf{IKBT could not find a closed-form inverse kinematics'
            r' solution for ' + true_name + r'.}  This report gives a'
            r' \emph{hybrid} solution instead, built in three steps:' + eol)
    sec += r'\begin{enumerate}' + eol
    sec += (r'\item \textbf{Simplify the arm.}  IKBT makes a small change to '
            + true_name + r"'s Denavit-Hartenberg (DH) parameters, giving a"
            r' nearby arm, ' + derived + r', that \emph{does} have a'
            r' closed-form solution.' + eol)
    sec += (r'\item \textbf{Solve the simplified arm exactly.}  Its closed form'
            r' gives one joint-pose per posture (elbow up or down, wrist'
            r' flipped, \ldots).  The two arms are close, so each of these'
            r' approximates a solution of the real robot in the same posture.'
            + eol)
    sec += (r'\item \textbf{Correct each one numerically.}  An iterative solver'
            r' (damped least squares) starts from the approximation and'
            r' converges to an exact solution, using ' + true_name
            + r"'s own forward kinematics and Jacobian." + eol)
    sec += r'\end{enumerate}' + eol
    sec += (r'Most of this report --- the kinematic parameters, forward'
            r' kinematics and closed-form equations --- describes the'
            r' \emph{simplified} arm ' + derived + r'.  Those equations alone'
            r' do \textbf{not} place ' + true_name + r' at the requested'
            r' end-effector-pose;  the corrected joint-poses of'
            r' Section~\ref{sec:hybridnumeric} do.' + eol)

    ####  what was changed, and what it cost
    sec += r'\subsection{What was changed}' + eol
    edits = hybrid.get('edits') or []
    if edits:
        sec += r'\begin{center}\begin{tabular}{lrr}' + eol
        sec += r'Parameter & Real value & Simplified value \\ \hline' + eol
        for e in edits:
            sec += (r'$' + sp.latex(sp.Symbol(str(e['symbol']))) + r'$ & ' +
                    str(e['from']) + ' & ' + str(e['to']) + r' \\' + eol)
        sec += r'\end{tabular}\end{center}' + eol

    axes = hybrid.get('axes')
    kind = hybrid.get('kind')
    if axes and kind:
        sec += (r'With these changes, joint axes $' +
                ', '.join(str(a) for a in axes) + r'$ ' +
                ('intersect at a common point' if kind == 'intersect'
                 else 'are mutually parallel') +
                r".  By Pieper's condition, an arm with three consecutive"
                r' axes like that always has a closed-form solution.' + eol)
    elif kind == 'scaled':
        sec += (r'\textbf{This is a test of the hybrid method.}  Every nonzero'
                r' link length was scaled by the same factor, which keeps every'
                r' intersection and parallelism of the joint axes.  The real arm'
                r' solves symbolically;  it was sent down the hybrid path on'
                r' purpose, so that the corrected answers can be compared with'
                r' its exact ones.' + eol)

    cost = hybrid.get('cost')
    if cost is not None:
        sec += (r'Of all the changes that would do this, IKBT chose the one'
                r' that moves the end effector least.  Averaged over random'
                r' joint-poses, the simplified arm' + "'" + r's end-effector-pose'
                r' differs from the real arm' + "'" + r's by $'
                + ('%.4g' % float(cost)) + r'$ (position error plus weighted'
                r' orientation error, in the length units of the DH table).'
                + eol)

    ####  the true arm's own parameters, so the reader can compare
    if R_true is not None and getattr(R_true, 'Mech', None) is not None:
        sec += (r'\subsection{Kinematic parameters of ' + true_name
                + r' (the real arm)}' + eol)
        sec += (r'\[ \left [ \alpha_{i-1}, \quad a_{i-1}, \quad d_i,'
                r' \quad \theta_i \right  ] \]' + eol)
        sec += r'\begin{dmath}' + sp.latex(R_true.Mech.DH) + r'\end{dmath}' + eol

        pl = getattr(R_true, 'pieper_latex', None)
        if pl:
            sec += pl + eol

    return sec.splitlines()


def hybrid_numeric_section(hybrid, true_name):
    r"""Step 3 of a hybrid report:  how the closed form is corrected, how to
       choose a posture."""

    if not hybrid:
        return []

    eol = '\n'
    fname = tex_name(true_name)                    # as the FILE is called
    rid = py_identifier(true_name)                 # as the FUNCTION is called

    sec = (r'\section{Correcting to the Real Arm}\label{sec:hybridnumeric}'
           + eol)
    sec += (r'The equations above give joint-poses that are exact for the'
            r' simplified arm and approximate for ' + fname + r'.  Each one is'
            r' corrected by damped least squares (Levenberg-Marquardt),'
            r' repeating the step' + eol)
    sec += r'\begin{dmath}' + eol
    sec += r'\Delta q = J^{T}\left(J J^{T} + \lambda^{2} I\right)^{-1} e' + eol
    sec += r'\end{dmath}' + eol
    sec += (r'where $J$ is ' + fname + r"'s Jacobian at the current"
            r' joint-pose and $e$ is how far the end effector (by ' + fname
            + r"'s forward kinematics) is from the goal $T_d$:" + eol)
    sec += r'\begin{dmath}' + eol
    sec += r'e = \left[ \Delta p ;\; w_{rot}\,\theta\,\hat{a} \right]' + eol
    sec += r'\end{dmath}' + eol
    sec += (r'$\Delta p$ is the position error;  the orientation error'
            r' $R_d R^{T}$ is written as a rotation by angle $\theta$ about'
            r' axis $\hat{a}$, and the weight $w_{rot}$ converts it to length'
            r' units.  The iteration stops when $\|\Delta p\| + w_{rot}\,\theta$'
            r' is negligible.  The damping $\lambda$ keeps each step small near'
            r' a singularity, where $J$ cannot be inverted;  it is raised'
            r' after a step that makes the error worse and lowered after one'
            r' that helps.' + eol)

    sec += r'\subsection{Choosing a posture}' + eol
    sec += (r'Damped least squares converges to the solution nearest its'
            r' starting joint-pose, so choosing where to start \emph{is}'
            r' choosing the posture.  Which posture you want depends on'
            r' things IKBT cannot know --- obstacles, joint limits, where the'
            r' arm is now --- so the generated code leaves that choice to you.'
            r'  {\tt IK\_hybrid\_' + fname + r'.py} has three functions:' + eol)
    sec += r'{\raggedright\begin{itemize}' + eol
    sec += (r'\item ' + _tt(f'ikin_{rid}_approx(T)') + r':  the approximate'
            r' joint-poses from the simplified arm, one per row of its closed'
            r' form, NaN where that posture does not exist at $T$.' + eol)
    sec += (r'\item ' + _tt(f'refine_seed_{rid}(T, q_seed)') + r':  corrects'
            r' one approximation against the real arm and returns the'
            r' corrected joint-pose, its remaining error and the iteration'
            r' count, in one dictionary.  \textbf{This is the normal call:}  pass the'
            r' approximation nearest the arm' + "'" + r's current joint-pose.'
            + eol)
    sec += (r'\item ' + _tt(f'refine_all_{rid}(T)') + r':  corrects every'
            r' approximation, to find out which postures the real arm can'
            r' actually reach at $T$.' + eol)
    sec += r'\end{itemize}\par}' + eol
    sec += (r'A correction can fail to converge (its {\tt warnings} say so).'
            r'  That is not necessarily a fault:  the real arm may be'
            r' unable to reach $T$ in that posture, or at all.'
            r'  Section~\ref{sec:calling} lists what each call returns, and'
            r' Section~\ref{sec:files} all the generated files.' + eol)
    return sec.splitlines()


def known_math(known):
    r"""The assumed variable as MATH, the way every equation in the report
       renders it:  'th_2' -> '\theta_{2}'.

       NOT tex_name(), which escapes an underscore for a robot NAME and would
       set 'th\_2' in italics beside a '\theta_{2}' that means the same thing."""

    return theta_expand(sp.latex(sp.Symbol(str(known))))


def free_variable_users(Robot, onevar=None, redundant=None):
    """{free variable: [variables whose solutions use it]}, in solve order.

       A FREE variable is an input to the closed form, not something it solves
       for:  the one-variable path's assumed variable, or a redundant arm's
       free joints.  The solver treated it as a parameter, so no graph edge
       mentions it;  its users are read off the solutions themselves.  {} on
       the symbolic and hybrid paths."""

    if onevar and onevar.get('known'):
        free = [str(onevar['known'])]
    elif redundant:
        free = [str(f) for f in redundant.get('free') or []]
    else:
        return {}
    out = {}
    for f in free:
        out[f] = [nd.unknown.name for nd in Robot.solution_nodes
                  if any(f in {str(x) for x in sp.sympify(sol).free_symbols}
                         for sol in nd.unknown.solutions)]
    return out


def onevar_assumption_section(onevar):
    r"""The part of a ONE-VARIABLE report that says what was assumed.

       It goes SECOND, immediately after the introduction and before any
       kinematics, for the same reason the hybrid arm section does:  a reader
       who met the closed form first would have no way to know that every
       equation in it carries an assumption.

       Unlike the hybrid report there is no second arm to describe -- the DH
       table, the forward kinematics and the equations are all this robot's."""

    if not onevar:
        return []

    eol = '\n'
    known = known_math(onevar.get('known') or '?')
    robot = tex_name(str(onevar.get('robot') or '?'))

    sec = r'\section{Read This First:  a One-Variable Solution}' + eol
    sec += (r'\textbf{IKBT could not solve ' + robot + r' in closed form.}'
            r'  It could, however, solve every other joint in closed form once'
            r' $' + known + r'$ is treated as \emph{known}.  The solution'
            r' therefore has two parts:' + eol)
    sec += r'\begin{enumerate}' + eol
    sec += (r'\item \textbf{A conditional closed form.}  The equations in this'
            r' report give every other joint from the goal end-effector-pose'
            r' \emph{and} a value of $' + known + r'$:' + eol)
    sec += r'\begin{center}' + eol
    sec += (r'\fbox{\parbox{0.8\textwidth}{\centering Given a value of $'
            + known + r'$, these equations give every other joint exactly.'
            r'\\ They hold only where that value is correct.}}' + eol)
    sec += r'\end{center}' + eol
    sec += (r'\item \textbf{A one-dimensional search}'
            r' (Section~\ref{sec:onevarsearch}) for the values of $' + known
            + r'$ that are correct:  those where the resulting joint-pose,'
            r' put through the forward kinematics, reproduces the goal.  Every'
            r' value found gives an exact solution.' + eol)
    sec += r'\end{enumerate}' + eol

    counts = onevar.get('counts') or {}
    if counts.get('n1') is not None:
        sec += (r'IKBT chose $' + known + r'$ because treating it as known'
                r' generated the most equations with only one unknown.' +eol)

    sec += (r'See Friedman \emph{et al.}, \emph{Freeing the'
            r' serial mechanism designer from inverse kinematic solvability'
            r' constraints}, Applied Bionics and Biomechanics 7(3), 2010,'
            r' 209--216.' + eol)
    return sec.splitlines()


def onevar_search_section(onevar, name):
    r"""The numerical half of a one-variable report:  the 1-D search, and what
       the generated code calls it."""

    if not onevar:
        return []

    eol = '\n'
    fname = tex_name(name)                    # as the FILE is called
    rid = py_identifier(name)                 # as the FUNCTION is called
    known = known_math(onevar.get('known') or '?')

    sec = (r'\section{Finding $' + known + r'$:  the One-Dimensional Search}'
           r'\label{sec:onevarsearch}' + eol)
    sec += (r'For a trial value of $' + known + r'$, the equations of'
            r' Section~\ref{all_versions_gen} give one joint-pose per'
            r' solution branch.  Putting each through the forward kinematics'
            r' and comparing with the goal end-effector-pose $T_d$ gives an'
            r' error that depends on $' + known + r'$ alone:' + eol)
    #  align*, not dmath:  three short equations side by side made breqn
    #  wrap them mid-equation
    sec += r'\begin{align*}' + eol
    sec += r'\epsilon(' + known + r') &= \|\Delta p\| + w_{rot}\,\theta \\' + eol
    sec += r'\Delta p &= p_d - p(q(' + known + r')) \\' + eol
    sec += (r'R_d\, R^{T}(q(' + known + r')) &= \mathrm{Rot}(\hat{a}, \theta)'
            + eol)
    sec += r'\end{align*}' + eol
    sec += (r'where $\Delta p$ is the position error, $\theta$ is the angle'
            r' of the orientation error. $w_{rot}$ converts orientation error to length'
            r' units.  \textbf{Every value of $' + known + r'$ where $\epsilon$'
            r' reaches zero is an exact solution of the real arm.}' + eol)

    sec += (_tt(f'solve_{rid}(T)') + r' in {\tt IK\_onevar' + fname
            + r'.py} runs this search and returns every joint-pose that'
            r' reaches $T$.  Section~\ref{sec:calling} lists what it returns,'
            r' and Section~\ref{sec:files} all the generated files.' + eol)
    return sec.splitlines()


#  Where the generic how-to-use-it lives.  The section below says WHICH files
#  this robot got;  the manual says what to do with any of them.
USER_MANUAL = 'IKdocs/USER_MANUAL.pdf'      # source: LaTex_src/USER_MANUAL.tex


def _path(p):
    #  \nolinkurl (hyperref) breaks at '/' and takes '_' unescaped, so a long
    #  path neither runs off the page nor needs tex_name()
    return r'\nolinkurl{' + p + '}'


def _tt(s):
    return r'{\tt ' + tex_name(s) + '}'


def _file_table(rows):
    #  \noindent and \par make the table a paragraph of its own;  without
    #  them it sits inline, and the next sentence overflows beside it
    eol = '\n'
    sec = r'\par\noindent\begin{tabular}{p{0.47\textwidth}p{0.47\textwidth}}' + eol
    for p, what in rows:
        #  ragged right, since a justified narrow column spaces badly;
        #  \raggedright redefines \\, hence \tabularnewline
        sec += (_path(p) + r' & \raggedright ' + what
                + r' \tabularnewline[3pt]' + eol)
    return sec + r'\end{tabular}\par' + eol


def redundant_section(redundant, name, sub=None):
    r"""The part of a REDUNDANT report that says which joints are free and
       what the generated code does with them.  Second, right after the
       introduction, like the one-variable assumption:  every equation below
       has the free joints in it."""

    if not redundant:
        return []
    eol = '\n'
    free = [str(f) for f in redundant.get('free') or []]
    fm = ', '.join('$' + known_math(f) + '$' for f in free)
    robot = tex_name(name)
    rid = py_identifier(name)
    pl = len(free) > 1
    kr = len(free)
    gname = _tt(f'ikin_{rid}_given(T, {", ".join(free)})')
    #  The title is the arm's name;  the intro has already said n and m, so
    #  this section starts from what redundancy means for the equations.
    sec = r'\section{' + robot + r'}\label{sec:redundant}' + eol
    sec += (r'Every end-effector-pose ' + robot + r' can reach is reached by'
            r' infinitely many joint-poses, so IKBT treats ' + str(kr)
            + r' joint' + ('s' if pl else '') + r' as \emph{free}:  ' + fm
            + r'.  The equations in this report give every other joint in closed'
            r' form from the goal end-effector-pose $T$ \emph{and} the free joint'
            + ('s' if pl else '') + r'.  Any value of ' + fm + r' gives an exact'
            r' joint-solution-vector, wherever its branch exists.' + eol + eol)
    sec += (r'For a fixed $T$, the joint-poses that reach it form '
            + (r'curves' if kr == 1 else f'surfaces of dimension {kr}')
            + r' in joint space, the \emph{self-motion manifold}:  moving along'
            r' it moves the joints but not the end effector.  Choosing a free'
            r' joint does not change this set;  it only picks a coordinate on'
            r' it.  Each branch of the closed form covers one piece of the'
            r' self-motion manifold, and ' + fm + r' say' + ('' if pl else 's')
            + r' where on that piece the arm is.  A different choice of free'
            r' joint would describe the same pieces with a different'
            r' coordinate.' + eol + eol)
    sec += (r'Something must still choose ' + fm + r'.  Given $T$, the generated'
            r' function ' + _tt(f'solve_{rid}(T)') + r' chooses for you:  it'
            r' evaluates the closed form on a grid of values of ' + fm
            + r', keeps the joint-poses that reach $T$, and from each of them'
            r' adjusts ' + fm + r' to maximize a score, the \emph{merit}.  It'
            r' returns one joint-pose for each separate local maximum, best'
            r' first.  Each is an exact joint-solution-vector;  which one to'
            r' use is the caller' + "'" + r's choice'
            r' (Section~\ref{sec:calling}).' + eol + eol)
    sec += (r'The merit is the arm' + "'" + r's manipulability (Yoshikawa' + "'"
            + r's measure, large far from a singularity).  Given joint limits,'
            r' ' + _tt(f'solve_{rid}(T, limits)') + r' multiplies it by a factor'
            r' that is 1 in the middle of each joint' + "'" + r's range and falls'
            r' smoothly to 0 at a limit.  To optimize something else (distance'
            r' from an obstacle, closeness to a preferred joint-pose), replace'
            r' the body of ' + _tt(f'merit_{rid}(q, limits)') + r' in '
            + _tt(f'IK_redundant{name}.py') + r' (C++:  {\tt merit()} in '
            + _tt(f'{name}.cpp') + r') with your own function of $q$;  the'
            r' change is lost if IKBT writes the file again.  Or choose ' + fm
            + r' yourself and call ' + gname + r' (C++:  {\tt ikin\_given()}).'
            + eol + eol)
    if (redundant.get('counts') or {}).get('n1') is not None:
        sec += (r'IKBT chose ' + fm + r' because treating '
                + ('it' if len(free) == 1 else 'them') + r' as given generated the'
                r' most equations with only one unknown.' + eol)
    return sec.splitlines()


####  Calling the IK:  one section for every path

def tex_escape(s):
    '''Text for \\texttt, with LaTeX specials escaped.'''
    for a, b in (('\\', r'\textbackslash{}'), ('_', r'\_'), ('&', r'\&'),
                 ('%', r'\%'), ('#', r'\#'), ('{', r'\{'), ('}', r'\}'),
                 ('^', r'\^{}'), ('~', r'\~{}'), ('$', r'\$'),
                 ('|', r'\textbar{}'), ('<', r'\textless{}'), ('>', r'\textgreater{}')):
        s = s.replace(a, b)
    return s


#  WHAT THE DICTIONARIES HOLD IS DEFINED ONCE, in the USER_MANUAL, whose key
#  and warning-code tables TestSolver036 holds to solution_keys.py.  A report
#  names the calls its robot has and points there.
MANUAL_REF = (r'The IKBT User Manual (\texttt{IKdocs/USER\_MANUAL.pdf}) lists every'
              r' key these dictionaries can hold, with its meaning, in Section'
              r' \emph{Return values};  in C++ each key is a member of the same'
              r' name (of \texttt{ikbt::IKSolution}, or \texttt{ikbt::IKFamily}'
              r' for a redundant arm).  Its Section \emph{Warning codes} lists'
              r' the codes the \texttt{warnings} list can hold.  Both are the'
              r' same for every robot.')


def calling_section(name, B=None, path='symbolic', derived=None):
    '''*Calling the IK* (degeneracy_fix_plan.md §3.2), for
       whichever path solved name.  B is the number of rows of the symbolic
       closed form;  derived is the hybrid path's simplified arm.'''
    ident = tex_escape(py_identifier(name))
    cid = tex_escape(cpp_identifier(name))
    nm = tex_escape(name)
    cpp_file = r'\texttt{CodeGen/Cpp/' + nm + r'CppCode/' + nm + r'.cpp}'
    L = [r'\section{Calling the IK}\label{sec:calling}', '']
    if path == 'onevar':
        L += [r'\texttt{solve\_' + ident + r'(T)} in \texttt{IK\_onevar' + nm
              + r'.py} takes the target end-effector-pose $T$ (a $4\times4$'
              r' transform) and returns a list of dictionaries, one for each'
              r' joint-solution-vector the search found.  The C++ in '
              + cpp_file + r' has \texttt{solve(T)} in \texttt{namespace ikbt::'
              + cid + r'}, returning \texttt{std::vector<ikbt::IKSolution>},'
              r' one member for each key, of the same name.', '',
              '']
    elif path == 'redundant':
        rows = [
            ('source', r'\texttt{"redundant"}'),
            ('m, kr', r'the rank of the Jacobian, and the number of free joints'),
            ('free', r'the names of the free joints'),
            ('ikin_given', r'\texttt{ikin\_' + ident + r'\_given}, the closed form'
             r' above, for a caller who chooses the free joints'),
            ('nullspace', r'\texttt{nullspace\_' + ident + r'(q)}:  how to move'
             r' every joint without moving the end effector'),
            ('merit', r'what was maximized:  \texttt{"manipulability"}, or'
             r' \texttt{"manipulability x joint limits"} when limits are given'),
            ('optima', r'a list of dictionaries, one for each best joint-pose the'
             r' search found, best first;  empty when no joint-pose reaches $T$'),
            ('warnings', r'codes that apply to the answer as a whole'),
        ]
        orows = [
            ('q', r'the joint-pose, every joint in chain order'),
            (r'psi', r'$\psi$, the values of the free joints in \texttt{q}'),
            ('merit', r'its merit (larger is better)'),
            ('cond_Js', r'large where the free joints stop being a good'
             r' coordinate on the self-motion manifold'),
        ]

        def table(rs):
            #  space above and below, so the table does not crowd the text
            out = [r'\par\vspace{3mm}\noindent'
                   r'\begin{tabular}{l|p{0.7\textwidth}}\hline',
                   r'\textbf{key} & \textbf{meaning} \\ \hline']
            #  ragged right, so a long word cannot stretch a line;
            #  \tabularnewline because \raggedright redefines \\
            out += [r'\texttt{' + tex_escape(k) + r'} & \raggedright ' + v
                    + r' \tabularnewline' for k, v in rs]
            return out + [r'\hline\end{tabular}\par\vspace{3mm}', '']

        L += [r'\texttt{solve\_' + ident + r'(T)} in \texttt{IK\_redundant' + nm
              + r'.py} takes the goal end-effector-pose $T$ (a $4\times4$'
              r' transform) and returns one dictionary describing the'
              r' joint-poses that reach it.  \texttt{solve\_' + ident
              + r'(T, limits)} also scores joint limits (a list of (low, high),'
              r' one per joint).  Its keys:', '']
        L += table(rows)
        L += [r'Each dictionary in \texttt{optima} has the keys of every IKBT'
              r' answer (User Manual, Section \emph{Return values}), and also:', '']
        L += table(orows)
        L += [r'The C++ in ' + cpp_file + r' has \texttt{solve(T)} and'
              r' \texttt{solve(T, limits)} in \texttt{namespace ikbt::' + cid
              + r'}, returning an \texttt{ikbt::IKFamily} with a member for each'
              r' key above (\texttt{ikin\_given} and \texttt{nullspace} are'
              r' functions in the namespace instead);  each element of its'
              r' \texttt{optima} is an \texttt{ikbt::IKSolution}.  \texttt{limits}'
              r' is an \texttt{Eigen::MatrixXd} with one (low, high) row per joint.',
              '', '']
    elif path == 'hybrid':
        L += [r'\texttt{refine\_all\_' + ident + r'(T)} in \texttt{IK\_hybrid\_'
              + nm + r'.py} returns a list of dictionaries, entry $b$ refined'
              r' from row $b$ of the closed form of '
              + tex_escape(derived or 'the simplified arm') + r', whatever $T$;  a row'
              r' that does not exist at $T$ comes back with \texttt{exists}'
              r' False.  \texttt{refine\_seed\_' + ident + r'(T, q\_seed)}'
              r' returns one such dictionary, with \texttt{branch} $-1$.'
              r'  The C++ in ' + cpp_file + r' has \texttt{refine\_all(T)} and'
              r' \texttt{refine\_seed(T, q\_seed)} in \texttt{namespace ikbt::'
              + cid + r'}, returning \texttt{ikbt::IKSolution}, one member for'
              r' each key, of the same name.', '',
              '']
    else:
        L += [r'Three IK modes, each a function of the target end-effector-pose $T$'
              r' (a $4\times4$ transform):', '',
              r'\begin{description}',
              r'\item[symbolic] \texttt{ikin\_' + ident + r'(T)} in \texttt{IK\_equations'
              + nm + r'.py}: the closed form above, nothing else.  It returns ' + str(B)
              + r' joint-solution-vectors, one per row of the solution set, in that'
              r' order, whatever $T$.  A row that holds NaN is a branch that does not'
              r' exist at $T$, or a joint its formula leaves undefined there;  reject'
              r' it with \texttt{np.all(np.isfinite(q))}.  At a degenerate condition'
              r' (below) this mode returns what the formula gives, which can be wrong.',
              r'\item[checked] \texttt{solve\_' + ident + r'(T)} in \texttt{IK\_checked'
              + nm + r'.py}: the same ' + str(B) + r' vectors, slot for slot, NaN'
              r' where a formula is undefined, each in a dictionary that says how far'
              r' to trust it.',
              r'\item[repaired] \texttt{solve\_' + ident + r'(T, repair=True)}: as checked,'
              r' but at a degenerate condition a wrong or undefined vector is replaced'
              r' by one polished by damped least squares on this arm, which passes the'
              r' forward kinematics check.',
              r'\end{description}', '',
              r'For a target the arm cannot reach -- off the set of'
              r' end-effector-poses it can reach (an arm with fewer than six'
              r' joints), or out of reach -- \texttt{closest\_' + ident
              + r'(T)} in the same file returns the joint-solution-vectors whose'
              r' forward kinematics come \emph{nearest} $T$:  damped least squares'
              r' from the real part of each branch of the closed form evaluated in'
              r' complex arithmetic (so a branch that does not exist at $T$ still'
              r' gives a start), one local minimum per branch, then any nearer one'
              r' a random start finds.  Its \texttt{fk\_error} is the distance'
              r' that remains, $\sqrt{\|dp\|^2 + (L\,\theta)^2}$ with'
              r' $L = L_{\mathrm{reach}}$, half the arm stretched out, and 0'
              r' where $T$ is reachable;'
              r'  it also fills \texttt{q\_seed} and \texttt{iterations}.'
              r'  The C++ has it as \texttt{closest(T)}.', '',
              r'The C++ in ' + cpp_file
              + r' has the same three modes in \texttt{namespace ikbt::' + cid + r'}:'
              r' \texttt{ikin(T)} returns the same ' + str(B) + r' rows as'
              r' \texttt{std::vector<Eigen::VectorXd>}, NaN rows in place, and'
              r' \texttt{solve(T)} and \texttt{solve(T, true)} return'
              r' \texttt{std::vector<ikbt::IKSolution>}, one member for each key'
              r', of the same name.', '',
              '']
    return L + [MANUAL_REF]


def generated_files_section(orig_name, solved_name, hybrid=None, onevar=None,
                            checked=False, redundant=None):
    r"""The last section of every report:  every file this run of IKBT
       writes for the robot, by name, with one line on what it is for.

       orig_name    the robot the user asked about (the report's name)
       solved_name  the arm actually solved -- differs only on the hybrid path

       PREDICTED, NOT LISTED FROM DISK.  The report is written before any
       code (ik_driver.emit_*_outputs), so the list follows the same rule
       scripts/robot_tests.artifacts_owed() checks after the fact:  the
       path decides the files, not what an earlier run left lying around.
       Change one and change the other.

       How to USE them is not robot-specific and lives in USER_MANUAL."""

    eol = '\n'
    R, D = orig_name, solved_name
    rid, did = py_identifier(R), py_identifier(D)
    py = 'CodeGen/Python/'
    cpp = f'CodeGen/Cpp/{R}CppCode/{R}.cpp'
    path_name = ('hybrid' if hybrid else 'onevar' if onevar else
                 'redundant' if redundant else 'symbolic')

    sec = (r'\section{Files Produced for ' + tex_name(R) + r'}\label{sec:files}'
           + eol)
    sec += (r'This run of IKBT wrote the files below, named relative to the'
            r' IKBT root directory;  the \textbf{entry point} in each language'
            r' is the call to make.  $T$ is the goal 4x4 end-effector-pose, and'
            r' a returned joint-pose lists the joints in chain order.  How to'
            r' call, compile and check the files is explained for every robot'
            r' in the IKBT User Manual, ' + _path(USER_MANUAL) + '.' + eol)

    ####  python
    sec += r'\subsection{Python}' + eol
    sec += (r'Needs Python 3 and {\tt numpy};  nothing else, and nothing from'
            r' IKBT itself.' + eol)
    fk_true = (_tt(f'fk_{rid}(q)') + r' gives $T$;  ' + _tt(f'jacobian_{rid}(q)')
               + r' the Jacobian in the hand frame (the last DH frame), and {\tt jacobian\_base(T, J)}'
               r' rotates it into the base frame.')
    if hybrid:
        rows = [
            (f'{py}IK_hybrid_{R}.py',
             r'\textbf{the entry point:}  ' + _tt(f'ikin_{rid}_approx(T)')
             + ', ' + _tt(f'refine_seed_{rid}(T, q_seed)') + ' and '
             + _tt(f'refine_all_{rid}(T)') + r', explained in'
             r' Section~\ref{sec:hybridnumeric}.'),
            (f'{py}IK_equations{D}.py',
             r'closed form of the \emph{simplified} arm ' + tex_name(D) + ', '
             + _tt(f'ikin_{did}(T)') + r'.  Exact for that arm only;  it is'
             r' not an inverse kinematics of ' + tex_name(R) + '.'),
            (f'{py}FK_numeric{D}.py',
             r'forward kinematics of the simplified arm, ' + _tt(f'fk_{did}(q)')
             + r';  used to drop approximations that do not reach $T$.'),
            (f'{py}FK_numeric{R}.py',
             r'forward kinematics and Jacobian of the real arm --- what the'
             r' correction uses.  ' + fk_true),
        ]
    elif onevar:
        known = str(onevar.get('known') or '?')
        rows = [
            (f'{py}IK_onevar{R}.py',
             r'\textbf{the entry point.}  ' + _tt(f'solve_{rid}(T)')
             + r' returns every joint-pose that reaches $T$, each with its'
             r' error.  Run it as a script for a self-test at a random'
             r' end-effector-pose (it prints the random seed;  pass it back to'
             r' repeat).'),
            (f'{py}IK_conditional{R}.py',
             r'the closed form joint solutions which depend on $'+known_math(known)
             +'$.  ' + r', ' + _tt(f'ikin_{rid}_given(T, {known})')
             + r'.  Exact only at a correct value of $' + known_math(known)
             + r'$;  (used by the search).'),
            (f'{py}FK_numeric{R}.py', fk_true),
        ]
    elif redundant:
        free = [str(f) for f in redundant.get('free') or []]
        rows = [
            (f'{py}IK_redundant{R}.py',
             r'\textbf{the entry point.}  ' + _tt(f'solve_{rid}(T)')
             + r' returns the best joint-poses that reach $T$ (Section~'
             r'\ref{sec:redundant});  ' + _tt(f'nullspace_{rid}(q)')
             + r' says how to move the joints without moving the hand.  Run it'
             r' as a script for a self-test at a random end-effector-pose.'),
            (f'{py}IK_conditional{R}.py',
             r'the closed form, with the free joints as arguments:  '
             + _tt(f'ikin_{rid}_given(T, {", ".join(free)})') + r'.'),
            (f'{py}FK_numeric{R}.py', fk_true),
        ]
    else:
        entry = r'' if checked else r'\textbf{the entry point.}  '
        rows = [
            (f'{py}IK_equations{R}.py',
             entry + r'symbolic mode, the pure closed form:  ' + _tt(f'ikin_{rid}(T)')
             + r' returns one joint-pose per branch, in a fixed order, a row'
             r' of NaN where that branch does not exist at $T$.  Run it as a'
             r' script for a self-test.'),
            (f'{py}FK_numeric{R}.py',
             fk_true + r'  Written only when every parameter of the robot has'
             r' a numeric value.'),
        ]
        if checked:
            rows.insert(1, (f'{py}IK_checked{R}.py',
             r'\textbf{the entry point:}  ' + _tt(f'solve_{rid}(T)')
             + r' (checked mode) gives the same branches, each saying how far'
             r' to trust it;  ' + _tt(f'solve_{rid}(T, repair=True)')
             + r' (repaired mode) also fixes the branches a degenerate'
             r' condition broke.  Section~\ref{sec:calling}.'))
    sec += _file_table(rows)
    if hybrid or onevar or redundant:
        sec += (r'The entry point loads its sibling modules by path, so keep'
                r' these files together in one directory.' + eol)

    ####  C++
    sec += r'\subsection{C++}' + eol
    sec += (r'Needs a C++17 compiler and the Eigen 3.4 library, which is'
            r' bundled in \nolinkurl{Cpp_src/third_party/eigen3/}, so there is'
            r' nothing to install:  {\tt g++ -std=c++17 -O2 file.cpp -lm}.' + eol)
    what_ik = {
        'symbolic': _tt('ikin(T)') + r', the closed form' + (
                     (r', and ' + _tt('solve(T)') + ' / ' + _tt('solve(T, true)')
                      + r', the checked and repaired modes') if checked else ''),
        'onevar':   (_tt('solve(T)') + r', the search, and '
                     + _tt('ikin_given()') + r', the closed form it evaluates'),
        'hybrid':   (_tt('ikin_approx()') + ', ' + _tt('refine_seed()') + ', '
                     + _tt('refine_all()') + r', and the simplified arm' + "'"
                     + r's ' + _tt(f'ikin_{did}()') + ' and '
                     + _tt(f'fk_{did}()')),
        'redundant': (_tt('solve(T)') + r', the best joint-poses, '
                      + _tt('nullspace(q)') + r', and '
                      + _tt('ikin_given()') + r', the closed form with the free'
                      r' joints as arguments'),
    }[path_name]
    sec += _file_table([
        (cpp,
         r'\textbf{the entry point.}  Everything specific to ' + tex_name(R)
         + r', in namespace '
         + _tt(f'ikbt::{rid}') + r':  ' + _tt('fk(q)') + ', '
         + _tt('jacobian(q)') + ', and ' + what_ik + r'.  Its {\tt'
         r' SOLUTION\_PATH} is {\tt "' + path_name + r'"}.  Self-test:'
         r' {\tt g++ -std=c++17 -O2 -DIKBT\_MAIN} on this file.'),
        ('Cpp_src/',
         r'Shared headers and the'
         r' bundled Eigen library.   These are included via a relative'
         r' {\tt \#include} statement.  You may need to adjust the'
         r' {\tt \#include} if you rearrange the files.'),
    ])

    ####  everything else
    sec += r'\subsection{Other files}' + eol
    rows = [(f'LaTex/ik_solution_{R}.tex',
             r'this report.  {\tt cd LaTex; pdflatex ik\_solution\_' + tex_name(R)
             + r'.tex} makes the PDF.'),
            (f'graphs/{D}_graph.txt',
             r'the solution graph, as data:  variables, dependencies and the'
             r' version of each variable in every solution.'),
            (f'fk_eqns/{R}_pickle.p',
             r'cached forward kinematics, written the first time this robot is'
             r' solved.  Safe to delete at any time.')]
    if checked:
        rows.append((f'graphs/{R}_degenerate.txt',
                     r'the degenerate conditions of Section~\ref{sec:degenerate},'
                     r' as plain text.'))
    if hybrid:
        rows.append((f'fk_eqns/{D}_pickle.p',
                     r'the same, for the simplified arm.'))
    sec += _file_table(rows)

    return sec.splitlines()


def units_paragraph(name):
    '''Lengths are meters;  how long the arm is stretched out, and the
       model file's length_note or the loader's unit concern, if either.
       Read from Robot_Models/<name>.json;  a robot with no model file (a
       fabricated test robot) gets the first sentence only.'''
    from ikbtfunctions import ik_robots as ikr
    text = r'All lengths are in meters.'
    try:
        c = ikr.length_check(name)
    except Exception:
        return text
    if c['total'] > 0:
        text += (f'  Stretched out, the arm measures {c["total"]:.4g} m (the sum '
                 r'of $|a_{i-1}|$ and $|d_i|$ over the constant entries).')
    if c['note']:
        text += r'  \textbf{Length note:} ' + latex_escape(c['note'])
    if c['concern']:
        text += r'  \textbf{Units?} ' + latex_escape(c['concern'])
    return text


def latex_escape(t):
    '''Plain text for a LaTeX paragraph:  the characters a note or a file
       name can carry.'''
    for a, b in (('\\', r'\textbackslash{}'), ('_', r'\_'), ('%', r'\%'),
                 ('&', r'\&'), ('#', r'\#'), ('$', r'\$')):
        t = t.replace(a, b)
    return t


def subspace_sentence(fixed_name, sub):
    '''One paragraph:  n, and the generic rank m of the Jacobian.'''
    n, m = sub['n'], sub['m']
    text = (fixed_name + f' has {n} joints, and the generic rank of its '
            f'Jacobian is $m = {m}$ (computed from the DH table at random '
            r'joint-poses):  its end effector moves in ')
    if m == 6:
        text += 'all 6 independent directions of an end-effector-pose.'
    else:
        text += (f'only {m} independent directions, so it reaches a '
                 f'{m}-dimensional subset of end-effector-poses.')
    if sub['kr'] > 0:
        text += (f'  It is kinematically redundant, with $k_r = n - m = '
                 f'{sub["kr"]}$.')
    return text


def output_latex_solution(Robot, variables, groups, hybrid=None, R_true=None,
                          onevar=None, force_ids=None, long_report=False,
                          redundant=None):
    GRAPH = True
    r'''Print out a latex document of the solution equations.

       onevar is set on the ONE-VARIABLE path.  `Robot` is then the TRUE arm
       -- nothing was approximated -- but every equation in the report assumes
       one variable is known, so the report gains a section saying which, and a
       section on the 1-D search that finds it.

       hybrid / R_true are set on the HYBRID path, where `Robot` is the
       DERIVED arm.  The report is then NAMED FOR and TITLED WITH the true
       robot -- that is the robot the user asked about and the one the
       generated code is for -- and it gains two sections saying which arm was
       actually solved and how the answer gets corrected.  Left at None, this
       function behaves exactly as it always did.

       long_report=True (ikSolver.py --long) puts under each generic
       solution the equation(s) it was solved from and where they came from;
       see derivation_block().

       force_ids names the equations a previous pass MEASURED as too wide, by
       their left-hand side:  their pieces are named as K_i whatever the
       dependency rule thinks, which shortens them without changing the shape of
       the equation.  The caller measures, calls back with the names, and
       measures again;  see ik_driver.write_latex_fitted().

       There used to be a second remedy here -- breaking an equation across
       lines as equation+split -- for one still too wide after shortening.  It
       was REMOVED (BH, 2026-09-04) because no robot ever reached it:  K_i
       naming plus dmath's own operator breaking fits every equation in every
       report.  An escalation path that never runs is untested code wearing the
       costume of a safety net, and it carried a real defect of its own -- like
       align, equation+split reports its overfull box against \end{equation}
       rather than the offending row, so the measurement could not have
       attributed it correctly anyway.'''

    force_ids = set(force_ids or ())
    eol = '\n'
    #  ONE pool for the whole report, so every K_i is defined exactly once and
    #  means one thing in the document.  Restarting the numbering per variable
    #  would make K_3 mean something different in each subsection -- the very
    #  ambiguity that ruled out reusing `a_i`.
    pool = SubexprPool(Robot)

    solved_name = Robot.name.replace('test: ','')
    orig_name = (hybrid.get('true_robot') or solved_name) if hybrid else solved_name
    fixed_name = orig_name.replace(r'_', r'\_')
    solved_fixed = solved_name.replace(r'_', r'\_')

    DirName = 'LaTex/'
    fname = DirName + 'ik_solution_'+orig_name+'.tex'
    LF = LatexFile(fname)

    ####################   Intro Section

    introstring = r'''
    \begin{center}
    \section*{Inverse Kinematic Solution for ''' + fixed_name + r'''}
    \today
    \end{center}
    \section{Introduction}
    This report describes ''' + ('a HYBRID inverse kinematic solution for '
    if hybrid else ('a ONE-VARIABLE inverse kinematic solution for '
                    if onevar else
                    'a REDUNDANT-arm inverse kinematic solution for '
                    if redundant else
                    'closed form inverse kinematics solutions for ')) + fixed_name + r'''.   The solution was generated by
    the \href{https://github.com/uw-biorobotics/IKBT}{IK-BT package}
    from the University of Washington Biorobotics Lab.
    The IK-BT package is described in
    \url{https://arxiv.org/abs/1711.05412}.
    IK-BT derives your  equations
    using {\tt Python 3.8} and the {\tt sympy 1.9} module for symbolic mathematics.
    '''

    #  The generic rank, as subspace_rank measured it from the DH table of
    #  the arm the title names (on the hybrid path, the TRUE arm).  getattr:
    #  a report written without the gate (no rank on R) just omits it.
    sub = getattr(Robot, 'subspace', None)
    if sub:
        introstring += eol + subspace_sentence(fixed_name, sub) + eol

    #  Per BH, on every hybrid report, immediately after the Introduction.
    #  HYBRID ONLY, because the sentence says "the hybrid solution method used
    #  here" -- which is not true of a report for an arm that solved in closed
    #  form.  Dropping the `if` puts it on every report, if that is wanted.
    if hybrid:
        introstring += eol + AI_STATEMENT + eol

    LF.sections.append(introstring.splitlines())

    ####################  Which arm is this, really?

    #  HYBRID ONLY, and it goes SECOND on purpose -- immediately after the
    #  introduction and before any kinematics.  Everything below this point is
    #  generated from Robot.Mech, which on this path is the DERIVED arm, so a
    #  reader who met the closed form first would have no way to know it was
    #  not the robot named on the title page.
    LF.sections.append(hybrid_true_arm_section(hybrid, R_true))

    #  ONE-VARIABLE ONLY, and second for the same reason:  every equation below
    #  carries the assumption, so the reader meets it first.
    LF.sections.append(onevar_assumption_section(onevar))
    LF.sections.append(redundant_section(redundant, orig_name, sub))

    ####################   Kinematic params

    paramsection = r'''\section{Kinematic Parameters''' + (
        (r''' of the Simplified Arm ''' + solved_fixed) if hybrid else '') + r'''}
    The kinematic parameters for ''' + (solved_fixed if hybrid else 'this robot') + r''' are
    \[ \left [ \alpha_{i-1}, \quad a_{i-1}, \quad d_i, \quad \theta_i \right  ] \]
    \begin{dmath}''' + sp.latex(Robot.Mech.DH) +  r'\end{dmath}'

    #  Declare the invented twist constants HERE:  with the other kinematic
    #  parameters, and before the first equation that uses them.
    paramsection += alpha_definition_section(Robot, eol)
    paramsection += eol + units_paragraph(orig_name) + eol

    LF.sections.append(paramsection.splitlines())

    ####################  Joint axis geometry (Pieper condition)

    #  Written by the report_gen leaf, which ticks after whichever branch
    #  produced the solution, so the statement appears either way.
    #  getattr:  a Robot restored from an older pickle will not carry the
    #  attribute, and a missing statement must not break the report.
    #  (output_FK_equations() below does not get this -- fkOnly.py never ticks
    #  the BT, so nothing would have written it.)
    #  SKIPPED on the hybrid path:  hybrid_true_arm_section() above already
    #  printed the same snapshot, for the TRUE arm, which is the arm the reader
    #  needs it for.
    pieper_section = None if hybrid else getattr(Robot, 'pieper_latex', None)
    if pieper_section:
        LF.sections.append(pieper_section.splitlines())




    ####################  Forward Kinematics

    fksection = r'''\section{Forward Kinematic Equations}
    The forward kinematic equations for this robot are:'''+eol

    fksection += r'\begin{dmath} '+eol

    LHS = ik_lhs()
    RHS = kc.notation_squeeze(Robot.Mech.T_06)   # see kin_cl.mechanism.T_06

    fksection += sp.latex(LHS) + r' = \\'+eol

    COLUMNS = True
    if COLUMNS:
        for c in range(4):
            #  '\\' after the label puts the column on a line of its own,
            #  so a long column gets the full width
            fksection +=  r'\mathrm{Column \quad'+str(c+1)+r'}\\' +eol+sp.latex(RHS[:,c]) + r'\\'+eol
    else:
        fksection += sp.latex(RHS)
    fksection += r'\end{dmath}'+eol

    fksection += 'Note: column numbers use math notation rather than python indices.'+eol

    LF.sections.append(fksection.splitlines())

    ####################   Unknowns

    unksection = r'\section{Unknown Variables: }'+eol

    # introduce the unknowns and the solution ORDER
    unksection += r'''The unknown variables for this robot are (in solution order): ''' +eol+r'\begin{enumerate}'+eol

    for n in Robot.solution_nodes:
        unk = n.symbol
        # print('\noutput_latex: latex unknown v1:',unk, type(unk))
        tmp = '$' +  sp.latex(unk) + '$'
        tmp = theta_expand(tmp)
        tmp = re.sub(r'_(\d+)',  r'_{\1}', tmp)   # get all digits of subscript into {}
        # print('output_latex: latex unknown v2:',tmp)
        unksection += eol+r'\item {'+tmp+'}'

    unksection += r'\end{enumerate}'+eol

    LF.sections.append(unksection.splitlines())


    ##########################################################################
    ####################   Solutions to IK    ( convert to use Robot.solListMatrix)

    solsection = r'\section{Solutions in Generic Form} '+eol
    solsection += ''' The following equations comprise solutions for each unknown.''' + eol
    if long_report:
        solsection += LONG_REPORT_INTRO + eol

    # sort the nodes into solution order
    #sorted_node_list = sorted(Robot.solution_nodes)

    Robot.make_LHS_versions() # create final equations including all dependencies, versions, solutions!

    ###################
    #
    #  Print the GENERIC solution equations for each unknown
    #
    for node in Robot.solution_nodes:
        if node.solvemethod != '':   # skip variables (typically extra SOA's) that are not used.
            u = node.unknown
            tmp = '$' + sp.latex(node.symbol) + '$'
            tmp = theta_expand(tmp)
            varLHS = re.sub(r'_(\d+)',  r'_{\1}', tmp)   # get all digits of subscript into {} for latex

            #new subsection for this variable and solution(s)
            solsection += '\n' +r'\subsection{'+varLHS+r' } '+eol + 'Solution Method: ' + u.solvemethod + eol

            if long_report:
                solsection += eol + derivation_block(Robot, u, pool, force_ids, eol)

            #  Lift the big pieces out FIRST, then print what is left.  The
            #  definitions have to precede the whole align block, not sit
            #  between its rows, so every solution of this variable is split
            #  before any of it is printed.
            rewritten, defs = [], []
            for i, sol in enumerate(u.solutions):
                #  MEASURED too wide -> name its pieces whatever the dependency
                #  rule thinks.  A single atan2 has no top-level sum to fold at,
                #  so shortening its arguments is the only lever.
                forced = eq_id(sp.var(u.solutionNames[i])) in force_ids
                new, newdefs = pool.split(sol, force=forced)
                rewritten.append(new)
                defs += newdefs

            solsection += definition_block(defs, eol)

            solsection += emit_equations(
                [kc.kequation(sp.var(u.solutionNames[i]), sol)
                 for i, sol in enumerate(rewritten)], eol)

            solsection += eol+eol

    LF.sections.append(solsection.splitlines())

    ###################
    #
    # print the DETAILED equations for each version of each variable
    #  (a detailed equation for each solution version)
    #
    solsection = r'\section{Solutions to Generate all Versions}\label{all_versions_gen} '+eol
    solsection += ''' The following equations are the full set of solutions for each unknown
    incorporating all combinations of dependencies.''' + eol

    for node in Robot.solution_nodes:
        if node.solvemethod != '':   # skip variables (typically extra SOA's) that are not used.
            tmp = '$' + sp.latex(node.symbol) + '$'
            tmp = theta_expand(tmp)
            varLHS = re.sub(r'_(\d+)',  r'_{\1}', tmp)   # get all digits of subscript into {} for latex


            #new subsection for this variable and solution
            solsection += '\n' +r'\subsection{'+varLHS+r' } '+eol + 'Solution Method: ' + node.solvemethod + eol

            colindex = node.unknown.solveorder-1  # select the unknown

            #  ONE equation per DISTINCT version.  A variable solved early has
            #  fewer versions than the matrix has rows and SHARES them between
            #  rows -- Puma's th_1 has 2 versions over 8 rows -- so walking the
            #  rows printed each of its equations four times.  Keep one per
            #  version name, in the order first seen:  list(set(..)) would
            #  also remove the repeats, but it reorders the report, and
            #  differently from run to run.
            eqnlist = []
            seen = set()
            for rowindex in range(Robot.nversions):
                eqn = Robot.FinalEqnMatrix[rowindex][colindex]
                if str(eqn.LHS) in seen:
                    continue
                seen.add(str(eqn.LHS))
                eqnlist.append(eqn)

            #  Same treatment as the generic solutions.  This is the section
            #  that needs it most:  a version equation has every dependency
            #  substituted into it, so it is the longest thing in the report --
            #  and the pool is shared, so a piece already named above is
            #  referenced here rather than defined a second time.
            rewritten, defs = [], []
            for eqn in eqnlist:
                forced = eq_id(eqn.LHS) in force_ids
                new, newdefs = pool.split(eqn.RHS, force=forced)
                rewritten.append(kc.kequation(eqn.LHS, new))
                defs += newdefs

            solsection += definition_block(defs, eol)

            solsection += emit_equations(rewritten, eol, force_align=True)

            solsection += eol+eol

    LF.sections.append(solsection.splitlines())

    ####################  List the edges of the solution graph

    graph = Robot.notation_graph_edges

    #  THE PICTURE FIRST, the listing after it.  The edge list is complete and
    #  nearly unreadable -- the shape of the solve, which variable unlocks
    #  which, is exactly what a list of pairs does not show.  The listing stays
    #  because it is the exact data;  the figure is what a reader looks at.
    edgesection = r'\section{Solution Graph}' + eol
    free_users = free_variable_users(Robot, onevar, redundant)
    free_note = ''
    if free_users:
        fl = list(free_users)
        free_note = (r'  A square box is a \emph{free} variable, an input to the'
                     r' closed form rather than something it solves for: $'
                     + '$, $'.join(known_math(f) for f in fl) + r'$ ('
                     + (r'assumed known, Section~\ref{sec:onevarsearch}'
                        if onevar else
                        r'free joint' + ('s' if len(fl) > 1 else '')
                        + r' of a redundant arm, Section~\ref{sec:redundant}')
                     + r').')
    try:
        edgesection += gl.solution_graph_tikz(
            [nd.unknown.name for nd in Robot.solution_nodes], graph, eol,
            caption=('Solution order graph for ' + fixed_name
                     + r'.  An arrow means \emph{unlocks}:  it points from a'
                     r' variable to one that becomes solvable once it is known.'
                     r'  Rows are dependency depth, so the graph reads top to'
                     r' bottom in solution order and every variable sits below'
                     r' everything it needs.' + free_note),
            label='fig:solgraph', free_users=free_users)
    except Exception as e:
        #  A drawing must never cost the report:  the listing below carries the
        #  same information, so a figure that will not build is a lost nicety.
        print(f'  solution graph figure skipped -- {type(e).__name__}: {e}')

    edgesection += eol + r'''The same graph as an edge list:
\begin{verbatim}
'''

    #  A free variable's edges are not in the graph (see above);  they are
    #  written in the same form as the real ones, starred.
    edge_lines = [str(edge) for edge in graph]
    for f, users in free_users.items():
        edge_lines += [f'Edge:{a} depends on: {f}*  ({a}-->{f}*)'
                       for a in users]

    i = 0
    sameline = '     '
    sepstr = sameline
    print('test: Starting Graph output')
    for line in edge_lines:
        i+=1
        if i%2==0:
            sepstr = eol
        elif i>1:
            sepstr = sameline
        edgesection+= line + sepstr

    edgesection +=  r'\end{verbatim} '+eol
    if free_users:
        edgesection += (r'$^{*}$ a free variable (an input):  {\tt '
                        + ', '.join(tex_name(f) for f in free_users) + '}.'
                        + eol)

    LF.sections.append(edgesection.splitlines())

    ####################  The same graph as DATA:  graphs/<name>_graph.txt
    #
    #  Columns are the solution nodes in solve order, rows are solListMatrix,
    #  and the names in a row are VERSIONS (th_1v5).  Everything here is
    #  already in hand for the report;  writing it out lets a tool draw the
    #  graph without importing IKBT or re-solving the arm -- see
    #  scripts/tube_map.py, which is run by hand and is the only consumer.
    #  A failed export must never cost the report, hence the try.
    try:
        if not os.path.isdir('graphs'):
            os.makedirs('graphs')
        with open(f'graphs/{solved_name}_graph.txt', 'w') as gf:
            gf.write(f'#  IKBT solution graph:  {solved_name}{eol}')
            gf.write(f'#  col <n> <var> nsol= nver= deps= method=<to eol>{eol}')
            gf.write(f'#  free <var>   an input to the closed form, not in the rows{eol}')
            gf.write(f'#  edge <var> <the var it depends on>{eol}')
            gf.write(f'#  row <n> <one version name per column>{eol}')
            gf.write(f'format 1{eol}')
            gf.write(f'robot {solved_name}{eol}')
            if orig_name != solved_name:   # hybrid: Robot is the derived arm
                gf.write(f'true_robot {orig_name}{eol}')
            for f in free_users:
                gf.write(f'free {f}{eol}')
            for i, nd in enumerate(Robot.solution_nodes):
                u = nd.unknown
                #  sorted by solve order: dependencies is a SET, and an
                #  unstable order would make the file undiffable
                dl = sorted(u.dependencies, key=lambda d: d.solveorder)
                dn = [f for f in free_users if u.name in free_users[f]]
                dn += [str(d.symbol) for d in dl]
                deps = ','.join(dn) or '-'
                gf.write(f'col {i+1} {u.name} nsol={u.nsolutions} '
                         f'nver={u.nversions} deps={deps} '
                         f'method={u.solvemethod or "-"}{eol}')
            pairs = {(str(e.StartNode), str(e.dependsOn)) for e in graph}
            pairs |= {(a, f) for f in free_users for a in free_users[f]}
            for a, b in sorted(pairs):
                gf.write(f'edge {a} {b}{eol}')
            for i, row in enumerate(solution_rows(Robot, groups)):
                gf.write(f'row {i+1} {" ".join(str(v) for v in row)}{eol}')
    except Exception as e:
        print(f'  solution graph export skipped -- {type(e).__name__}: {e}')


    ####################  Solution Sets

    #  JOINTS ONLY, and in a stable row order -- see pose_columns() and
    #  solution_rows().  A pose is a vector of values for each joint;  the sum-of-angle
    #  intermediates are named below the table instead of occupying columns in
    #  it, which is the same split the generated code makes between JOINT_NAMES
    #  and AUX_NAMES.
    keep, jcols, soa = pose_columns(Robot)
    rows = solution_rows(Robot, groups)
    #  A free variable is an input, so it has no versions and is not a column
    #  of the solution matrix;  it is the same in every row.  It is shown as
    #  the FIRST column(s), the way it heads the solution graph, starred.
    free = list(free_variable_users(Robot, onevar, redundant))
    fcols = [f + '*' for f in free]

    solsection = r'\section{Solution Set}'+eol
    solsection += (r'The following are the sets of joint solutions (joint-poses)'
                   r' for this manipulator, one row per joint-pose, columns in the order'
                   + eol + '$' + '$, $'.join(version_tex(c) for c in free + jcols)
                   + '$:' + eol)
    solsection += r'\begin{verbatim}' + eol

    for r in rows:
        solsection += str(tuple(fcols + [r[i] for i in keep]))+eol

    solsection += r'\end{verbatim}'+eol
    if free:
        solsection += (r'A starred entry is a free variable:  an input to the'
                       r' closed form, the same in every row.' + eol + eol)

    if soa:
        solsection += (r'Sum-of-angle intermediates ($'
                       + '$, $'.join(version_tex(n) for n in soa)
                       + r'$) are computed on the way to these solutions and'
                       r' are fully determined by the joints above, so they are'
                       r' not columns of a joint-pose.' + eol + eol)

    LF.sections.append(solsection.splitlines())



    ####################  Solution sets Table form
    colstr = '|' + 'l|'*(len(free) + len(keep))
    tablestr = (r'\section{Solution Set (table)} \begin{tabular}{' + colstr
                + r'}\hline' + eol)
    #  A HEADER ROW.  Without one the reader has to infer which joint each
    #  column holds from the version names, and solve order is not chain order,
    #  so that inference is wrong as often as not.
    tablestr += (' & '.join(r'\textbf{$' + version_tex(c) + r'$}'
                            for c in free + jcols) + r'\\\hline' + eol)
    for r in rows:
        cells = ([version_tex(f) + '^{*}' for f in free]
                 + [version_tex(r[i]) for i in keep])
        tablestr += ' & '.join('$' + c + '$' for c in cells) + r'\\\hline' + eol
    tablestr += r'\end{tabular}'+eol

    LF.sections.append(tablestr.splitlines())


    ####################  Solution methods
     # Equations evaluated (for result verification or debugging)
    #metsection = r'\section{Equations Used for Solutions}'

    #for node in Robot.solution_nodes:
        #if node.solvemethod == '':  # skip unused SOA vars.
            #continue
                ##print out the equations evaluated
        ## print  'Equation(s):
        #tmp = '$' + sp.latex(node.symbol) + '$'
        #tmp = tmp.replace(r'th_', r'\theta_')
        #tmp = re.sub(r'_(\d+)',  r'_{\1}', tmp)   # get all digits of subscript into {} for latex
        #metsection += r'\subsection{'+tmp+' }'+eol
        #metsection += r'Solution Method: '+node.solvemethod

        #for eqn in node.eqnlist:
            #metsection += r'\begin{dmath}'+eol
            #metsection += eqn.LaTexOutput()+eol
            #metsection += r'\end{dmath}'+eol

    #LF.sections.append(metsection.splitlines())


    ####################  Calling the IK;  Degenerate conditions
    #  Symbolic path only:  ik_driver.emit_outputs() builds them, the second
    #  from IK_checked<Robot>.py (ikbtfunctions/degenerate_conditions.py).
    for sec in getattr(Robot, 'ik_mode_sections', None) or []:
        LF.sections.append(sec)

    ####################  Jacobian Matrix

    jsection =r'''\newpage
\section{Jacobian Matrix}

'''

    #  ONE COLUMN PER JOINT.  J66 is stored 6x6 for every robot because the DH
    #  table is always padded to 6 rows, and the surplus columns are NOT zero,
    #  so a 5-DOF arm was shown a sixth joint it does not have.  M.ndof is the
    #  same helper the numeric solver slices with (numeric_ik.py:243).
    ndof = Robot.Mech.ndof
    j66result = kc.notation_squeeze(Robot.Mech.J66)[:, :ndof]
    cols = j66result.shape[1]

    jsection += r'\begin{dmath}'+eol
    jsection += '^6J_6  = '+r'\\'+eol

    COLUMNS = True
    if COLUMNS:
        for c in range(cols):
            jsection += r'\mathrm{'+ r' Column \quad'+str(c+1)+ r'}\\'+eol
            jsection += sp.latex(j66result[:,c])+eol
            jsection += r'\\ '+eol
    else:
        jsection += sp.latex(j66result)+eol
    jsection += r'\end{dmath}'+eol

    LF.sections.append(jsection.splitlines())

    ####################  How the approximate answer gets corrected

    #  HYBRID ONLY, and LAST:  it refers to the equations above, and it is the
    #  step that turns them into an answer for the robot on the title page.
    LF.sections.append(hybrid_numeric_section(hybrid, orig_name))
    LF.sections.append(onevar_search_section(onevar, orig_name))

    ####################  Calling the IK, on the two numerical paths
    #  (the symbolic path's comes with its checked mode, above)
    if hybrid:
        LF.sections.append(calling_section(
            orig_name, path='hybrid', derived=hybrid.get('derived_robot')))
    elif onevar:
        LF.sections.append(calling_section(orig_name, path='onevar'))
    elif redundant:
        LF.sections.append(calling_section(orig_name, path='redundant'))

    ####################  Every file this run writes, on every path
    LF.sections.append(generated_files_section(
        orig_name, solved_name, hybrid=hybrid, onevar=onevar,
        checked=bool(getattr(Robot, 'ik_mode_sections', None)),
        redundant=redundant))

    # Write out the file!!
    LF.output()
    #  The caller measures this file and may call back with force_ids -- see
    #  ik_driver.write_latex_fitted().
    return LF.filename

#
#
#################################################################################
#
#
#
#      Generate a partial report: only the FK and Jacobian
#
def link_transforms(Mech):
    '''Return [(i, T)] for each REAL link of the mechanism, where T is the
       modified-DH link transformation  {i-1}_{i}T  built from DH row i-1.

       The DH table always has six rows -- shorter arms pad with [0,0,0,0]
       (see robot_params() in ik_robots.py) -- and a padding row yields the
       identity, which is only noise in the report.  A row is a real joint iff
       it carries a joint variable in d or theta;  that is the same test
       Robot.__init__ uses to find max_index (ik_classes.py).'''

    d, th = 2, 3                     # DH column indices for d_i and theta_i
    #  forward_kinematics() stores the N link transforms in Mech.Ts.  Fall
    #  back to the individual attributes for FK pickles written before that
    #  list existed -- an old fk_eqns/*.p must not crash the report.
    Ts = getattr(Mech, 'Ts', None)
    if Ts is None:
        Ts = [Mech.T_01, Mech.T_12, Mech.T_23, Mech.T_34, Mech.T_45, Mech.T_56]

    out = []
    for i, T in enumerate(Ts):
        if Mech.DH[i, d] == 0 and Mech.DH[i, th] == 0:
            continue                 # padding row, not a joint
        out.append((i, T))
    return out


def link_transform_section(Robot):
    '''LaTeX for the per-link transformation matrices.

       These are the factors whose product is the forward kinematics, so the
       section sits directly after the DH table it is derived from and before
       the assembled FK.'''

    eol = '\n'
    links = link_transforms(Robot.Mech)
    N = getattr(Robot.Mech, 'N', 6)

    s = r'''\section{Link Transformation Matrices}
Each row of the table above generates one link transformation matrix,
$^{i-1}_{i}T$, relating frame $i$ to frame $i-1$ (modified, or Craig,
DH convention).  The product of these matrices, in order, is the forward
kinematics given in the next section:
\[ ^{0}_{%d}T = ''' % N + r' \; '.join(r'{}^{%d}_{%d}T' % (i, i+1)
                                  for i in range(N)) + r''' \]
Throughout, $c_i = \cos \theta_i$ and $s_i = \sin \theta_i$.
'''+eol

    if len(links) < 6:
        s += (r'This mechanism has %d links;  the remaining rows of the '
              r'parameter table are zero padding and are not shown.'
              % len(links)) + eol

    for i, T in links:
        s += r'\begin{dmath}'+eol
        s += r'^{%d}_{%d}T = ' % (i, i+1) + sp.latex(kc.notation_squeeze(T)) + eol
        s += r'\end{dmath}'+eol

    return s


def output_FK_equations(Robot):
    GRAPH = True
    ''' Print out a latex document of the forward kinematics and Jacobian. '''
    eol = '\n'
    orig_name =  Robot.name.replace('test: ','')
    fixed_name = orig_name.replace(r'_', r'\_')

    DirName = 'LaTex/'
    fname = DirName + 'fk_equations_'+orig_name+'.tex'
    LF = LatexFile(fname)

    ####################   Intro Section

    introstring = r'''
    \begin{center}
    \section*{Forward Kinematic Computations for ''' + fixed_name + r'''}
    \today
    \end{center}
    \section{Introduction}
    This report gives the forward kinematics solutions for '''+fixed_name+r'''.
    These equations are automatically generated by the \href{https://github.com/uw-biorobotics/IKBT}{IK-BT package}
    from the University of Washington Biorobotics Lab.
    The IK-BT package is described in
    \url{https://arxiv.org/abs/1711.05412}.
    IK-BT derives your inverse kinematics equations
    using {\tt Python 3.8} and the {\tt sympy 1.9} module for symbolic mathematics.
    '''

    LF.sections.append(introstring.splitlines())

    ####################   Kinematic params

    paramsection = r'''\section{Kinematic Parameters}
    The kinematic parameters for this robot are
    \[ \left [ \alpha_{i-1}, \quad a_{i-1}, \quad d_i, \quad \theta_i \right  ] \]
    \begin{dmath}''' + sp.latex(Robot.Mech.DH) +  r'\end{dmath}'

    LF.sections.append(paramsection.splitlines())

    ####################  Individual link transforms

    LF.sections.append(link_transform_section(Robot).splitlines())

    ####################  Forward Kinematics

    fksection = r'''\section{Forward Kinematic Equations}
    The forward kinematic equations for this robot are:'''+eol

    fksection += r'\begin{dmath} '+eol

    LHS = ik_lhs()
    RHS = kc.notation_squeeze(Robot.Mech.T_06)   # see kin_cl.mechanism.T_06

    fksection += sp.latex(LHS) + r'= \\'+eol

    COLUMNS = True
    if COLUMNS:
        for c in range(4):
            fksection += r'\mathrm{Column \quad'+str(c+1)+r'}\\'+eol+sp.latex(RHS[:,c]) + r'\\'+eol
    else:
        fksection += sp.latex(RHS)
    fksection += r'\end{dmath}'+eol

    fksection += 'Note: column numbers use math notation rather than python indices.'+eol

    LF.sections.append(fksection.splitlines())



    ####################  Jacobian Matrix

    jsection =r'''\newpage
\section{Jacobian Matrix}

'''

    #  ONE COLUMN PER JOINT.  J66 is stored 6x6 for every robot because the DH
    #  table is always padded to 6 rows, and the surplus columns are NOT zero,
    #  so a 5-DOF arm was shown a sixth joint it does not have.  M.ndof is the
    #  same helper the numeric solver slices with (numeric_ik.py:243).
    ndof = Robot.Mech.ndof
    j66result = kc.notation_squeeze(Robot.Mech.J66)[:, :ndof]
    cols = j66result.shape[1]

    jsection += r'\begin{dmath}'+eol
    jsection += r'^6J_6  = \\'+eol

    COLUMNS = True
    if COLUMNS:
        for c in range(cols):
            jsection += r'\mathrm{Column \quad '+str(c+1)+r'}\\'+eol
            jsection += sp.latex(j66result[:,c])+eol
            jsection += r'\\ '+eol
    else:
        jsection += sp.latex(j66result)+eol
    jsection += r'\end{dmath}'+eol

    LF.sections.append(jsection.splitlines())

    # Write out the file!!
    LF.output()

    print('\n\n\n                       End of LaTex Output work \n\n\n')


#####################################################################
#
#   Test code
#
import unittest


class TestSolver015(unittest.TestCase):
    '''Per-link transformation matrices in the FK report (fkOnly.py).'''

    def setUp(self):
        print('\n\n===============  Test link transform output  =====================')
        return

    def runTest(self):
        self.test_ltA_product_is_the_forward_kinematics()
        self.test_ltB_padding_rows_are_skipped()
        self.test_ltC_section_is_wellformed_latex()
        self.test_ltD_long_report_derivation()

    def robot(self, name='Puma'):
        '''Uses the cached FK pickle, so this stays fast.'''
        from ikbtfunctions.ik_driver import load_robot
        import io, contextlib
        with contextlib.redirect_stdout(io.StringIO()):
            M, R, unknowns = load_robot(name)
        return M, R

    def test_ltD_long_report_derivation(self):
        '''--long:  set_solved() keeps the equation a solver used, and the
           report traces it to its element of a real matrix equation -- the
           solver's rebuilt, re-split copy included.'''
        fs = ' long report derivation FAIL'
        from ikbtfunctions.ik_driver import load_robot
        from ikbtfunctions.subexpressions import SubexprPool
        import io, contextlib
        with contextlib.redirect_stdout(io.StringIO()):
            M, R, unknowns = load_robot('Puma')
            L1 = R.scan_for_equations(unknowns)[0]
            th_1 = sp.Symbol('th_1')
            u = next(x for x in unknowns if x.symbol == th_1)
            e = next(x for x in L1 if (x.LHS - x.RHS).has(th_1))
            u.eqntosolve = kc.kequation(0, e.RHS - e.LHS)    # as updateL makes it
            u.solutions = [sp.Symbol('Px')]                  # a stand-in
            u.set_solved(R, unknowns)
            tex = derivation_block(R, u, SubexprPool(R), set(), '\n')
        self.assertEqual(len(u.derivation), 1, fs + ' (not kept)')
        self.assertIn('Solved from (E1).', tex, fs)
        self.assertIn(r'Element (', tex, fs + ' (no element named)')
        self.assertIn('T_d', tex, fs + ' (matrix equation not written out)')
        self.assertIn('%%IKBT-EQ src:E1', tex, fs + ' (width marker)')
        self.assertIn('[number={E1}]', tex, fs + ' (label)')
        rec = R.eqn_record(u.derivation[0])
        k, i, j = rec.origins[0]
        Meq = R.mequation_list[k]
        self.assertEqual((rec.eqn.LHS, rec.eqn.RHS), (Meq.Td[i, j], Meq.Ts[i, j]),
                         fs + ' (not shown as the matrix equation states it)')

    def test_ltA_product_is_the_forward_kinematics(self):
        '''The whole point of the section:  these are the factors of the FK.
           If the report prints matrices whose product is not T_06, it is
           telling the reader something false.'''
        fs = ' link transform FAIL'
        for name in ('Puma', 'Wrist'):
            M, R = self.robot(name)
            prod = sp.eye(4)
            for i, T in link_transforms(M):
                prod = prod * T
            diff = sp.simplify(sp.trigsimp(prod - M.T_06))
            self.assertTrue(all(e == 0 for e in diff),
                            fs + ' (%s: product of link transforms != T_06)' % name)

    def test_ltB_padding_rows_are_skipped(self):
        '''The DH table always has six rows;  shorter arms pad with [0,0,0,0],
           which yields an identity transform -- noise in the report.'''
        fs = ' link transform padding FAIL'
        M, R = self.robot('Wrist')
        links = link_transforms(M)
        self.assertLess(len(links), 6, fs + ' (Wrist should have padding rows)')
        for i, T in links:
            self.assertFalse(M.DH[i, 2] == 0 and M.DH[i, 3] == 0,
                             fs + ' (emitted padding row %d)' % i)
        #  and a full 6-DOF arm must lose nothing
        M6, R6 = self.robot('Puma')
        self.assertEqual(len(link_transforms(M6)), 6,
                         fs + ' (dropped a real link from a 6-DOF arm)')

    def test_ltC_section_is_wellformed_latex(self):
        '''Balanced dmath environments and one matrix per real link.'''
        fs = ' link transform latex FAIL'
        M, R = self.robot('Puma')
        R.Mech = M
        s = link_transform_section(R)
        n = len(link_transforms(M))
        self.assertEqual(s.count(r'\begin{dmath}'), n, fs + ' (wrong matrix count)')
        self.assertEqual(s.count(r'\begin{dmath}'), s.count(r'\end{dmath}'),
                         fs + ' (unbalanced dmath)')
        self.assertIn(r'\section{Link Transformation Matrices}', s, fs)
        for i in range(n):
            self.assertIn(r'^{%d}_{%d}T' % (i, i+1), s,
                          fs + ' (missing label for link %d)' % i)


def run_test():
    suite = unittest.TestLoader().loadTestsFromTestCase(TestSolver015)
    unittest.TextTestRunner(verbosity=2).run(suite)


if __name__ == "__main__":
    run_test()
