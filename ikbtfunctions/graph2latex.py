#!/usr/bin/python
#
#     Python wrapper to draw graphs in latex using tikz
#

# Copyright 2017 University of Washington

# Developed by Dianmu Zhang and Blake Hannaford
# BioRobotics Lab, University of Washington

# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the documentation and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
import sympy as sp

#####################################################################
#
#   The solution dependency graph, as a TikZ figure
#
#   The report also prints this graph as a list of edges
#   ('Edge:th_4 depends on: th_23'), which is the exact data but does not show
#   the SHAPE of the solve -- which variable unlocks which.  This draws it.
#

import re


def _tex_label(name):
    r"""'th_23' -> '\theta_{23}', 'd_1' -> 'd_{1}'.

       The same two steps the rest of the report uses on a variable name.  Done
       here rather than imported so this module stays standalone -- it is the
       one place that turns a graph into LaTeX, and it should not need the
       report generator to do it."""

    s = re.sub(r'_(\d+)', r'_{\1}', str(name))
    return s.replace('th_', r'\theta_')


def _levels(names, deps, free=()):
    """{name: row}, where a variable sits one row below everything it needs.

       A variable with no dependencies is a root at row 0.  Every other one
       goes one row below the deepest thing it depends on, so every arrow
       points DOWNWARD and the drawing reads top to bottom in the order the
       solver could have discovered them.

       free    variables given as inputs (the one-variable path's assumed
               variable, a redundant arm's free joints).  They alone make row
               0;  every other variable then starts at row 1.

       The `seen` set guards against a loop in the dependencies.  There
       should never be one -- a variable cannot depend on something solved
       after it -- but a drawing routine is the wrong place to find that out,
       so a loop produces an ugly layout rather than endless recursion."""

    level = {}

    def depth(n, seen):
        if n in level:
            return level[n]
        if n in seen:
            return 0                      # cycle: stop, do not recurse
        seen = seen | {n}
        if n in free:
            level[n] = 0
            return 0
        d = 1 if free else 0
        for p in deps.get(n, ()):
            if p in names:
                d = max(d, depth(p, seen) + 1)
        level[n] = d
        return d

    for n in names:
        depth(n, set())
    return level


def solution_graph_tikz(order, edges, eol='\n', caption=None, label=None,
                        free_users=None):
    r"""A TikZ figure of the solution graph, or '' if there is nothing to draw.

       order    variable names, in SOLVE order
       edges    iterable with .StartNode and .dependsOn (ikbtbasics Edge)

       AN ARROW MEANS "UNLOCKS":  it runs from a variable to one that becomes
       solvable once that variable is known.  That is the reverse of how the
       edge listing words it ('th_4 depends on: th_23'), and both directions
       are in common use -- a dependency diagram points from the dependent
       thing to what it needs, while a schedule network (PERT/CPM) points the
       way the work proceeds.  This figure follows the schedule convention,
       so it reads downward in the order the solver could have worked.

       Rows come from the dependency depth rather than from solve order.

       free_users   {free variable: [variables whose solutions use it]}.  A
                    FREE variable is an input to the closed form:  the
                    one-variable path's assumed variable, or a redundant arm's
                    free joints.  The solver treated it as a parameter, so no
                    edge mentions it.  It is drawn as a square box, alone in
                    the top row, with an arrow to each variable that uses it.
    """

    order = [str(n) for n in order]
    if not order:
        return ''

    deps = {}
    for e in edges or ():
        a, b = str(e.StartNode), str(e.dependsOn)
        if a in order and b in order and a != b:
            deps.setdefault(a, set()).add(b)
    free = [str(f) for f in (free_users or {})]
    for f in free:
        for a in free_users[f]:
            if str(a) in order:
                deps.setdefault(str(a), set()).add(f)
    order = free + [n for n in order if n not in free]

    level = _levels(order, deps, set(free))
    rows = {}
    for n in order:                       # solve order preserved within a row
        rows.setdefault(level[n], []).append(n)

    #  Geometry in cm.  Wide enough that a label never touches its neighbour,
    #  short enough that a seven-variable graph does not need its own page.
    DX, DY = 2.3, 1.7

    out = r'\begin{figure}[htb]' + eol + r'\centering' + eol
    #  SHRINK ONLY IF NEEDED.  A row is as wide as the number of variables
    #  that share a dependency depth, so a wide graph can overrun the page.
    #  This \resizebox scales the picture down to \textwidth when it is too
    #  wide and leaves it alone when it fits, so a small graph is not blown
    #  up to fill the page.
    out += (r'\resizebox{\ifdim\width>\textwidth \textwidth\else\width\fi}{!}{%'
            + eol)
    #  No `font=` key:  \displaystyle is not a font command, and TeX accepts
    #  `font=$\displaystyle$` silently while inserting an empty math group
    #  before every label.  The labels carry their own $...$.
    pos = {}
    out += (r'\begin{tikzpicture}[>=stealth, thick,'
            r' every node/.style={draw, circle, minimum size=9mm,'
            r' inner sep=1pt}]' + eol)

    for r in sorted(rows):
        row = rows[r]
        x0 = -DX * (len(row) - 1) / 2.0   # centre each row on the axis
        for i, n in enumerate(row):
            pos[n] = (x0 + i * DX, -r * DY)
            shape = '[rectangle, minimum size=8mm]' if n in free else ''
            out += (r'  \node%s (%s) at (%.2f,%.2f) {$%s$};'
                    % (shape, _tikz_name(n), pos[n][0], pos[n][1],
                       _tex_label(n)) + eol)

    #  Drawn b -> a:  b unlocks a.  deps[a] holds what a needs, so the arrow
    #  is emitted the other way round from how the dependency is stored.
    #
    #  ROUTING.  Rows are stacked directly under one another, so an edge
    #  spanning more than one row would run through the nodes between.  Those
    #  are sent around the outside with out/in angles, on whichever side
    #  carries fewer nodes in the rows they cross -- bending them all the same
    #  way just moves the pile to the other side.  Adjacent-row edges are
    #  drawn straight.
    xof = {n: pos[n][0] for n in order}
    for a in sorted(deps):
        for b in sorted(deps[a]):
            na, nb = _tikz_name(a), _tikz_name(b)
            lo, hi = sorted((level[a], level[b]))
            span = hi - lo

            if span <= 1:
                out += r'  \draw[->] (%s) -- (%s);' % (nb, na) + eol
                continue

            #  who is in the way, and on which side
            left = right = 0
            for n in order:
                if lo < level[n] < hi:
                    if xof[n] < -0.01:
                        left += 1
                    elif xof[n] > 0.01:
                        right += 1
            #  180 = leave/enter on the left, 0 = on the right
            ang = 180 if left <= right else 0
            loose = 1.0 + 0.45 * (span - 1)
            out += (r'  \draw[->] (%s) to[out=%d, in=%d, looseness=%.2f] (%s);'
                    % (nb, ang, ang, loose, na) + eol)

    out += r'\end{tikzpicture}}' + eol
    if caption:
        out += r'\caption{' + caption + '}' + eol
    if label:
        out += r'\label{' + label + '}' + eol
    out += r'\end{figure}' + eol
    return out


def _tikz_name(n):
    """A TikZ node name:  letters and digits only.

       TikZ parses '(' and ',' inside a coordinate, so a name carrying either
       would silently produce a picture with missing arrows rather than an
       error.  Variable names here are already tame (th_2, d_1), but the report
       must not depend on that staying true."""

    return re.sub(r'[^A-Za-z0-9]', '', str(n))
