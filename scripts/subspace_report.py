#!/usr/bin/python
#
#   subspace_report.py --  n, m and kr for every robot, from the DH tables
#
#       python3 -m scripts.subspace_report            # every Robot_Models/*.json
#       python3 -m scripts.subspace_report Puma RR7   # just these
#
#   The measurement IKdocs/redundancy_design.md §1.2 rests on, re-run rather
#   than quoted.  Exits 1 if a robot in ROBOT_LIST is one the tree cannot
#   handle -- redundant with more than 6 joints (roadmap S6) -- or if the exact
#   and float64 ranks disagree.  A redundant arm with at most 6 joints is
#   solved on the redundant path (S5).
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import sys
import time

from ikbtfunctions.ik_robots import (ALL_ROBOTS, ROBOT_LIST, REDUNDANT_ROBOTS,
                                     RobotModelError)
from ikbtbasics.subspace import from_model, likely_cause


def main(argv):
    names = argv[1:] or sorted(ALL_ROBOTS)
    bad = []
    print(f'{"robot":<16} {"n":>2} {"m":>2} {"kr":>2}  {"arith":<6} '
          f'{"set":<10} cause')
    for name in names:
        t0 = time.time()
        try:
            s = from_model(name)
        except RobotModelError as e:
            print(f'{name:<16} invalid model file:  {str(e).splitlines()[-1].strip()}')
            continue
        which = ('full' if name in ROBOT_LIST else
                 'redundant' if name in REDUNDANT_ROBOTS else '-')
        arith = 'exact' if s['exact'] else '60-dig'
        cause = likely_cause(s) or ''
        print(f'{name:<16} {s["n"]:>2} {s["m"]:>2} {s["kr"]:>2}  {arith:<6} '
              f'{which:<10} {cause}  ({time.time() - t0:.2f} s)')
        if s['float_m'] != s['m']:
            bad.append(f'{name}: exact rank {s["m"]}, float64 rank '
                       f'{s["float_m"]}')
        if name in ROBOT_LIST and s['kr'] != 0 and s['n'] > 6:
            bad.append(f'{name} is in ROBOT_LIST but is redundant with '
                       f'{s["n"]} joints (more than 6:  roadmap S6)')
    for b in bad:
        print(f'PROBLEM:  {b}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
