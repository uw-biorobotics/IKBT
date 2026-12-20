#!/bin/bash
#
#   run_one.sh R [R ...] --  test generated robots one at a time, in two stages,
#   each with its own time limit, so a stall shows which stage it is in.
#
#     1. solve + code generation  (robot_tests --codegen, its own timeout,
#        SOLVE_T seconds, default 1800)
#     2. closed-loop check of the code just written (--keep:  no re-solve),
#        killed after CL_T seconds (default 600) with SIGABRT;  faulthandler
#        then prints where every thread was, in logs/test100/<R>_cl.log.
#
#   Run from the repo root:   Test100Robots/run_one.sh T4_001 T5_011
#   One summary line per robot goes to logs/test100/summary.txt as well.

cd "$(dirname "$0")/.." || exit 1
D=logs/test100
mkdir -p "$D" Test100Robots/records/one
for R in "$@"; do
    t0=$(date +%s)
    python3 -m scripts.robot_tests --robots "$R" --codegen --timeout "${SOLVE_T:-1800}" \
        -o "Test100Robots/records/one/$R.json" > "$D/${R}_solve.log" 2>&1
    t1=$(date +%s)
    solve=$(grep -E "^\[ ?1/ ?1\]" "$D/${R}_solve.log" | sed 's/^\[ *1\/ *1\] *//' | tr -s ' ')
    timeout -s ABRT "${CL_T:-600}" python3 -X faulthandler \
        -m scripts.numerical_closed_loop_sol_check "$R" --keep > "$D/${R}_cl.log" 2>&1
    rc=$?
    t2=$(date +%s)
    if [ $rc -eq 134 ] || [ $rc -eq 124 ]; then
        where=$(grep -m1 -A1 "most recent call first" "$D/${R}_cl.log" | tail -1 | sed 's/^ *//')
        cl="STALLED after ${CL_T:-600}s at: $where"
    else
        cl=$(grep -E "^  $R " "$D/${R}_cl.log" | tail -1 | tr -s ' ')
        [ -z "$cl" ] && cl="(no result line; exit $rc)"
    fi
    line="$(date +%H:%M) solve $((t1-t0))s: $solve | closed loop $((t2-t1))s: $cl"
    echo "$line"
    echo "$line" >> "$D/summary.txt"
done
