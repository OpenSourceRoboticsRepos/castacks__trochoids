#!/bin/bash
# Full run: authors' tests x5, benchmark, 10,000-sample timing, independent solver, 3 x 30 min of optimality checks.
OUT="${OUT:-/out}"
SECONDS_OPT="${SECONDS_OPT:-1800}"
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
date; uptime
for i in 1 2 3 4 5; do /ws/devel/lib/trochoids/trochoids-test > "$OUT/unit_tests_$i.txt" 2>&1; echo "unit tests run $i: exit $?"; tail -n 3 "$OUT/unit_tests_$i.txt"; done
timeout 120 roslaunch trochoids unit_test.launch > "$OUT/roslaunch.txt" 2>&1; echo "roslaunch exit $?"
uptime; /ws/devel/lib/trochoids/trochoids-benchmark > "$OUT/benchmark.txt" 2>&1; cat "$OUT/benchmark.txt"
for p in 1 2 3 4; do uptime; mc_driver timing $p 10000 2024 "$OUT/timing_P$p.csv"; done
mc_driver map 0 200 0 "$OUT/map.csv"
{ mc_driver dubins 0 1000000 3 -; mc_driver aligned 2 1000 11 "$OUT/aligned.csv"; } > "$OUT/summary_a.txt"
mc_driver indep 1 5000 77 "$OUT/indep_P1.csv" > "$OUT/summary_b.txt" &
mc_driver indep 2 5000 78 "$OUT/indep_P2.csv" > "$OUT/summary_c.txt" &
mc_driver indep 4 5000 79 "$OUT/indep_P4.csv" > "$OUT/summary_f.txt" & wait
uptime
mc_driver opt 1 "$SECONDS_OPT" 101 "$OUT/opt_P1" > "$OUT/summary_d.txt" &
mc_driver opt 2 "$SECONDS_OPT" 102 "$OUT/opt_P2" > "$OUT/summary_e.txt" &
mc_driver opt 4 "$SECONDS_OPT" 104 "$OUT/opt_P4" > "$OUT/summary_g.txt" & wait
cat "$OUT"/summary_[a-g].txt > "$OUT/summary.txt"
date; uptime
python3 /opt/demo/analyse.py "$OUT"
