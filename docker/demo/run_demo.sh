#!/bin/bash
# Short demo: authors' tests, small Monte Carlo, independent check, Fig. 5 maps.
set -e
OUT="${OUT:-/out}"
/ws/devel/lib/trochoids/trochoids-test > "$OUT/unit_tests.txt" 2>&1 || true
tail -n 4 "$OUT/unit_tests.txt"
mc_driver timing 1 2000 1 "$OUT/timing_P1.csv"
mc_driver timing 2 2000 1 "$OUT/timing_P2.csv"
mc_driver timing 4 2000 1 "$OUT/timing_P4.csv"
{ mc_driver opt 2 20 5 "$OUT/opt_P2"
  mc_driver indep 1 500 7 "$OUT/indep_P1.csv"
  mc_driver indep 2 500 7 "$OUT/indep_P2.csv"
  mc_driver dubins 0 1000000 3 -; } > "$OUT/summary.txt"
mc_driver map 0 100 0 "$OUT/map.csv"
python3 /opt/demo/analyse.py "$OUT" --demo
