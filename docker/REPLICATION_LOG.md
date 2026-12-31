---
venue: RAL
year: 2024
repo: castacks__trochoids
url: https://github.com/castacks/trochoids
commit: 38d23eb
paper: Time-Optimal Path Planning in a Constant Wind for Uncrewed Aerial Vehicles Using Dubins Set Classification
languages: C++
ros: ROS 1 Noetic (catkin only, no ROS code)
upstream_docker: Dockerfile works, but it only prepares an empty workspace (the code is not copied)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/{mc_driver.cpp, analyse.py, run_demo.sh, run_full.sh}
base_image: ros:noetic-ros-core-focal
gpu_required: "no"
data: synthetic (random start, goal and wind, fixed seeds)
demo: authors' unit tests, small Monte Carlo of Sec. V (time, optimality), check against an independent solver, Fig. 5 maps
run_command: mkdir -p out && docker build -f docker/Dockerfile.demo -t osrr/castacks__trochoids:demo . && docker run --rm --init --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/castacks__trochoids:demo
result: partial
result_detail: "optimality holds: 0 of 854,600 cases slower than the four-type baseline, 10,000 of 10,000 agree with an independent solver; time saved 34.3 % (paper 37.4 %) and 91.76 % outside 4R (paper 91.73 %) if curvature is uniform in 0.001-0.1 1/m, but only 6.7 % and 21.75 % if the radius is uniform in 10-1000 m"
fixes: none in the code; own Dockerfile that copies and builds the package and its tests
image_size: 2.36 GB
build_minutes: 1
work_minutes: 50
date: "2026-12-30"
---

## Summary

The library builds as the README says, and all 66 enabled unit tests pass in five repeats. The central claim holds: the
classification never lost the time-optimal BSB path in 854,600 random cases, and the library agrees with a solver written
independently for this replication. The 37.4 % time saving depends on how the turning radius is drawn. The paper gives the
range 10-1000 m but not the distribution. The criterion, written before the first run, took it as uniform in the radius. With that
reading the mean saving is 6.7 %, because most cases fall inside the 4R0 limit, where all four types are solved. With the curvature
uniform over the same range (as in the authors' tests), all the numbers of Sec. V that were checked are met. The label is `partial`
because the criterion was fixed on the first reading; this second reading is probably the one the authors used.

## Repository

- `src/trochoids.cpp` (method and baseline), `src/DubinsStateSpace.cpp` (no wind), `src/trochoid_utils.cpp` (API). No ROS code.
- `use_trochoid_classification` selects the method (true) or the baseline with all four BSB types (false).
- `test/unit_test_trochoids.cpp:44` includes the classification test file, so both files are built and run (66 enabled, 15 disabled).

## Steps

1. Criterion written first (`criterion.txt`); later changes, none to a threshold, are in `amendments.txt`.
2. The upstream `Docker/Dockerfile` builds, but gives an empty workspace. `docker/Dockerfile.demo` adds the code, `catkin build` and the tests.
3. `docker/demo/mc_driver.cpp` links the unmodified library. The library returns waypoints, not a time, so the time is rebuilt:
   first turn angle / turning rate + straight length / ground speed + last turn angle / turning rate. The dynamics are then propagated
   in closed form from the start with these controls. The result must land on the goal and pass through every waypoint, which also
   checks the turning rate.
4. Independent solver: Dubins lengths from circle geometry in the air frame, with the goal moving against the wind. It scans for the smallest T
   with length = Va T for the four BSB types and for RLR/LRL.
5. Two faults of my driver were found and corrected after the full run: "no solution found by my solver" was counted as agreement in the
   wind-aligned test, and one aligned path was split at the wrong waypoint. The 10,000-case check was repeated with the corrected driver
   (same result); the optimality runs were not affected (every end error was below 0.05 m).

## Result

10,000 samples per row, the two methods interleaved on the same samples; machine load 1.6-2.2 on 8 threads.

| Quantity | Paper | R0 uniform 10-1000 m (primary) | R0 uniform 10-100 m | curvature uniform 0.01-0.1 | curvature uniform 0.001-0.1 |
|---|---|---|---|---|---|
| Mean time, classified / four types [ms] | 1.4224 / 2.2711 | 2.296 / 2.462 | 1.308 / 1.973 | 1.219 / 1.919 | 1.279 / 1.946 |
| Time saved, all cases | 37.4 % | **6.7 %** | 33.7 % | 36.5 % | 34.3 % |
| Time saved, outside 4R only | - | 38.9 % | 38.1 % | 38.0 % | 38.0 % |
| Cases outside 4R (library's test) | 91.73 % | **21.75 %** | 90.27 % | 96.39 % | 91.76 % |
| Root searches, outside 4R / all cases | 1.25 / - | 1.228 / 1.832 | 1.247 / 1.320 | 1.248 / 1.276 | 1.249 / 1.311 |
| LSL / LSR / RSL / RSR [%] | 25.8 / 24.9 / 24.6 / 24.7 | 27.8 / 22.1 / 22.5 / 27.6 | 25.6 / 24.4 / 25.0 / 25.0 | 25.5 / 24.6 / 25.3 / 24.7 | 25.4 / 24.5 / 25.1 / 25.0 |
| Table III blocks, normalised [%] | 5.7-6.8 | 4.87-**7.77** | 5.69-6.74 | 5.75-6.76 | 5.71-6.72 |

| Criterion | Result |
|---|---|
| C1 unit tests | met: 66 of 66, five repeats |
| C2 time saved 37.4 +- 5 points | not met with the primary sampling (6.7 %), met with the other three |
| C3 classified never slower, never without a path | met: 0 of 530,242 outside 4R, 0 of 324,358 inside (347,900 cases primary, 506,700 with R0 10-100 m; 2 x 30 min) |
| C4 independent solver | met: 10,000 of 10,000, largest time difference 1.4e-8 s, largest end error 3.3e-7 m |
| C5 root searches 1.25 +- 0.05 | met |
| C6 distributions | 4R fraction not met with the primary sampling, and block a23 (7.77 %) is just over its limit of 7.75 %; met with curvature uniform 0.001-0.1 |
| C7 no wind | met: `dubins_matrix` equals the enumeration in 1,000,000 cases; appendix example gives LSR (7.698116 against RSL 7.700541) |

- The paper tested 5 million cases for optimality; this replication tested 854,600.
- The path type added to the original table was the optimum in 4 of 347,900 and 8 of 506,700 cases (11 and 16 per million; the paper says
  about 3 per million). The counts are small and depend on the sampling, but they confirm that the correction is needed.
- A CCC path would be faster in 1,030 of 5,000 cases (primary) and 41 of 5,000 (R0 10-100 m), always inside the 4R limit and never outside.
  This agrees with the paper, which restricts the method to BSB paths.
- Authors' benchmark: 0.969 ms with classification, 1.938 ms without (one fixed case, 50 % less).
- 1,000 cases exactly on the wind axis: the library always returned a path that reaches the goal; my solver found none in 19 of them
  (roots on a 2 pi jump), so those 19 have no independent check of optimality.
- Fig. 5 maps (`fig5_types.png`): regions with sharp boundaries that shift with the wind; not compared with the paper's figure cell by cell.
  In panel (b) the library tries all four types in 99.3 % of the cells, because the goal, 470 m away, can drift inside 4R0 = 280 m.

Demo output (exit code 0):

```
[  PASSED  ] 66 tests.
[demo] authors' unit tests                                            ok
[demo] classified path never slower outside 4R                        ok
[demo] library agrees with independent solver                         ok
[demo] no-wind matrix equals enumeration                              ok
[demo] appendix example is LSR                                        ok
[demo] time reduction outside 4R is 37.4 +- 8 points (R0 10-100 m)    ok
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/castacks__trochoids.git
cd castacks__trochoids
mkdir -p out
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/castacks__trochoids:demo .
docker run --rm --init --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/castacks__trochoids:demo                          # 1.5 min
docker run --rm --init --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/castacks__trochoids:demo /opt/demo/run_full.sh    # 40 min
```

## Limitations / notes

- No defect was found in the planner. Three remarks on paper and package:
  - Sec. V does not say how R0 is distributed in 10-1000 m, and the time saved depends strongly on it.
  - The 16 percentages of Table III add up to 87.48 %, not to 100 % or to the 91.73 % of cases with d > 4R0.
  - `roslaunch trochoids unit_test.launch` does not return after the tests pass, because the node is not `required`; stop it with Ctrl-C.
- The 4R test in the code (`check_within_four_r`, `src/trochoids.cpp`) covers the whole section travelled by the goal, so it is stricter than
  "start distance > 4R0" (95.20 % of the cases with curvature uniform 0.001-0.1, against 91.76 %).
- Times are from a shared machine with another CPU: compare the percentages, not the milliseconds. The demo's timing check is a wider
  smoke test (outside 4R, 2,000 samples), not the criterion.
- The driver is compiled with `-fno-access-control` to read the library's private candidate set; the library itself is unchanged.

## Reviewer note (main session, 2026-12-30)

A second, separately written solver (Dubins lengths from circle geometry, moving goal) gives the library's time in 1,200 of 1,200 cases. Time saved, 4R fractions,
root searches and CCC counts recomputed from the raw files: all agree. A simple count of start-goal distances above 4R0 gives 25 % for a uniform radius and 95 % for a uniform curvature:
the paper's 91.73 % cannot come from a radius uniform in 10-1000 m. The label `partial` reflects the unstated sampling, not a fault of the code.

## Test of this branch

Tested on 2026-12-31 on a second computer, at upstream commit 73183f5 (it differs from 38d23eb only in the README, which now points to
version 2 of the library, BYU-FROST-Lab/trochoids; version 2 was not tested). CPU only, `--cpus=3 --memory=24g`; the computer was shared
with other work (load average 5.5 to 7.3 on 16 threads during the timing runs), so only percentages are compared.

Changes to the files used above: the Dockerfile accepts `docker/` or `Docker/` as the folder name (they are one folder on macOS and Windows);
the demo also times the sampling with curvature uniform in 0.001-0.1 1/m; the full study also runs the independent solver and the
optimality check with that sampling (three processes instead of two). No criterion was changed.

| Quantity (10,000 cases per column) | Paper | radius uniform 10-1000 m | radius uniform 10-100 m | curvature uniform 0.01-0.1 | curvature uniform 0.001-0.1 |
|---|---|---|---|---|---|
| Time saved, all cases | 37.4 % | 6.7 % | 33.7 % | 36.8 % | 34.2 % |
| Time saved, outside 4R only | - | 39.1 % | 38.1 % | 38.3 % | 38.0 % |
| Cases outside 4R (library's test) | 91.73 % | 21.75 % | 90.27 % | 96.39 % | 91.76 % |
| Root searches, outside 4R / all cases | 1.25 / - | 1.228 / 1.832 | 1.247 / 1.320 | 1.248 / 1.276 | 1.249 / 1.311 |

- Unit tests: 66 of 66 in five repeats. Independent solver: 15,000 of 15,000 cases agree, largest difference 3.9e-8 s.
- Optimality: 0 of 1,984,800 cases slower than the four-type baseline (500,300 with radius uniform 10-1000 m, 735,700 with 10-100 m, 748,800 with curvature uniform 0.001-0.1 1/m; 3 x 30 min).
  The type added to the original table was the optimum in 30 of them.
- On the wind axis, 1,000 of 1,000 paths reach the goal. In the 221 cases with the goal straight ahead the time is that of the straight line.
  19 cases have no independent check, as before.
- With no wind, 1,000,000 of 1,000,000 lengths agree with the enumeration.

Notes on the remarks above:
- `roslaunch` stays open because the ROS master that it started keeps running. This is the normal behaviour of ROS 1, not a fault of the package.
- The sum of Table III (87.48 %) was checked against the paper. The paper does not explain how the blocks were counted, so no conclusion is drawn.
- Two enabled unit tests (`trochoid_compare_methods_random_analytical` and `..._random_wind`) draw the curvature uniformly in 0.001-0.1 1/m.
- The changelog of version 2 lists corrections to version 1.12.1 (for example, extra full turns when the goal is straight ahead or at the end of
  a single turn). "No defect was found" above only means that these checks did not show one.

## Reviewer note, pull request (2026-12-31)

The study repeated for the pull request was computed again from its raw files with separate code: time saved 6.7, 33.7, 36.8 and 34.2 % and
21.75, 90.27, 96.39 and 91.76 % outside 4R for the four samplings; 0 of 1,984,800 cases slower than the four-type baseline; 15,000 of
15,000 times equal to the independent solver (largest difference 3.9e-8 s); unit tests 66 of 66 in five repeats. The upstream README
points to version 2 at BYU-FROST-Lab/trochoids since 30 December; it was not tested.
