# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What it is

C++17 library that plans minimum-time bang-straight-bang (BSB) paths for a constant-airspeed UAV in uniform wind
(trochoids), RAL 2024, DOI 10.1109/LRA.2023.3333167. The quadrants of the start and goal headings select a subset of
{LSL, LSR, RSL, RSR} (Table I of the paper), so fewer numerical root searches are needed. With no wind it returns a Dubins path.

## Layout

- `src/trochoids.cpp`: `Trochoid::getTrochoid` (LSL/RSR closed form, LSR/RSL Newton search), `trochoid_classification`
  (the paper's method: `decision_pts`, `check_within_four_r`, `del_picker` = Table I), `getTrochoidNumerical` (all numerical).
  `use_trochoid_classification = false` gives the baseline (all four types).
- `src/DubinsStateSpace.cpp`: Dubins lengths, `dubins` (enumeration of six types), `dubins_matrix` (classification).
- `src/trochoid_utils.cpp`: `get_trochoid_path`, `get_trochoid_path_numerical`, `get_length`.
- `test/unit_test_trochoids.cpp` includes `unit_test_trochoid_classification.cpp`, so one binary runs both files.
- The API returns waypoints, not a time. CCC paths (RLR, LRL) are not considered with wind.

## Build and test (ROS Noetic, catkin tools)

    catkin build && catkin build --make-args tests      # needs libbenchmark-dev
    source devel/setup.bash && roslaunch trochoids unit_test.launch
    devel/lib/trochoids/trochoids-benchmark

No ROS node or message is used; catkin is only the build system.

## Docker (replication files, in `docker/`)

- Upstream `Docker/Dockerfile` only prepares an empty workspace. `docker/Dockerfile.demo` builds the code, the tests and the driver.
  On a case-insensitive file system `Docker/` and `docker/` become one folder; no file names clash.
- `docker/demo/run_demo.sh`: default command, about 1.5 min, prints `[demo] RESULT: PASS|FAIL`, writes `/out/fig5_types.png`.
- `docker/demo/run_full.sh`: full Monte Carlo (about 40 min; `SECONDS_OPT` sets the length of the optimality run).
- `docker/demo/mc_driver.cpp`: driver and independent solver, linked to the unmodified library. It is compiled with
  `-fno-access-control` only to read the private candidate set.

    docker build --progress=plain -f docker/Dockerfile.demo -t osrr/castacks__trochoids:demo .
    docker run --rm --init --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/castacks__trochoids:demo
