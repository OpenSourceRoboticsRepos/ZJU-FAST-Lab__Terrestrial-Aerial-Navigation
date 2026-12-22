# CLAUDE.md

Terrestrial-Aerial-Navigation (ZJU FAST Lab, RA-L 2022): motion planner for vehicles that roll and fly
(Fast-Planner extended with a flying cost, ground/air states and a non-holonomic term), with a small simulator.
ROS 1 Noetic, C++14, Ubuntu 20.04. The terrestrial controller of the paper is not in this repository.

## Build and run (upstream)

- Dependencies: NLopt from source, `libarmadillo-dev`, CUDA; set the GPU architecture in
  `src/uav_simulator/local_sensing/CMakeLists.txt` (`compute_75`/`sm_75` by default).
- `catkin_make`, `source devel/setup.bash`, `sh src/run.sh`, then "2D Nav Goal" in RViz.
- With `ENABLE_CUDA false` the renderer publishes no depth image, so the planner sees no obstacles (issues #2, #4).

## Architecture

- `src/TIE_navigation/plan_manage`: `kino_replan_fsm.cpp` (state machine, replans every second),
  `planner_manager.cpp` (`manager/planning_type` 0: proposed; 1: motion-primitive baseline, Fan's method),
  `traj_server.cpp` (B-spline to position commands), launch files.
- `path_searching`: hybrid kinodynamic A* (`kinodynamic_astar.cpp`) and geometric A* with primitive scoring (`astar.cpp`).
- `bspline_opt` (NLopt), `bspline`, `plan_env` (occupancy grid and ESDF from depth images), `traj_utils`.
- `src/uav_simulator`: `map_generator` (random blocks and a 1 m barricade at x = 0), `fake_drone` (ideal tracking:
  odometry = command), `local_sensing` (CUDA depth renderer), `Utils`.
- The baseline publishes `/planning/polynomial`; its server, `poly_traj_server`, was removed upstream in b95ee31.

## Docker (replication)

- `Dockerfile`: CUDA 11.1 + Noetic; restores `poly_traj_server` from upstream commit 3602623 in the image only.
- `docker/tan_headless.launch`: launch without RViz, with the limits of the paper (3 m/s, 4 m/s^2).
- `docker/benchmark.py`: Table I protocol, pass criterion in its header. `docker/run_demo.sh`: entry point.
- Usage is in the header of the `Dockerfile`. A GPU is required.
