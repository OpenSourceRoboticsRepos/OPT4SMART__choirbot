# CLAUDE.md

## What this is

ChoiRbot (Testa, Camisa, Notarstefano, "ChoiRbot: A ROS 2 Toolbox for Cooperative Robotics", RA-L 2021):
a pure-Python ROS 2 toolbox for distributed multi-robot control and optimization without a central
coordinator. Each robot runs a stack of nodes: **Team Guidance** (distributed algorithm, talks only to
its graph neighbours through the `communicator`), **Planner** / **Controller** (turn the guidance output
into motion), and either a real/simulated robot (Gazebo TurtleBot3, Crazyflie) or a numerical
**Integrator** (single/double integrator, unicycle, quadrotor). Distributed optimization (distributed
simplex, constraint-coupled MPC, aggregative optimization) comes from the `disropt` library.
Written for ROS 2 Dashing (README); the upstream Dockerfile uses Foxy.

## Layout

- `choirbot/choirbot/` - the library: `communicator/` (peer-to-peer neighbour exchange over ROS 2
  topics, time-varying and differentiated-topic variants, executor/callback groups), `guidance/`
  (`distributed_control/` formation control, bearing formation, containment; `mpc/`; `task/` task
  table + task guidance/executor; `aggregative/`; `optimization_thread.py`), `optimizer/` (disropt
  wrappers: `task_optimizer.py` distributed simplex, `mpc_optimizer.py`, aggregative), `planner/`,
  `controller/` (unicycle velocity/pose, quadrotor), `integrator/`, `collision/` (CBF safety filters),
  `utils/` (pose getters: pubsub/tf/vicon; RViz visualizers). `choirbot/tests/` - one callback-group test.
- `choirbot_interfaces/` - ament_cmake msgs/srvs/actions (PositionTask, PositionTaskArray,
  PositionTaskService, TaskCompletionService, PositionAction).
- `choirbot_examples/` - one sub-package per example (`guidance.py`, `integrator.py`, `controller.py`,
  `planner.py`, `table.py`, `rviz.py`), console scripts `choirbot_<example>_<node>` generated in
  `setup.py`, launch files in `launch/` (`containment`, `mpc` - integrators + RViz;
  `formationcontrol`, `taskassignment` - TurtleBot3 in Gazebo via `gazebo.launch.py` and
  `turtlebot_spawner.py` with `resource/model_burger.sdf`; `bearingformationcontrol`,
  `quadrotorbearingformationcontrol`). Launch args are parsed from `sys.argv` (`N:=`, `seed:=`, `L:=`).
- `docs/` - Sphinx docs (examples: formation control, MPC, dynamic task assignment).
- `Dockerfile`, `docker-compose*.yml`, `README_docker.md` - upstream dev container
  (tiryoh/ros2-desktop-vnc:foxy + all ros-foxy-gazebo-* + turtlebot3_simulations).

## Build / run (upstream)

```bash
# in <ws>/src, with ROS 2 sourced; pip install -r requirements.txt -r requirements_disropt.txt; pip install --no-deps disropt
colcon build --symlink-install
ros2 launch choirbot_examples containment.launch.py        # RViz
ros2 launch choirbot_examples formationcontrol.launch.py   # Gazebo GUI + 6 TurtleBot3
ros2 launch choirbot_examples taskassignment.launch.py     # Gazebo + xterm per guidance node
```

## Docker (replication)

- `docker/Dockerfile.demo` (`osrf/ros:foxy-desktop`): refreshes the ROS apt key, installs
  `ros-foxy-gazebo-ros-pkgs`, `python3-mpi4py` (needed by `disropt.utils.graph_constructor`), pinned
  Python deps for Python 3.8 + `disropt==0.1.9 --no-deps`, then `importlib-metadata==6.7.0` and
  `setuptools==58.2.0` (colcon breaks otherwise), and `colcon build --parallel-workers 3` in
  `/home/choirbot/ws` as non-root user `choirbot`. CMD runs `docker/demo/run_demo.sh`.
- `docker/demo/headless.launch.py` - headless re-implementation of the four example launch files
  (same graphs, seeds, initial positions): no RViz, `gzserver` instead of `gazebo`, no `xterm`
  prefixes, plus the monitor node. `scenario:=containment|mpc|formationcontrol|taskassignment`.
- `docker/demo/choirbot_monitor.py` - subscribes to `/agent_<i>/odom`, logs the scenario metric
  every 5 s (follower distance to the leaders' convex hull; |x| and |xi-xj| for MPC; inter-robot
  distance error for the hexagon formation), writes `<scenario>_trajectories.csv`, prints
  `[demo] <scenario> RESULT: PASS|FAIL`.
- `docker/demo/run_demo.sh` - runs the scenarios in `DEMO_SCENARIOS` in sequence; task assignment
  is scored from the task-table log (`has completed task` count >= `DEMO_MIN_TASKS`). Ends with
  `[demo] RESULT: PASS|FAIL`. Env: `DEMO_DURATION_<SCENARIO>`, `DEMO_OUT_DIR`.

```bash
docker build -f docker/Dockerfile.demo -t osrr/opt4smart__choirbot:demo .
docker run --rm -e ROS_DOMAIN_ID=56 osrr/opt4smart__choirbot:demo
docker run --rm -e ROS_DOMAIN_ID=56 -e DEMO_SCENARIOS="containment mpc" osrr/opt4smart__choirbot:demo
```

Known issue: in task assignment the (unseeded) task table may send an agent an empty task list;
`TaskOptimizer.create_problem` then calls `Variable(0)`, the agent's optimization thread dies with
`ValueError: Invalid dimensions (0,)` and the distributed simplex stalls for everyone. Re-optimizations
triggered while the previous one is still running (two robots finishing within ~0.3 s) sometimes never
end either, leaving robots idle. Clean runs complete all 11 tasks (N + 7 for N=4) in ~140 s; in our
runs 1 of 5 was clean, the others stopped at 6-8 tasks. `run_demo.sh` passes this scenario at
>= `DEMO_MIN_TASKS` (4) completed tasks and prints WARNING lines for both problems.
