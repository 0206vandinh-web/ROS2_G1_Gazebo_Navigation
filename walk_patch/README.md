# G1 MuJoCo + Gazebo joint simulation patch

Extract into the existing `~/A3/G1_Gazebo_Hall_Lab`. No original SDF, URDF, map, Nav2 YAML, RViz config or launch file is overwritten. Uses the local `~/A3/G1_Guide` source and weights. Stop old Gazebo, Nav2, RViz and patrol processes before starting the new versions.

```
bash walk_patch/install.sh
# terminal 1
bash walk_patch/run_sim.sh
# terminal 2 (after /odom, /scan and TF are available)
bash walk_patch/run_nav.sh
# terminal 3
bash walk_patch/run_rviz.sh
# terminal 4 (after all Nav2 lifecycle nodes are active)
bash walk_patch/run_patrol.sh
```

MuJoCo executes the original 23-DOF leg policy, PD control and arm swing. All 22 hall obstacles are recreated from the existing static box collisions (the loader checks that box poses are axis-aligned and rest on the floor). Gazebo is a kinematic visual mirror, not the robot dynamics authority; its two virtual planar lidar sensors are retained on the planar base, not the oscillating head. ROS2 /odom and odom->base_link come from MuJoCo measured simulated root pose; /clock remains Gazebo's clock. The original visual bridge continues forwarding velocities and drawing path dots. No planar movement plugin in the new model. RViz body is rendered using mesh markers, not a joint-state controller. The patch uses the original initial qpos and arm targets; standing and turning depend on the original learned policy, which may step in place or fall. On fall or obstacle contact, physics stops and odometry becomes stale rather than fabricating motion; restart the whole walking stack before retrying. Ten goals stop on first failure. Map targets not validated in a running simulator.

If venv auto-detection fails, inspect `~/A3/G1_Guide/run_keys.sh` and set `G1_MUJOCO_PYTHON=/absolute/path/to/venv/bin/python` before installing. No weights downloaded. Build dependencies are added through apt. C++ compilation and actual ROS/Gazebo/MuJoCo execution must be validated on the user's WSL machine. Python syntax, shell syntax, and generator fixture checked in the preparation environment. Roll back: stop all four walking terminals and use the original run_sim.sh, run_nav.sh and run_rviz.sh. Do not run old and new simulations together (same ROS domain, same topics).
