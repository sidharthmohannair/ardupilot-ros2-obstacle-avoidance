# Changelog

## 2026-12-29, version 2

- New program `fly_with_map`: our own Python planner with a map (`grid_map.py`), next to ArduPilot's avoidance
- New program `land_if_silent`: lands the drone if `fly_with_map` stops working
- `AVOID_ENABLE 0` in `avoidance.parm`, so both programs use the same file. `fly_to_goal` was tested again with it
- README: comparison of both programs. Corrected: ArduPilot's avoidance does not always give up in dead ends. In repeated flights it reached the goal in 8 of 20

## 2026-12-28

- First version: ROS2 package `obstacle_avoidance` with the lidar drone, one obstacle course, the lidar converter and the flight program
- README with the steps, the results and the limits
- Gazebo pictures of a flight in the README

## 2026-12-26

- Project started
