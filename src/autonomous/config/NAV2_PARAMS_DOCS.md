# Nav2 Parameters Documentation

This document explains the parameters in `nav2_params.yaml` in simple terms.

## 1. bt_navigator (Behavior Tree Navigator)
*The "Brain" that coordinates navigation tasks.*

- **use_sim_time**: `false` - Use real system time, not simulator time.
- **global_frame**: `map` - The fixed world coordinate system.
- **robot_base_frame**: `base_link` - The robot's center point.
- **odom_topic**: `/zed/zed_node/odom` - Where the robot looks for its position updates.
- **bt_loop_duration**: `10` - How often the behavior tree updates (milliseconds).
- **default_server_timeout**: `20` - How long to wait for an action server before giving up (seconds).
- **navigators**: List of navigation modes (go to single pose or through multiple poses).

## 2. controller_server
*The "Driver" that executes the local plan to follow the path.*

- **controller_frequency**: `20.0` - Calculates velocity commands 20 times per second.
- **min_x_velocity_threshold**: `0.001` - Don't move if speed is lower than this (stops jitter).
- **failure_tolerance**: `0.3` - Allowed error margin before complaining.
- **controller_plugins**: `["FollowPath"]` - Using the algorithm named "FollowPath".

### FollowPath (DWBLocalPlanner)
*The specific algorithm controlling the wheels.*
- **max_vel_x**: `0.26` - Maximum forward speed (meters/second).
- **max_vel_theta**: `1.0` - Maximum turning speed (radians/second).
- **acc_lim_x**: `2.5` - How fast it can speed up forward.
- **decel_lim_x**: `-2.5` - How fast it can slow down.
- **xy_goal_tolerance**: `0.25` - Close enough to the goal is 0.25 meters.
- **critics**: List of rules to score paths (e.g., "RotateToGoal", "BaseObstacle").
  - **PathAlign**: Keep the robot aligned with the global path.
  - **GoalAlign**: Point the robot towards the goal.
  - **BaseObstacle**: Don't hit things!

## 3. local_costmap
*The "Short-term Memory" map of immediate obstacles.*

- **update_frequency**: `5.0` - Refresh the map 5 times a second.
- **rolling_window**: `true` - The map moves with the robot (always centered).
- **width/height**: `3` - The map covers a 3x3 meter area around the robot.
- **resolution**: `0.05` - Each pixel in the map is 5 centimeters.
- **robot_radius**: `0.22` - The robot is a circle with 22cm radius.
- **plugins**:
  - **voxel_layer**: Detects 3D obstacles (like from the ZED camera).
  - **inflation_layer**: Adds a "danger zone" around obstacles so the robot doesn't graze them.

## 4. global_costmap
*The "Long-term Memory" map of the whole world.*

- **global_frame**: `map` - Aligned to the static map frame.
- **rolling_window**: `true` - (Note: Usually `false` for static maps, but `true` here means it builds a map as it goes within a 10x10m window).
- **width/height**: `10` - Covers a 10x10 meter area.
- **plugins**:
  - **obstacle_layer**: Marks obstacles seen by sensors.
  - **inflation_layer**: Adds padding around obstacles for safety.

## 5. planner_server
*The "GPS" that calculates the full path from A to B.*

- **planner_plugins**: `["GridBased"]` - Uses a grid-based algorithm.
- **GridBased (NavfnPlanner)**: Uses Dijkstra/A* to find the shortest path.
  - **tolerance**: `0.5` - It's okay if the path can't start exactly at the requested point (within 0.5m).
  - **use_astar**: `false` - Using Dijkstra's algorithm (explores all directions evenly).

## 6. smoother_server
*The "Polisher" that cleans up the jagged path from the planner.*

- **smoother_plugins**: `["simple_smoother"]`.
- **do_refinement**: `True` - smooth out the corners of the path.

## 7. behavior_server
*The "Emergency Response" unit.*

- **behavior_plugins**: Actions to take when stuck.
  - **spin**: Rotate in place to look for a way out.
  - **backup**: Drive backwards.
  - **wait**: Stop and see if obstacles move away.
- **costmap_topic**: Looks at the local costmap to know where is safe.

## 8. velocity_smoother
*The "cushion" between commands and hardware.*

- **smoothing_frequency**: `20.0` - Adjusts commands 20 times a second.
- **feedback**: `OPEN_LOOP` - Assumes the robot does exactly what it's told (no odometer check for smoothing).
- **max_velocity/accel**: Hard limits to prevent dangerous moves even if the controller asks for them.
