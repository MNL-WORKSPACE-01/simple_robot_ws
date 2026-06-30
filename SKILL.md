---

name: patrol-mission-robot-roadmap
description: Use this skill when working on a ROS2-based patrol mission robot project that combines LiDAR SLAM, AMCL localization, Nav2 autonomous navigation, YOLO object detection, RGB-camera-based robot arm perception, IK-based SO101 robot arm control, and final mission scenario integration. This skill is especially relevant for planning, debugging, refactoring, documenting, or implementing the Week 2 to Week 4 development roadmap.
-----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

# Patrol Mission Robot Development Skill

## Purpose

This skill guides development of a ROS2-based patrol and mission-execution robot.

The robot system combines:

* LiDAR-based 2D mapping using `slam_toolbox`
* AMCL localization on a saved map
* Nav2 autonomous navigation
* Dynamic obstacle handling
* YOLO-based object detection
* RGB camera-based mission target recognition
* SO101 robot arm control
* IK-based end-effector positioning
* Visual servoing for final alignment
* State Machine or Behavior Tree-based mission orchestration

Use this skill when the user asks for help with:

* Writing or improving the robot development roadmap
* Creating implementation tasks from the roadmap
* Debugging SLAM, AMCL, Nav2, YOLO, or robot arm integration
* Designing system architecture
* Writing prompts for Claude/Codex
* Reviewing ROS2 launch files, parameters, topics, TF, or node structure
* Planning mission execution logic
* Explaining the project professionally for documentation, reports, or interviews

---

# Project Context

The project is a mobile robot with a mission-performing robot arm.

The high-level objective is:

1. The robot maps the indoor environment using LiDAR.
2. The robot localizes itself on the generated map.
3. The robot autonomously navigates to target areas.
4. The robot detects mission objects such as buttons, valves, or levers.
5. The robot stops near the detected mission target.
6. The robot arm estimates a usable target pose from camera input.
7. The IK solver calculates joint targets.
8. The robot arm performs the required manipulation action.
9. The robot retreats safely.
10. The robot continues or returns according to the mission scenario.

---

# System Modules

## 1. SLAM Module

Primary tool:

* `slam_toolbox`

Primary sensor:

* 2D LiDAR

Expected outputs:

* `/map`
* `/map_metadata`
* `map -> odom` TF
* saved `.yaml` and `.pgm` map files

Typical checks:

```bash
ros2 topic echo /scan --once
ros2 topic hz /scan
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map odom
```

Development rule:

* Do not assume SLAM is working just because `/scan` exists.
* Confirm that the map updates when the robot moves.
* Confirm that odometry and TF are valid while mapping.
* If the initial scan appears but the map does not update after movement, check odom, TF timing, scan frame, and slam_toolbox node state.

---

## 2. Localization Module

Primary tool:

* AMCL

Required TF chain:

```text
map -> odom -> base_footprint or base_link -> lidar_link
```

Expected outputs:

* `/amcl_pose`
* `map -> odom` transform
* stable robot pose on the saved map

Typical checks:

```bash
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo odom base_footprint
```

Development rule:

* AMCL requires an initial pose.
* If `/amcl_pose` is not published, inspect initial pose, scan topic, map frame, odom frame, and TF timing.
* Do not tune Nav2 before localization is stable.

---

## 3. Navigation Module

Primary tool:

* Nav2

Core components:

* `map_server`
* `amcl`
* `planner_server`
* `controller_server`
* `bt_navigator`
* `behavior_server`
* `waypoint_follower`
* `velocity_smoother`
* `collision_monitor`
* global costmap
* local costmap

Expected behavior:

* The robot receives a Goal Pose.
* Nav2 generates a valid path.
* The robot follows the path.
* The robot avoids or stops for obstacles.
* The robot does not falsely report success while blocked.

Typical checks:

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 topic echo /cmd_vel
ros2 topic echo /local_costmap/costmap --once
```

Development rule:

* Tune costmaps after TF and localization are stable.
* For Ackermann-style vehicles, consider turning radius and reversing behavior.
* Do not treat Nav2 success as valid unless physical robot motion matches the planned behavior.
* If the robot stops immediately or outputs a zero-length plan, inspect planner parameters, footprint, costmap inflation, start pose, and goal pose.

---

## 4. Dynamic Obstacle Handling

Target objects may include:

* person
* box
* unknown obstacle
* mission object

Possible responses:

* slow down
* stop
* wait
* replan
* avoid
* trigger mission state

Development rule:

* Use LiDAR and costmap for generic obstacle avoidance.
* Use YOLO for semantic events such as “person detected” or “mission object detected.”
* Do not overload YOLO with tasks that can be handled by costmap geometry.
* Keep safety stop logic independent from high-level mission logic.

---

## 5. YOLO Object Detection Module

Possible models:

* YOLOv8 custom model for mission objects
* YOLOv11n or similar lightweight model for person detection

Mission object classes may include:

```text
button
valve_body
valve_handle
lever
```

Expected outputs:

* bounding box
* class ID or class name
* confidence
* object center in image coordinates
* optional orientation estimate for valve handle

Development rule:

* Do not assume the YOLO bounding box center is the final contact point.
* Use YOLO for detection, then refine the target using geometry, OpenCV, calibration, ArUco markers, known object size, or visual servoing.
* Confirm class names and label IDs before integrating robot motion.
* Use confidence thresholds and target stability checks before triggering actions.

---

## 6. Robot Arm Module

Robot arm:

* SO101 / LeRobot-style arm

Expected control principle:

* Use a central robot control server or a single command interface.
* Avoid multiple clients controlling the real robot at the same time.
* Use safe pre-target poses before contact.
* Validate all IK outputs before sending commands.

Development rule:

* Do not hardcode final joint angles for visually detected targets.
* Use IK to calculate joint targets from estimated target pose.
* Validate joint limits.
* Validate workspace reachability.
* If IK fails, do not move the robot.
* Move slowly near the target.
* Always retreat after contact.

---

## 7. IK Module

Expected IK workflow:

```text
Target detection
    -> target feature point selection
    -> approximate target pose estimation
    -> transform into robot base frame
    -> compute pre-target pose
    -> solve IK
    -> validate joint limits
    -> send joint command
    -> perform fine alignment
    -> execute manipulation
    -> retreat
```

IK development rules:

* Keep IK solving separate from robot execution.
* Keep IK testable without moving real hardware.
* Prefer a reusable `ik_solver.py` or equivalent wrapper.
* Use an `ik_preview.py`-style script for fixed target tests.
* Select the safest IK solution closest to the current joint state.
* Reject unreachable or unsafe poses.

---

## 8. Visual Servoing Module

Purpose:

* Improve final alignment before pressing, grasping, or rotating.

Input:

* camera image
* detected target center
* desired image center or desired feature point
* small image-space error

Output:

* small corrective robot arm motion
* alignment status

Development rule:

* Use small incremental corrections.
* Stop if the target is lost.
* Stop if detection jumps suddenly.
* Do not perform contact until alignment is stable for multiple frames.
* Limit speed near the target.

---

# Development Roadmap

## Week 2: SLAM, Sensor Integration, and Object Detection Foundation

Goal:

Build the real-environment mapping, camera input, and YOLO object detection foundation.

### Day 09: Real Environment Mapping with `slam_toolbox`

Tasks:

* Launch LiDAR driver.
* Confirm `/scan` topic.
* Run `slam_toolbox`.
* Generate a LiDAR-based 2D map.
* Verify that the map updates while the robot moves.
* Save the generated map.

Validation:

```bash
ros2 topic hz /scan
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

Expected result:

* A usable 2D map is generated and saved.

---

### Day 10: Camera Driver Installation and Image Topic Verification

Tasks:

* Connect RGB or USB camera.
* Confirm camera device path.
* Launch camera driver.
* Verify image topic publication.
* Check image visualization through RViz, Foxglove, or OpenCV viewer.

Validation:

```bash
ros2 topic list | grep image
ros2 topic hz /camera/color/image_raw
```

Expected result:

* The robot publishes a stable image stream.

---

### Day 11: YOLOv8 ROS2 Wrapper Installation and Detection Test

Tasks:

* Install or configure YOLOv8 ROS2 wrapper.
* Load test model.
* Run inference on camera image.
* Confirm object detection output.
* Verify detection topic, logs, or visualization output.

Expected result:

* YOLO inference runs on live camera input.

---

### Day 12: Mission Target Dataset Collection and Custom Model Training

Tasks:

* Collect images of mission targets.
* Label button, valve, lever, or other target classes.
* Verify YOLO label format.
* Split train, validation, and test data.
* Start custom YOLO training.

Expected result:

* A custom model training pipeline is running.

---

### Day 13: AMCL Localization Setup

Tasks:

* Load saved map.
* Configure AMCL parameters.
* Confirm frame IDs.
* Set initial pose.
* Verify `/amcl_pose`.

Validation:

```bash
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map base_footprint
```

Expected result:

* The robot localizes itself on the saved map.

---

### Day 14: Week 2 Integration Test

Tasks:

* Run LiDAR, TF, map server, AMCL, and camera together.
* Confirm localization stability.
* Confirm map alignment.
* Confirm camera stream stability.
* Record unresolved issues.

Expected result:

* Mapping, localization, and camera input are stable enough to proceed to navigation.

---

## Week 3: Autonomous Navigation and Precision Control

Goal:

Enable the robot to autonomously move to a target area, detect relevant objects, stop safely, and prepare for robot arm operation.

### Day 15: Nav2 Installation and Costmap Parameter Tuning

Tasks:

* Launch Nav2.
* Configure global costmap.
* Configure local costmap.
* Set robot footprint.
* Tune inflation radius.
* Tune obstacle detection parameters.

Validation:

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 topic echo /local_costmap/costmap --once
```

Expected result:

* Nav2 nodes are active and costmaps reflect obstacles.

---

### Day 16: Goal Pose Navigation Test

Tasks:

* Send Goal Pose from RViz or script.
* Confirm path planning.
* Confirm robot movement.
* Check path tracking.
* Check stopping behavior at the goal.

Expected result:

* The robot can autonomously move to a simple goal pose.

---

### Day 17: Dynamic Obstacle Optimization

Tasks:

* Test person or box as dynamic obstacle.
* Check whether the local costmap updates.
* Tune stop, wait, or avoidance behavior.
* Check false positives and false negatives.

Expected result:

* The robot reacts safely to dynamic obstacles.

---

### Day 18: YOLO and Nav2 Integration

Tasks:

* Receive YOLO detection results during navigation.
* Define event trigger conditions.
* Stop the robot when a target object is detected.
* Publish mission state or call mission service.
* Prevent repeated false triggers.

Expected result:

* Navigation can be interrupted by semantic object detection.

---

### Day 19: Robot Arm ROS2 Driver and Controller Integration

Tasks:

* Create or refine robot arm command interface.
* Confirm joint command format.
* Confirm current joint state feedback.
* Test basic joint movement.
* Add safety checks.

Expected result:

* The robot arm can be controlled through a predictable interface.

---

### Day 20: IK Setup for Robot Arm

Tasks:

* Load robot URDF or kinematic model.
* Confirm joint names.
* Confirm end-effector link.
* Test fixed target poses.
* Validate IK outputs.
* Convert IK results to real robot commands.

Validation:

```bash
python ik_preview.py 0.20 0.00 0.15
```

Expected result:

* A target coordinate can be converted into a valid robot arm pose.

---

### Day 21: Week 3 Integration Test

Tasks:

* Start autonomous navigation.
* Detect a target object.
* Stop in front of the target.
* Move robot arm to a safe pre-mission pose.
* Confirm system state transition.

Expected result:

* The robot can navigate, detect an object, stop, and prepare for manipulation.

---

## Week 4: Scenario Integration and Final Optimization

Goal:

Combine navigation, perception, robot arm manipulation, and recovery logic into a complete autonomous mission scenario.

### Day 22: Behavior Tree or State Machine Implementation

Recommended states:

```text
IDLE
NAVIGATING
SEARCHING_TARGET
TARGET_DETECTED
STOPPED_NEAR_TARGET
ARM_PREPARE
VISUAL_ALIGN
MISSION_EXECUTE
RETREAT
RETURN_HOME
FAILED
DONE
```

Tasks:

* Define state transition conditions.
* Define failure handling per state.
* Separate navigation state from manipulation state.
* Log state transitions.

Expected result:

* The mission flow is controlled by a clear state system.

---

### Day 23: Robot Arm Mission Execution Code

Tasks:

* Implement button pressing sequence.
* Implement valve or lever manipulation sequence.
* Add pre-target pose.
* Add contact motion.
* Add gripper close/open if needed.
* Add wrist rotation if needed.
* Add retreat motion.

Button sequence:

```text
detect button
-> estimate button center
-> move to pre-press pose
-> align
-> press slowly
-> retract
```

Valve sequence:

```text
detect valve body and valve handle
-> estimate handle center and angle
-> move to pre-grasp pose
-> align
-> close gripper
-> rotate wrist
-> open gripper
-> retreat
```

Expected result:

* The robot arm performs a controlled mission action.

---

### Day 24: Camera-Based Precision Approach

Tasks:

* Implement visual servoing.
* Calculate image-space error.
* Move in small increments.
* Stabilize alignment for multiple frames.
* Stop on target loss.

Expected result:

* The robot arm aligns more accurately before contact.

---

### Day 25: Full Scenario Repeated Test

Scenario:

```text
Start at A
-> navigate to B
-> detect mission target
-> stop
-> align robot arm
-> execute mission
-> retreat
-> return or proceed to next waypoint
```

Tasks:

* Run the full sequence multiple times.
* Record failure cases.
* Measure repeatability.
* Tune parameters.

Expected result:

* The robot can repeatedly complete the mission scenario.

---

### Day 26: Exception Handling and Stabilization

Failure cases:

* path blocked
* localization lost
* object not detected
* target lost during alignment
* IK failure
* robot arm motion failure
* mission action failure
* sensor delay or topic dropout

Required handling:

* retry
* re-detect
* re-localize
* retreat
* stop safely
* report failure reason

Expected result:

* The system handles common failures without unsafe motion.

---

# Implementation Priorities

When the user asks what to do next, prioritize in this order:

1. Confirm TF and odometry stability.
2. Confirm SLAM map updates correctly.
3. Confirm AMCL localization on saved map.
4. Confirm Nav2 can reach a simple goal.
5. Confirm obstacle handling.
6. Confirm YOLO detection stability.
7. Connect YOLO detection to stop logic.
8. Confirm robot arm manual control.
9. Confirm IK with fixed target pose.
10. Connect vision target pose to IK.
11. Add visual servoing.
12. Add mission action.
13. Add state machine.
14. Add recovery logic.
15. Run full scenario test.

Do not recommend robot arm autonomous contact before navigation, detection, IK validation, and safety retreat are implemented.

---

# Debugging Rules

## If SLAM map does not update after robot movement

Check:

```bash
ros2 node list | grep slam
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /map --once
```

Likely causes:

* `slam_toolbox` is not running.
* SLAM subscribes to the wrong scan topic.
* `odom -> base_footprint` TF is missing.
* scan frame does not match TF tree.
* odometry does not change when the robot moves.
* timestamp mismatch.
* robot is rotating or translating too quickly for stable mapping.
* scan data contains too many invalid ranges.

---

## If AMCL does not publish pose

Check:

```bash
ros2 topic echo /initialpose --once
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo odom base_footprint
```

Likely causes:

* initial pose was not set.
* map server is not active.
* scan topic mismatch.
* frame ID mismatch.
* future or past TF extrapolation.
* AMCL parameters reference the wrong base or odom frame.

---

## If Nav2 cannot plan

Check:

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 topic echo /global_costmap/costmap --once
ros2 topic echo /local_costmap/costmap --once
```

Likely causes:

* start pose is outside the map.
* goal pose is in occupied space.
* costmap is inflated too much.
* robot footprint is too large.
* TF map to base is unstable.
* planner is not active.
* planner parameters do not match robot kinematics.

---

## If YOLO detection is unstable

Check:

* model path
* class names
* confidence threshold
* camera exposure
* image resolution
* training labels
* dataset balance
* inference FPS
* false positives
* frame skipping

Do not trigger robot motion from a single detection. Require stable detection over multiple frames.

---

## If IK fails

Check:

* target coordinate frame
* target pose units
* end-effector link name
* joint names
* joint limits
* URDF orientation
* target reachability
* current joint state
* pre-target offset

If IK fails, do not move the real robot.

---

# Coding Rules

Follow these rules when writing or modifying code:

* Keep sensor drivers separate from decision logic.
* Keep YOLO inference separate from Nav2 control.
* Keep IK solving separate from robot execution.
* Keep mission state logic separate from low-level motor control.
* Do not run multiple robot-control clients at the same time.
* Add timeouts to long-running waits.
* Add safe stop behavior for exceptions.
* Add clear logs for state transitions.
* Use UTF-8 for new files.
* Avoid hardcoded final joint angles for detected targets.
* Prefer parameters or config files for thresholds.
* Do not rewrite unrelated files.
* Do not modify calibration files unless explicitly requested.

---

# Recommended Output Style

When answering the user:

* Be direct and technical.
* Explain the likely cause first.
* Give concrete commands or code structure when relevant.
* Separate diagnosis, fix, and verification.
* Avoid vague advice such as “check everything.”
* When creating prompts for Claude or Codex, include:

  * project context
  * target files
  * current symptoms
  * required behavior
  * constraints
  * verification commands
  * safety rules

---

# Prompt Template for Claude or Codex

Use this template when the user asks for an AI-agent prompt.

```text
You are working on a ROS2-based patrol mission robot project.

Project goal:
- Build a mobile robot that performs autonomous indoor patrol using LiDAR SLAM, AMCL localization, and Nav2.
- During patrol, the robot detects mission objects using YOLO.
- When a mission object is detected, the robot stops, aligns the robot arm using RGB camera feedback, computes IK, performs the manipulation task, retreats, and resumes or completes the mission.

Current focus:
[write the current task here]

Relevant modules:
- SLAM: slam_toolbox
- Localization: AMCL
- Navigation: Nav2
- Perception: YOLOv8 / YOLO model
- Manipulation: SO101 robot arm
- Motion planning: IK
- Mission logic: State Machine or Behavior Tree

Important constraints:
- Do not bypass the central robot control interface.
- Do not hardcode final joint angles for detected objects.
- Validate IK output before sending commands to hardware.
- Stop safely if detection is lost or IK fails.
- Keep perception, navigation, IK, and robot execution separated.
- Do not modify unrelated files.
- Add verification steps.

Task:
[write exact request]

Expected result:
[write expected behavior]

Verification:
- Provide commands to run.
- Provide expected topic/node/log outputs.
- Explain how to confirm the fix worked.
```

---

# Final System Objective

The final robot should be able to:

1. Generate a reliable 2D map using LiDAR.
2. Localize on the saved map using AMCL.
3. Navigate to waypoints using Nav2.
4. Detect mission objects using YOLO.
5. Stop safely near the target.
6. Estimate the target pose using RGB camera-based methods.
7. Compute robot arm IK.
8. Move to a safe pre-target pose.
9. Align using visual servoing.
10. Execute button, valve, or lever manipulation.
11. Retreat safely.
12. Handle common failures.
13. Report success or failure clearly.
