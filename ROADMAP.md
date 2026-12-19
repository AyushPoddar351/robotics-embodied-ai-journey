# Accelerated Robotics + Embodied AI Master's Prep (28-Week Plan)

This is the accelerated 28-week version of the original 36-week curriculum. It preserves all learning objectives, technical topics, assignments, simulations, and the flagship project while consolidating closely related topics and using assignments as cumulative implementations.

- **Target duration:** 28 weeks (~6.5 months)
- **Workload:** 10–11 hours/week (~288 hours total)
- **Current status:** Weeks 1–2 completed and GitHub-reviewed (`26` weeks remaining)

---

## Phase Overview

| Phase | Weeks | Focus | Status |
|---|---|---|---|
| 1 | 1–6 | Robotics Mathematics & C++ | In progress (Weeks 1–2 complete) |
| 2 | 7–12 | ROS 2 & Simulation | Upcoming |
| 3 | 13–18 | Computer Vision, SLAM & Navigation | Upcoming |
| 4 | 19–24 | Embodied AI | Upcoming |
| 5 | 25–28 | Autonomous Vision-Language Rover | Upcoming |

---

## Phase 1 — Robotics Mathematics & C++ (Weeks 1–6)

*Weeks 1–2 already completed.*

| Week | Topics & Learning Objectives | Deliverable | Status |
|---|---|---|---|
| 1 | Vectors, coordinate systems, 2D rotations, homogeneous transformations | Coordinate transformation scripts | Done |
| 2 | 3D frames, rotation matrices, Euler angles, transformation chains and inverses | 3D transformation chain assignment | Done |
| 3 | Robotics kinematics, links and joints, forward kinematics, differential-drive geometry | Forward kinematics implementation | Upcoming |
| 4 | Calculus for robotics, derivatives, velocity, acceleration, numerical methods | Motion and velocity calculations | Upcoming |
| 5 | Probability, uncertainty, sensor noise, distributions and basic estimation | Noisy sensor data analysis | Upcoming |
| 6 | C++ fundamentals, functions, classes, STL, CMake, differential-drive model, PID control | C++ differential-drive class and PID controller | Upcoming |

**Phase milestone:** Understand robot geometry and motion mathematically, implement basic robotics algorithms in Python and C++, and be ready to work with ROS.

---

## Phase 2 — ROS 2 & Simulation (Weeks 7–12)

| Week | Topics & Learning Objectives | Deliverable | Status |
|---|---|---|---|
| 7 | ROS 2 architecture, workspace, packages, nodes, topics, CLI, launch files | Organized ROS 2 workspace and Python node | Upcoming |
| 8 | Publishers, subscribers, messages, Python and C++ nodes, topic communication | ROS 2 sensor-data publisher/subscriber | Upcoming |
| 9 | Services, actions, parameters, asynchronous communication, custom interfaces | Service and action-based robot control | Upcoming |
| 10 | URDF/Xacro, links, joints, TF, robot description, RViz visualization | Custom robot model | Upcoming |
| 11 | Gazebo simulation, camera, LiDAR, odometry, sensor bridges | Simulated robot with working sensors | Upcoming |
| 12 | Motion control node, rosbag recording/playback, launch integration, debugging | Autonomous basic movement and recorded sensor data | Upcoming |

**Phase milestone:** Build and operate a simulated robot using ROS 2, understand its communication architecture, and visualize its sensors and coordinate frames.

---

## Phase 3 — Computer Vision, SLAM & Navigation (Weeks 13–18)

| Week | Topics & Learning Objectives | Deliverable | Status |
|---|---|---|---|
| 13 | Camera models, image formation, calibration, OpenCV, coordinate conversion | Camera calibration and image processing pipeline | Upcoming |
| 14 | Object detection, classification, tracking, inference and performance evaluation | Real-time or recorded-video object detection | Upcoming |
| 15 | Point clouds, depth sensing, LiDAR, sensor processing and perception | Point-cloud processing and sensor visualization | Upcoming |
| 16 | Perception pipeline, ROS 2 integration, object position estimation | ROS 2 perception node | Upcoming |
| 17 | SLAM concepts, mapping, scan matching, occupancy grids, mapping simulation | Robot-generated map | Upcoming |
| 18 | Localization, Nav2, path planning, obstacle avoidance and navigation testing | Robot navigating to goals in simulation | Upcoming |

**Phase milestone:** Robot can perceive objects, construct a map, localize itself, and navigate through a simulated environment.

---

## Phase 4 — Embodied AI (Weeks 19–24)

| Week | Topics & Learning Objectives | Deliverable | Status |
|---|---|---|---|
| 19 | Reinforcement learning, states, actions, rewards, policies, environments | Basic RL environment and agent | Upcoming |
| 20 | Deep RL concepts, training, reward design, simulation-based decision making | Trained or experimentally evaluated agent | Upcoming |
| 21 | Vision-language models, CLIP, text-image embeddings, semantic perception | Vision-language matching prototype | Upcoming |
| 22 | Detector-to-ROS integration, semantic object identification, grounding | Robot perception with semantic object labels | Upcoming |
| 23 | Natural-language instruction parsing, task representation, navigation actions | Language-to-robot-task parser | Upcoming |
| 24 | Imitation learning, demonstrations, perception-to-action pipelines | Integrated perception and action prototype | Upcoming |

**Phase milestone:** Move beyond a robot that follows fixed commands toward one that interprets semantic information and higher-level instructions.

---

## Phase 5 — Flagship Autonomous Vision-Language Rover (Weeks 25–28)

*Portfolio integration.*

| Week | Focus | Deliverable | Status |
|---|---|---|---|
| 25 | System architecture, ROS 2 integration, sensor and perception pipeline, navigation stack | Integrated rover architecture and baseline simulation | Upcoming |
| 26 | Vision-language model, instruction parser, semantic perception, task planning | Rover accepts and interprets natural-language commands | Upcoming |
| 27 | Autonomous execution, navigation, obstacle avoidance, perception-to-action, safety | End-to-end task execution in simulation | Upcoming |
| 28 | Testing, failure analysis, benchmarking, documentation, demo and GitHub polish | Final flagship project and portfolio presentation | Upcoming |

**Example final task:**
> *"Find the red chair, navigate near it, and stop safely."*
>
> The rover should interpret the command, identify the target, navigate toward it, handle obstacles, and report completion.

---

## Weekly Workload Structure

A sustainable 10–11 hour week:

| Activity | Hours / Week |
|---|---|
| Lessons and conceptual understanding | 3 |
| Guided examples and coding | 3 |
| Assignment / implementation | 3 |
| Revision, quiz, and GitHub updates | 1–2 |
| **Total** | **10–11** |

*Note: Some weeks will need more implementation time—particularly ROS integration, SLAM, and the final project. Hours can be redistributed between weeks while keeping the overall target.*

---

## Progress Tracking & Quality Gates

Completion criteria per week:
1. Complete all lessons in the week's syllabus.
2. Finish the practical assignment and understand the implementation.
3. Pass a short conceptual quiz or checkpoint.
4. Review code on GitHub when a coding deliverable is completed.
5. Update the main curriculum log with completion status and any blockers.

### Milestones

| Milestone | Expected Capability |
|---|---|
| Week 6 | Mathematical and C++ robotics foundations |
| Week 12 | ROS 2 robot simulation and sensor/control integration |
| Week 18 | Perception, mapping, localization and navigation |
| Week 24 | Embodied AI and language-driven task prototype |
| Week 28 | Integrated flagship project, documented and portfolio-ready |
