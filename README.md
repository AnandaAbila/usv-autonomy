# USV Autonomy

Modular ROS 2 autonomy stack for an Unmanned Surface Vehicle (USV), implementing a **Hybrid (Deliberative + Reactive)** control architecture for autonomous maritime navigation, obstacle avoidance, and payload operations.

## System Architecture

```text
[SENSE]          2x Cameras | Microphone | LiDAR L2 | GNSS + IMU
                     │           │            │          │
[PERCEPTION]      YOLO Det.   Audio Det.  LiDAR Clust.  EKF State Est.
                     └───────────┴──────┬─────┴──────────┘
                                        ▼
[COGNITION]                  Mission Behavior Tree (py_trees)
                             ├── task command ──► [GUIDANCE] Gate Waypoint ─► LOS / Pure Pursuit (or A* alt.) ─► PID Path Follower (vel_nav)
                             ├── activate ──────► [CONTROL]  Task Controller: Docking / Station Keeping (vel_task)
                             └── payload cmd ───► [ACTUATION] Payload Bridge ─► STM32 Payload Controller

[REACTIVE GUARD] LiDAR Cluster + EKF ───────────► Reactive Guard: Stop / Avoid (vel_guard)

[ARBITER]        Priority Multiplexer: 1. Guard > 2. Task Control > 3. Path Follower
                 ├── Watchdog & Heartbeat Monitor
                 ├── TX16S RC Manual / Failsafe Override (0% Thrust)
                 └── vel_final ──► MAVROS ──► Pixhawk 6C Flight Controller

[SAFETY & GCS]   Physical Kill Switch ──► Direct Thruster Power Cutoff
                 Dashboard / GCS ◄────── rosbag2 Telemetry + Node Heartbeats
```

### Key Subsystems

* **Sense & Perception:** Multi-sensor fusion combining dual-camera YOLO object detection, acoustic event detection, 2D/3D LiDAR obstacle clustering, and Extended Kalman Filter (EKF) state estimation from GNSS/IMU.
* **Deliberative Cognition (`py_trees`):** Behavior Tree mission executive managing task selection, execution timeouts, and retry logic across mission phases.
* **Guidance & Control:** Dual-mode motion generation featuring waypoint gating with Line-of-Sight (LOS) / Pure Pursuit tracking (plus A* fallback path planning) alongside a dedicated task controller for precision docking and station keeping.
* **Reactive Guard & Arbiter:** Deterministic command multiplexer enforcing strict safety priority (`Guard > Task Control > Path Follower`), continuous node heartbeat/watchdog checks, and immediate RC manual/failsafe override via TX16S.
* **Actuation & Telemetry:** Split hardware interface routing navigation setpoints through MAVROS to a Pixhawk 6C autopilot and auxiliary payload commands to an STM32 controller, backed by a physical thruster power kill-switch and `rosbag2` logging.

## Target Workspace Layout

```text
usv-autonomy/
└── src/
    ├── usv_perception/      # YOLO, audio, LiDAR clustering, and EKF wrappers
    ├── usv_cognition/       # py_trees Behavior Tree mission executive
    ├── usv_guidance/        # Waypoint gating, LOS/Pure Pursuit, and A* planner
    ├── usv_control/         # Path follower PID, task controller, and safety arbiter
    └── usv_bringup/         # Launch files, parameter configs, and simulation setups
```

## Environment & Tech Stack

* **OS & Middleware:** Ubuntu 22.04 LTS, ROS 2 Humble Hawksbill
* **Autonomy & Flight Stack:** `py_trees`, MAVROS, Pixhawk 6C, STM32
* **Simulation & Logging:** Gazebo / RViz2, `rosbag2`
