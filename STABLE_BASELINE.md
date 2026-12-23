# Firefighting UAV Competition - Stable Backup Baseline

Status: Historical competition snapshot. See [README.md](README.md) for current setup and operation.

Validated capabilities:
- One-command simulation startup
- Reset-to-ready workflow
- PX4 SITL + Gazebo Harmonic
- x500_mid360 simulation model
- ROS 2 Jazzy bridge
- Mid360-equivalent point cloud
- EGO planner integration
- PX4 Offboard control
- Stable autonomous takeoff and hover
- TAKEOFF_LOCAL coordinate system
- YAML-defined waypoint mission
- RViz pre-flight route preview
- Multi-waypoint autonomous flight
- Return-to-home
- Automatic landing
- Mission abort
- Full preset mission successfully flight-tested

Stable fallback strategy:
Fixed waypoint mission without active obstacle avoidance.

Main development direction:
Mid360 -> mapping -> EGO online planning -> PX4 trajectory following.

Snapshot date:
2026-09-21
