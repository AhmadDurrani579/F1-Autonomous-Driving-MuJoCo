# Autonomous Formula 1 Racing — MuJoCo

A native C++20 autonomous Formula 1 racing simulation,
integrating vehicle dynamics, optimal control and
high-speed trajectory tracking with MuJoCo Studio.

## Implemented Features

- Custom Formula 1 vehicle and racing circuit.
- Pure Pursuit controller.
- Kinematic Model Predictive Control (MPC).
- Dynamic Model Predictive Control (NMPC).
- Dynamic bicycle model with lateral and yaw dynamics.
- Calibrated second-order steering actuator model.
- Curvature-aware racing speed planning.
- Acceleration and steering constraints.
- CasADi and IPOPT nonlinear optimization.
- Runtime controller selection.
- Adjustable target speed.
- Real-time telemetry and lap tracking.
- 100 Hz vehicle diagnostics.

## Performance Milestones

| Metric | Result |
|---|---:|
| Maximum tested speed | 96.74 km/h |
| Operational target | Approximately 90 km/h |
| Standalone solver speedup | Approximately 31x |
| MPC prediction horizon | 10 steps |
| MPC control frequency | 10 Hz |
| Physics frequency | 500 Hz |
| Longitudinal acceleration limit | +/-3 m/s² |
| Lateral planning limit | 8 m/s² |

## Technology Stack

- C++20
- MuJoCo / MuJoCo Studio
- CasADi
- IPOPT
- CMake
- ImGui
- Python for offline calibration and analysis

## Project Structure

- src/controllers/ - Autonomous driving controllers
- src/models/ - Vehicle dynamics and actuator models
- src/integration/ - MuJoCo Studio integration
- src/simulation/ - Simulation interfaces
- src/rendering/ - Visualization
- src/telemetry/ - Lap tracking and telemetry
- models/ - Vehicle and environment definitions
- assets/ - Vehicle and track assets
- tracks/ - Racing-line waypoints
- tests/ - Validation and regression tests
- scripts/ - Calibration and analysis
- tools/ - Track generation utilities
- patches/ - External MuJoCo Studio integration

## Build Environment

Currently developed and tested on Apple Silicon macOS.

Dependencies:

- MuJoCo framework and MuJoCo Studio source
- CasADi C++ with IPOPT
- CMake
- GLFW

The Studio integration patch and corresponding MuJoCo
source commit are stored in patches/.

The current Studio patch expects the F1-MuJoCo and
mujoco-source repositories to be sibling directories.

Launch the simulation from the F1-MuJoCo project root
to resolve relative racing-line paths correctly.

## Known Limitations

- Mechanical suspension is not yet implemented.
- Intermittent tyre contact interruptions remain.
- Aerodynamic drag and downforce require further validation.
- Vehicle state currently uses simulator ground truth.
- Full cross-platform build support is not yet implemented.
- The speed target is not a guaranteed hard speed limit.

## Development Roadmap

- [x] Formula 1 vehicle modelling
- [x] Custom racing circuit
- [x] Pure Pursuit
- [x] Kinematic MPC
- [x] Dynamic MPC
- [x] Steering actuator calibration
- [x] Nonlinear solver optimization
- [x] Approximately 90 km/h autonomous racing
- [ ] RGB camera integration
- [ ] LiDAR integration
- [ ] IMU integration
- [ ] Wheel odometry
- [ ] Sensor fusion and localization
- [ ] Object detection and tracking
- [ ] Dynamic obstacle avoidance
- [ ] Model Predictive Contouring Control (MPCC)
- [ ] Autonomous overtaking
- [ ] Multi-car autonomous racing
- [ ] Suspension and aerodynamic improvements
