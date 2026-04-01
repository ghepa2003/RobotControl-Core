# RobotControl-Core

# RobotControl-Core

A modular C++ library for robot kinematics and control, designed for high-performance motion planning.

## Features
- **Forward Kinematics**: Support for N-DOF articulated manipulators.
- **Robust Inverse Kinematics**: Implemented using **Damped Least Squares (DLS)** to handle singularities.
- **Numerical Jacobian**: Real-time computation of task-space velocity mappings.
- **Eigen-integrated**: Optimized for linear algebra operations.

## Architecture
- `include/`: Header-only kinematics engine.
- `src/`: Testing and implementation examples.
- `docs/`: Technical documentation and Kinematic diagrams.

## Requirements
- Ubuntu 22.04 (WSL2 supported)
- Eigen3 library
- CMake 3.10+

## Getting Started
```bash
mkdir build && cd build
cmake ..
make
./test_kinematics
