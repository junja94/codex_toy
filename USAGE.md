# Quick Start Guide

## Installation

1. Install all dependencies:
```bash
pip install -r requirements.txt
```

This will install:
- `pybullet`: Physics simulation and visualization
- `pin-pink`: QP-based inverse kinematics solver
- `numpy`: Numerical computations
- `pyyaml`: Configuration file parsing
- `qpsolvers`: Quadratic programming solvers
- `loop-rate-limiters`: For maintaining real-time loop rates

## Running the Demo

### With the included example URDF:
```bash
python demo.py --urdf simple_6dof_arm.urdf
```

### With your own URDF:
```bash
python demo.py --urdf path/to/your/robot.urdf
```

### Additional options:
```bash
# Run for a specific duration (e.g., 30 seconds)
python demo.py --urdf simple_6dof_arm.urdf --duration 30

# Run without GUI (headless mode)
python demo.py --urdf simple_6dof_arm.urdf --no-gui

# Use custom config file
python demo.py --urdf simple_6dof_arm.urdf --config my_config.yaml
```

## Configuration

Edit `config.yaml` to customize:

```yaml
# Fixed joint positions for last 3 joints
fixed_joints:
  joint_3: 0.0  # radians
  joint_4: 0.0  # radians
  joint_5: 0.0  # radians

# Square trajectory parameters
square:
  size: 0.15  # meters
  center: [0.4, 0.0, 0.3]  # [x, y, z] in world frame

# Simulation parameters
simulation:
  dt: 0.01  # time step
  ik_dt: 0.01  # IK solver time step
  waypoint_duration: 2.0  # seconds per waypoint
```

## Testing Individual Components

### Test URDF Loader:
```bash
python urdf_loader.py simple_6dof_arm.urdf
```

### Test IK Solver:
```bash
python ik_solver.py simple_6dof_arm.urdf
```

### Test Waypoint Generator:
```bash
python waypoint_generator.py
```

## Expected Behavior

The demo will:
1. Load your URDF file into PyBullet and Pinocchio
2. Initialize the IK solver with the first 3 joints as active
3. Generate 4 waypoints forming a 0.15m × 0.15m square
4. Cycle through waypoints, solving IK to reach each position
5. The last 3 joints remain fixed at configured positions
6. Red spheres in the GUI show the waypoints
7. The robot arm follows a square trajectory

## Troubleshooting

### "No QP solver available"
Install QP solvers:
```bash
pip install qpsolvers[open_source_solvers]
```

### "Could not load URDF into Pinocchio"
Make sure your URDF file:
- Has valid XML syntax
- Contains proper inertial properties
- Uses supported joint types (revolute/prismatic)

### Robot doesn't move smoothly
Adjust in `config.yaml`:
- Decrease `simulation.dt` for finer control
- Increase `waypoint_duration` for slower motion
- Adjust `square.center` if waypoints are unreachable

### IK doesn't converge
- Check that waypoints are within robot's workspace
- Adjust square center position and size
- Verify first 3 joints have sufficient range of motion

## Project Structure

```
arm_test/
├── demo.py                    # Main demo script
├── urdf_loader.py            # PyBullet URDF loader and visualizer
├── ik_solver.py              # Pink-based QP IK solver
├── waypoint_generator.py     # Square trajectory generation
├── config.yaml               # Configuration file
├── requirements.txt          # Python dependencies
├── simple_6dof_arm.urdf     # Example 6 DOF robot
└── README.md                 # Documentation
```

## How It Works

1. **URDF Loading**: The robot model is loaded into both PyBullet (for visualization) and Pinocchio (for IK)

2. **IK Solving**: Pink uses quadratic programming to solve differential inverse kinematics:
   - Minimizes position/orientation errors
   - Respects joint limits
   - Only uses first 3 joints (last 3 are fixed)

3. **Trajectory**: 4 waypoints form a square on a plane parallel to joints 2 and 3:
   ```
   Waypoint 0 (bottom-left) → Waypoint 1 (bottom-right)
                              ↓
   Waypoint 3 (top-left)    ← Waypoint 2 (top-right)
   ```

4. **Control Loop**: At each timestep:
   - Compute IK velocity towards current waypoint
   - Integrate velocity to get new joint positions
   - Update PyBullet visualization
   - Switch waypoints after configured duration

## Further Customization

- Change the plane orientation by modifying `plane_normal` in `waypoint_generator.py`
- Add more waypoints by extending the `WaypointGenerator` class
- Adjust IK task costs in `ik_solver.py` for different behaviors
- Add collision avoidance or additional constraints in the IK solver
