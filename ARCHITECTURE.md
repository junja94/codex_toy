# Project Architecture Diagram

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         USER INPUT                               │
│  python demo.py --urdf <path> [--config <path>] [options]       │
└────────────────────────────┬────────────────────────────────────┘
                             │
                             ▼
┌─────────────────────────────────────────────────────────────────┐
│                      DEMO.PY (Main)                              │
│  • Parse arguments                                               │
│  • Load configuration (config.yaml)                              │
│  • Initialize components                                         │
│  • Run control loop                                              │
└──────┬──────────────┬──────────────┬─────────────┬──────────────┘
       │              │              │             │
       │              │              │             │
       ▼              ▼              ▼             ▼
┌────────────┐ ┌───────────┐ ┌──────────┐ ┌────────────────┐
│  URDF      │ │    IK     │ │ WAYPOINT │ │  CONFIG.YAML   │
│  LOADER    │ │  SOLVER   │ │GENERATOR │ │                │
│            │ │           │ │          │ │ • fixed_joints │
│ • PyBullet │ │ • Pink    │ │ • Square │ │ • square       │
│ • Pinocchio│ │ • QP-based│ │ • 4 pts  │ │ • simulation   │
└────────────┘ └───────────┘ └──────────┘ └────────────────┘
       │              │              │
       │              │              │
       └──────────────┴──────────────┘
                      │
                      ▼
           ┌────────────────────┐
           │   VISUALIZATION     │
           │                     │
           │  • PyBullet GUI     │
           │  • Robot arm        │
           │  • Waypoint markers │
           │  • Trajectory lines │
           └────────────────────┘
```

## Component Interactions

```
┌──────────────┐
│ urdf_loader  │
│  .py         │◄───────────────────────┐
└──────┬───────┘                        │
       │                                │
       │ Provides:                      │
       │ • robot_id (PyBullet)          │
       │ • pin_robot (Pinocchio)        │
       │ • joint_indices                │
       │                                │
       ▼                                │
┌──────────────┐                        │
│ ik_solver    │                        │
│  .py         │                        │
└──────┬───────┘                        │
       │                                │
       │ Uses:                          │
       │ • Pink library                 │
       │ • Pinocchio robot              │
       │ • QP solver (daqp/quadprog)    │
       │                                │
       │ Outputs:                       │
       │ • joint_velocities             │
       │ • joint_positions              │
       │                                │
       ▼                                │
┌──────────────────┐                    │
│ waypoint_        │                    │
│ generator.py     │                    │
└──────┬───────────┘                    │
       │                                │
       │ Provides:                      │
       │ • 4 waypoint positions         │
       │ • visualization                │
       │                                │
       ▼                                │
┌──────────────────┐                    │
│ demo.py          │────────────────────┘
│                  │
│ Control Loop:    │
│ 1. Get waypoint  │
│ 2. Solve IK      │
│ 3. Update viz    │
│ 4. Next waypoint │
└──────────────────┘
```

## Data Flow

```
                   ┌──────────────┐
                   │ URDF File    │
                   │  (input)     │
                   └──────┬───────┘
                          │
        ┌─────────────────┴─────────────────┐
        │                                   │
        ▼                                   ▼
┌──────────────┐                   ┌──────────────┐
│  PyBullet    │                   │  Pinocchio   │
│  (Visual)    │                   │  (Kinematics)│
└──────────────┘                   └───────┬──────┘
        │                                  │
        │                                  ▼
        │                          ┌──────────────┐
        │                          │ Pink IK      │
        │                          │  Solver      │
        │                          └───────┬──────┘
        │                                  │
        │         Joint                    │ Joint
        │        Positions                 │ Velocities
        │            ┌─────────────────────┘
        │            │
        │            ▼
        │    ┌──────────────┐
        │    │ Integration  │
        │    └──────┬───────┘
        │           │
        │           │ New Joint Positions
        └───────────┼─────────────┐
                    │             │
                    ▼             ▼
            ┌──────────────┐  ┌──────────────┐
            │ PyBullet     │  │ Pink Config  │
            │ Visualization│  │ Update       │
            └──────────────┘  └──────────────┘
                    │
                    ▼
            ┌──────────────┐
            │ User Sees    │
            │ Robot Moving │
            └──────────────┘
```

## Configuration Flow

```
┌────────────────┐
│ config.yaml    │
└────────┬───────┘
         │
         ├──► fixed_joints:
         │    • joint_3: 0.0  ──────────┐
         │    • joint_4: 0.0            │
         │    • joint_5: 0.0            │
         │                              │
         ├──► square:                   │
         │    • size: 0.15              │
         │    • center: [x,y,z] ────────┼────────┐
         │                              │        │
         └──► simulation:               │        │
              • dt: 0.01                │        │
              • waypoint_duration: 2.0  │        │
                                        │        │
                        ┌───────────────┘        │
                        ▼                        ▼
                 ┌─────────────┐        ┌──────────────┐
                 │ IK Solver   │        │ Waypoint     │
                 │             │        │ Generator    │
                 │ Fixes joints│        │              │
                 │ 3, 4, 5     │        │ Creates      │
                 │             │        │ square at    │
                 │ Only uses   │        │ center       │
                 │ joints 0,1,2│        │ with size    │
                 └─────────────┘        └──────────────┘
```

## Waypoint Cycling

```
Time: 0s              2s              4s              6s              8s
      │               │               │               │               │
      ▼               ▼               ▼               ▼               ▼
   ┌─────┐         ┌─────┐         ┌─────┐         ┌─────┐         ┌─────┐
   │  0  │────────►│  1  │────────►│  2  │────────►│  3  │────────►│  0  │
   └─────┘         └─────┘         └─────┘         └─────┘         └─────┘
  (BL corner)     (BR corner)     (TR corner)     (TL corner)     (repeat)

  Square Layout (top view):

           Y
           ▲
           │
      3 ───┼─── 2
      │    │    │
      │    │    │
  ────┼────┼────┼────► X
      │    │    │
      │    │    │
      0 ───┴─── 1

  Z axis: perpendicular (parallel to joints 2 & 3 rotation axes)
```

## Joint Configuration

```
Robot Arm (6 DOF):

         End Effector
              ●
              │ Joint 6 (FIXED at config value)
              │
         ┌────┴────┐
         │ Link 6  │
         └────┬────┘
              │ Joint 5 (FIXED at config value)
              │
         ┌────┴────┐
         │ Link 5  │
         └────┬────┘
              │ Joint 4 (FIXED at config value)
              │
    ┌─────────┴─────────┐
    │      Link 4       │
    └─────────┬─────────┘
              │ Joint 3 (ACTIVE - IK controlled)
              │
    ┌─────────┴─────────┐
    │      Link 3       │
    └─────────┬─────────┘
              │ Joint 2 (ACTIVE - IK controlled)
              │
    ┌─────────┴─────────┐
    │      Link 2       │
    └─────────┬─────────┘
              │ Joint 1 (ACTIVE - IK controlled)
              │
         ┌────┴────┐
         │ Link 1  │
         └────┬────┘
              │ Joint 0 (Base)
              │
      ═════════════════
           Base

  IK Solver: Controls Joints 0, 1, 2
  Fixed:     Joints 3, 4, 5 (from config.yaml)
```

## Pink IK QP Formulation

```
Input:
  • Current configuration q
  • Target end-effector pose
  • Joint limits
  • Task weights

                │
                ▼
    ┌────────────────────────┐
    │  Compute Task Errors   │
    │  e = target - current  │
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Compute Jacobian      │
    │  J = ∂e/∂q             │
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Formulate QP:         │
    │  min ||J·v + α·e||²    │
    │  s.t. v_min ≤ v ≤ v_max│
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Solve QP              │
    │  (daqp/quadprog/osqp)  │
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Joint Velocities v    │
    │  (only first 3 DOF)    │
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Integrate:            │
    │  q_new = q + v·dt      │
    └───────────┬────────────┘
                │
                ▼
    ┌────────────────────────┐
    │  Fix joints 3,4,5      │
    │  Apply constraints     │
    └───────────┬────────────┘
                │
                ▼
           Output: q_new
```

## File Dependencies

```
demo.py
  ├── imports urdf_loader
  ├── imports ik_solver
  ├── imports waypoint_generator
  └── reads config.yaml

urdf_loader.py
  ├── uses pybullet
  └── uses pinocchio

ik_solver.py
  ├── uses pinocchio
  ├── uses pink
  └── uses qpsolvers

waypoint_generator.py
  ├── uses numpy
  └── uses pybullet (optional, for viz)

test_setup.py
  └── verifies all imports
```

## Execution Flow Timeline

```
Time │ Action
─────┼──────────────────────────────────────────────────
 0.0 │ Parse command-line arguments
 0.1 │ Load config.yaml
 0.2 │ Initialize PyBullet (GUI)
 0.3 │ Load URDF into PyBullet
 0.4 │ Load URDF into Pinocchio
 0.5 │ Create IK solver (Pink)
 0.6 │ Generate waypoints (square)
 0.7 │ Visualize waypoints
 0.8 │ Start control loop
     │
Loop:│
 t   │ • Get current waypoint target
 t+dt│ • Solve IK (Pink QP)
 t+2dt│• Integrate velocity
 t+3dt│• Update PyBullet viz
 t+4dt│• Check waypoint timer
     │ • Repeat
     │
     │ Every 2.0s: Switch to next waypoint
     │ Forever: Cycle through 0→1→2→3→0...
```

This visual documentation helps understand how all components interact!
