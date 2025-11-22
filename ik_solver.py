#!/usr/bin/env python3
"""
IK Solver using Pink library with QP optimization

This module implements inverse kinematics for a 6 DOF robot arm using only the
first 3 joints, while keeping the last 3 joints fixed at specified positions.
"""

import numpy as np
import pinocchio as pin
import qpsolvers
import pink
from pink import solve_ik
from pink.tasks import FrameTask, PostureTask
from typing import Optional, Dict, List


class IKSolver:
    """
    Inverse kinematics solver using Pink's QP-based approach.
    
    This solver uses only the first 3 DOF of a 6 DOF robot arm for IK,
    keeping the last 3 joints fixed.
    """
    
    def __init__(
        self,
        robot: pin.RobotWrapper,
        end_effector_frame: str,
        fixed_joint_positions: Dict[int, float],
        dt: float = 0.01
    ):
        """
        Initialize the IK solver.
        
        Args:
            robot: Pinocchio robot model
            end_effector_frame: Name of the end effector frame
            fixed_joint_positions: Dictionary mapping joint indices to fixed positions
            dt: Time step for IK integration
        """
        self.robot = robot
        self.end_effector_frame = end_effector_frame
        self.fixed_joint_positions = fixed_joint_positions
        self.dt = dt
        
        # Determine active joints (first 3) and fixed joints (last 3)
        self.num_joints = robot.nv  # Number of velocity dimensions
        self.active_joints = list(range(3))  # First 3 joints
        self.fixed_joints = list(range(3, min(6, self.num_joints)))  # Last 3 joints
        
        # Initialize configuration
        self.configuration = pink.Configuration(robot.model, robot.data, robot.q0)
        
        # Apply fixed joint positions
        self._apply_fixed_joints()
        
        # Setup tasks
        self.tasks = self._setup_tasks()
        
        # Select QP solver (prefer daqp if available, otherwise use first available)
        self.solver = self._select_solver()
        
        print(f"IK Solver initialized")
        print(f"  End effector frame: {end_effector_frame}")
        print(f"  Active joints: {self.active_joints}")
        print(f"  Fixed joints: {self.fixed_joints}")
        print(f"  QP solver: {self.solver}")
        
    def _apply_fixed_joints(self):
        """Apply fixed joint positions to the configuration."""
        q = self.configuration.q.copy()
        
        # Set fixed joint positions
        for joint_idx, position in self.fixed_joint_positions.items():
            if joint_idx < len(q):
                q[joint_idx] = position
                
        self.configuration.q = q
        pin.forwardKinematics(self.robot.model, self.robot.data, q)
        pin.updateFramePlacements(self.robot.model, self.robot.data)
        
    def _setup_tasks(self) -> Dict[str, pink.Task]:
        """
        Setup IK tasks (end effector position/orientation + posture).
        
        Returns:
            Dictionary of tasks
        """
        tasks = {
            "end_effector": FrameTask(
                self.end_effector_frame,
                position_cost=1.0,  # [cost] / [m]
                orientation_cost=0.1,  # [cost] / [rad] - lower priority for orientation
            ),
            "posture": PostureTask(
                cost=1e-3,  # [cost] / [rad] - regularization
            ),
        }
        
        # Initialize posture task with current configuration
        tasks["posture"].set_target(self.configuration.q)
        
        # Initialize end effector task with current pose
        tasks["end_effector"].set_target_from_configuration(self.configuration)
        
        return tasks
    
    def _select_solver(self) -> str:
        """Select the best available QP solver."""
        available = qpsolvers.available_solvers
        
        # Preference order
        preferred = ["daqp", "quadprog", "osqp", "proxqp"]
        
        for solver in preferred:
            if solver in available:
                return solver
                
        # Fallback to first available
        if available:
            return available[0]
        else:
            raise RuntimeError("No QP solver available. Install with: pip install qpsolvers[open_source_solvers]")
    
    def set_target_pose(
        self,
        position: np.ndarray,
        orientation: Optional[np.ndarray] = None
    ):
        """
        Set the target pose for the end effector.
        
        Args:
            position: Target position [x, y, z] in world frame
            orientation: Optional target orientation as quaternion [x, y, z, w] or rotation matrix
        """
        # Get current transform
        transform = self.configuration.get_transform_frame_to_world(
            self.end_effector_frame
        )
        
        # Update position
        transform.translation = position
        
        # Update orientation if provided
        if orientation is not None:
            if orientation.shape == (4,):
                # Quaternion [x, y, z, w]
                transform.rotation = pin.Quaternion(
                    orientation[3], orientation[0], orientation[1], orientation[2]
                ).toRotationMatrix()
            elif orientation.shape == (3, 3):
                # Rotation matrix
                transform.rotation = orientation
            else:
                raise ValueError(f"Invalid orientation shape: {orientation.shape}")
        
        # Set target
        self.tasks["end_effector"].set_target(transform)
    
    def solve(self) -> np.ndarray:
        """
        Solve IK and return joint velocities.
        
        Returns:
            Joint velocities for all joints (active + fixed)
        """
        # Solve IK using Pink
        velocity = solve_ik(
            self.configuration,
            self.tasks.values(),
            self.dt,
            solver=self.solver
        )
        
        # Zero out velocities for fixed joints
        velocity_constrained = velocity.copy()
        for joint_idx in self.fixed_joints:
            if joint_idx < len(velocity_constrained):
                velocity_constrained[joint_idx] = 0.0
        
        return velocity_constrained
    
    def integrate_velocity(self, velocity: np.ndarray):
        """
        Integrate velocity into configuration.
        
        Args:
            velocity: Joint velocities
        """
        self.configuration.integrate_inplace(velocity, self.dt)
        
        # Re-apply fixed joint constraints
        q = self.configuration.q.copy()
        for joint_idx, position in self.fixed_joint_positions.items():
            if joint_idx < len(q):
                q[joint_idx] = position
        self.configuration.q = q
        
        # Update Pinocchio data
        pin.forwardKinematics(self.robot.model, self.robot.data, q)
        pin.updateFramePlacements(self.robot.model, self.robot.data)
    
    def get_current_pose(self) -> tuple:
        """
        Get current end effector pose.
        
        Returns:
            Tuple of (position, rotation_matrix)
        """
        transform = self.configuration.get_transform_frame_to_world(
            self.end_effector_frame
        )
        return transform.translation, transform.rotation
    
    def get_joint_positions(self) -> np.ndarray:
        """
        Get current joint positions.
        
        Returns:
            Joint position array
        """
        return self.configuration.q.copy()
    
    def step_to_target(
        self,
        target_position: np.ndarray,
        target_orientation: Optional[np.ndarray] = None,
        num_iterations: int = 1
    ) -> np.ndarray:
        """
        Perform IK iterations to move towards target.
        
        Args:
            target_position: Target position [x, y, z]
            target_orientation: Optional target orientation
            num_iterations: Number of IK iterations to perform
            
        Returns:
            Current joint positions after iterations
        """
        # Set target
        self.set_target_pose(target_position, target_orientation)
        
        # Iterate
        for _ in range(num_iterations):
            velocity = self.solve()
            self.integrate_velocity(velocity)
        
        return self.get_joint_positions()
    
    def get_position_error(self, target_position: np.ndarray) -> float:
        """
        Calculate position error to target.
        
        Args:
            target_position: Target position [x, y, z]
            
        Returns:
            Euclidean distance to target
        """
        current_pos, _ = self.get_current_pose()
        return np.linalg.norm(target_position - current_pos)


if __name__ == "__main__":
    import sys
    
    if len(sys.argv) < 2:
        print("Usage: python ik_solver.py <path_to_urdf>")
        print("\nThis script tests the IK solver with a simple target.")
        sys.exit(1)
    
    urdf_path = sys.argv[1]
    
    # Load robot
    print("Loading robot...")
    robot = pin.RobotWrapper.BuildFromURDF(
        filename=urdf_path,
        package_dirs=["."],
        root_joint=None
    )
    
    # Print available frames
    print("\nAvailable frames:")
    for i, frame in enumerate(robot.model.frames):
        print(f"  {i}: {frame.name}")
    
    # Get end effector frame (typically last frame)
    ee_frame_name = robot.model.frames[-1].name
    print(f"\nUsing end effector frame: {ee_frame_name}")
    
    # Setup fixed joints (joints 3, 4, 5 at zero)
    fixed_joints = {3: 0.0, 4: 0.0, 5: 0.0}
    
    # Create solver
    solver = IKSolver(robot, ee_frame_name, fixed_joints)
    
    # Test with a simple target
    print("\nTesting IK solver...")
    target_pos = np.array([0.3, 0.1, 0.4])
    print(f"Target position: {target_pos}")
    
    # Solve
    for i in range(50):
        joint_pos = solver.step_to_target(target_pos)
        error = solver.get_position_error(target_pos)
        
        if i % 10 == 0:
            print(f"  Iteration {i}: error = {error:.6f} m")
            print(f"    Joint positions: {joint_pos[:6]}")
    
    print("\nIK solver test complete!")
