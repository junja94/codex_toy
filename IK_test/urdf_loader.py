#!/usr/bin/env python3
"""
URDF Loader and Visualizer using PyBullet

This module provides functionality to load a URDF robot model and visualize it
in PyBullet simulation environment.
"""

import pybullet as p
import pybullet_data
import pinocchio as pin
import numpy as np
from typing import Optional, Tuple


class URDFLoader:
    """Load and manage a robot URDF in PyBullet and Pinocchio."""
    
    def __init__(self, urdf_path: str, use_gui: bool = True):
        """
        Initialize the URDF loader.
        
        Args:
            urdf_path: Path to the URDF file
            use_gui: Whether to use GUI visualization (True) or headless (False)
        """
        self.urdf_path = urdf_path
        self.use_gui = use_gui
        self.robot_id = None
        self.num_joints = 0
        self.joint_indices = []
        self.joint_names = []
        
        # For Pinocchio
        self.pin_robot = None
        
        # For visualization
        self.axis_line_ids = []
        self.axis_text_ids = []
        
        # Initialize PyBullet
        self._init_pybullet()
        
        # Load URDF into PyBullet
        self._load_urdf_pybullet()
        
        # Load URDF into Pinocchio
        self._load_urdf_pinocchio()
        
    def _init_pybullet(self):
        """Initialize PyBullet physics engine."""
        if self.use_gui:
            self.physics_client = p.connect(p.GUI)
        else:
            self.physics_client = p.connect(p.DIRECT)
            
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        
        # Load ground plane
        p.loadURDF("plane.urdf")
        
        # Set camera
        p.resetDebugVisualizerCamera(
            cameraDistance=1.5,
            cameraYaw=45,
            cameraPitch=-30,
            cameraTargetPosition=[0, 0, 0.5]
        )
        
    def _load_urdf_pybullet(self):
        """Load URDF into PyBullet."""
        # Load robot at origin
        self.robot_id = p.loadURDF(
            self.urdf_path,
            basePosition=[0, 0, 0],
            baseOrientation=[0, 0, 0, 1],
            useFixedBase=True
        )
        
        # Get joint information
        self.num_joints = p.getNumJoints(self.robot_id)
        
        # Filter out fixed joints and collect movable joints
        for i in range(self.num_joints):
            joint_info = p.getJointInfo(self.robot_id, i)
            joint_type = joint_info[2]
            
            # Only consider revolute and prismatic joints
            if joint_type in [p.JOINT_REVOLUTE, p.JOINT_PRISMATIC]:
                self.joint_indices.append(i)
                self.joint_names.append(joint_info[1].decode('utf-8'))
                
        print(f"Loaded URDF: {self.urdf_path}")
        print(f"Total joints: {self.num_joints}")
        print(f"Movable joints: {len(self.joint_indices)}")
        print(f"Joint names: {self.joint_names}")
        
    def _load_urdf_pinocchio(self):
        """Load URDF into Pinocchio for IK."""
        try:
            self.pin_robot = pin.RobotWrapper.BuildFromURDF(
                filename=self.urdf_path,
                package_dirs=["."],
                root_joint=None
            )
            print(f"Loaded URDF into Pinocchio successfully")
        except Exception as e:
            print(f"Warning: Could not load URDF into Pinocchio: {e}")
            self.pin_robot = None
            
    def set_joint_positions(self, joint_positions: np.ndarray):
        """
        Set joint positions in PyBullet.
        
        Args:
            joint_positions: Array of joint positions (must match number of movable joints)
        """
        if len(joint_positions) != len(self.joint_indices):
            raise ValueError(
                f"Expected {len(self.joint_indices)} joint positions, "
                f"got {len(joint_positions)}"
            )
            
        for i, joint_idx in enumerate(self.joint_indices):
            p.resetJointState(self.robot_id, joint_idx, joint_positions[i])
            
    def get_joint_positions(self) -> np.ndarray:
        """
        Get current joint positions from PyBullet.
        
        Returns:
            Array of current joint positions
        """
        positions = []
        for joint_idx in self.joint_indices:
            joint_state = p.getJointState(self.robot_id, joint_idx)
            positions.append(joint_state[0])
        return np.array(positions)
    
    def get_end_effector_pose(self, end_effector_link_index: int = -1) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get end effector position and orientation.
        
        Args:
            end_effector_link_index: Link index for end effector (-1 for last link)
            
        Returns:
            Tuple of (position, orientation_quaternion)
        """
        if end_effector_link_index == -1:
            end_effector_link_index = self.num_joints - 1
            
        link_state = p.getLinkState(self.robot_id, end_effector_link_index)
        position = np.array(link_state[4])  # World position
        orientation = np.array(link_state[5])  # World orientation (quaternion)
        
        return position, orientation
    
    def step_simulation(self):
        """Step the PyBullet simulation."""
        p.stepSimulation()
        
    def disconnect(self):
        """Disconnect from PyBullet."""
        p.disconnect()
        
    def get_joint_limits(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get joint position limits.
        
        Returns:
            Tuple of (lower_limits, upper_limits)
        """
        lower_limits = []
        upper_limits = []
        
        for joint_idx in self.joint_indices:
            joint_info = p.getJointInfo(self.robot_id, joint_idx)
            lower_limits.append(joint_info[8])
            upper_limits.append(joint_info[9])
            
        return np.array(lower_limits), np.array(upper_limits)
    
    def visualize_joint_axes(self, axis_length: float = 0.1, line_width: float = 3.0):
        """
        Initialize visualization of rotation axes for all joints.
        Call update_joint_axes() to update them as the robot moves.
        
        Args:
            axis_length: Length of the axis visualization line (meters)
            line_width: Width of the debug lines
        """
        self.axis_length = axis_length
        self.axis_line_width = line_width
        
        # Initialize with placeholder IDs
        self.axis_line_ids = [-1] * len(self.joint_indices)
        
        print(f"  Initialized axis visualization for {len(self.joint_indices)} joints")
        
        # Do first update
        self.update_joint_axes()
    
    def update_joint_axes(self):
        """
        Update joint axis visualization to reflect current robot pose.
        Call this in your main loop to see axes move with the robot.
        """
        if not hasattr(self, 'axis_length'):
            return  # Not initialized
        
        # Color based on joint index (rainbow pattern)
        colors = [
            [1, 0, 0],  # Red
            [0, 1, 0],  # Green
            [0, 0, 1],  # Blue
            [1, 1, 0],  # Yellow
            [1, 0, 1],  # Magenta
            [0, 1, 1],  # Cyan
        ]
        
        for i, joint_idx in enumerate(self.joint_indices):
            if i == 0:
                continue  # Skip base joint
            joint_info = p.getJointInfo(self.robot_id, joint_idx)
            joint_axis = joint_info[13]  # Joint axis in parent frame
            parent_frame_pos = joint_info[14]  # Joint position in parent frame
            
            # Get parent link state
            if joint_idx > 0:
                parent_link_state = p.getLinkState(self.robot_id, joint_idx - 1)
                parent_pos = parent_link_state[4]
                parent_orn = parent_link_state[5]
            else:
                # Base link
                base_pos, base_orn = p.getBasePositionAndOrientation(self.robot_id)
                parent_pos = base_pos
                parent_orn = base_orn
            
            # Transform joint axis to world frame
            parent_rot_matrix = p.getMatrixFromQuaternion(parent_orn)
            axis_world = [
                parent_rot_matrix[0] * joint_axis[0] + parent_rot_matrix[1] * joint_axis[1] + parent_rot_matrix[2] * joint_axis[2],
                parent_rot_matrix[3] * joint_axis[0] + parent_rot_matrix[4] * joint_axis[1] + parent_rot_matrix[5] * joint_axis[2],
                parent_rot_matrix[6] * joint_axis[0] + parent_rot_matrix[7] * joint_axis[1] + parent_rot_matrix[8] * joint_axis[2]
            ]
            
            # Calculate joint position in world frame
            joint_pos_world = [
                parent_pos[0] + parent_rot_matrix[0] * parent_frame_pos[0] + parent_rot_matrix[1] * parent_frame_pos[1] + parent_rot_matrix[2] * parent_frame_pos[2],
                parent_pos[1] + parent_rot_matrix[3] * parent_frame_pos[0] + parent_rot_matrix[4] * parent_frame_pos[1] + parent_rot_matrix[5] * parent_frame_pos[2],
                parent_pos[2] + parent_rot_matrix[6] * parent_frame_pos[0] + parent_rot_matrix[7] * parent_frame_pos[1] + parent_rot_matrix[8] * parent_frame_pos[2]
            ]
            
            # Draw axis line
            axis_end = [
                joint_pos_world[0] + axis_world[0] * self.axis_length,
                joint_pos_world[1] + axis_world[1] * self.axis_length,
                joint_pos_world[2] + axis_world[2] * self.axis_length
            ]

            if i ==1:
                parent_link_name = joint_info[12].decode('utf-8')
                # print(f"Parent link name: {parent_link_name}")
                # print(joint_axis)
                # print(joint_pos_world)
                # print(axis_end)
            
            color = colors[i % len(colors)]
            
            # Replace old line efficiently
            self.axis_line_ids[i] = p.addUserDebugLine(
                lineFromXYZ=joint_pos_world,
                lineToXYZ=axis_end,
                lineColorRGB=color,
                lineWidth=self.axis_line_width,
                replaceItemUniqueId=self.axis_line_ids[i]
            )


if __name__ == "__main__":
    import sys
    import time
    
    if len(sys.argv) < 2:
        print("Usage: python urdf_loader.py <path_to_urdf>")
        sys.exit(1)
        
    urdf_path = sys.argv[1]
    
    # Test the loader
    loader = URDFLoader(urdf_path, use_gui=True)
    
    print("\nTesting visualization...")
    print("The robot should be visible in the PyBullet GUI window.")
    print("Press Ctrl+C to exit.")
    
    try:
        # Get joint limits
        lower, upper = loader.get_joint_limits()
        print(f"\nJoint limits:")
        for i, (l, u) in enumerate(zip(lower, upper)):
            print(f"  Joint {i}: [{l:.3f}, {u:.3f}]")
        
        # Simple animation - move joints
        t = 0
        while True:
            # Oscillate joints
            joint_pos = np.sin(t + np.arange(len(loader.joint_indices))) * 0.0
            # joint_pos[1] = 1.0
            loader.set_joint_positions(joint_pos)
            loader.step_simulation()
            loader.visualize_joint_axes(axis_length=0.15, line_width=10.0)
            
            time.sleep(0.01)
            t += 0.05
            
    except KeyboardInterrupt:
        print("\nShutting down...")
        loader.disconnect()
