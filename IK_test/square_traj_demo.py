#!/usr/bin/env python3
"""
Demo Script for 6 DOF Robot Arm IK with Square Trajectory

This script demonstrates:
1. Loading a URDF robot arm
2. Fixing the last 3 joints at specified positions
3. Solving IK using only the first 3 joints with Pink's QP solver
4. Drawing a 0.15m x 0.15m square by cycling through 4 waypoints
"""

import argparse
import time
import yaml
import numpy as np
import pybullet as p

from urdf_loader import URDFLoader
from ik_solver import IKSolver
from waypoint_generator import WaypointGenerator
import csv


class RobotArmDemo:
    """Main demo class integrating all components."""
    
    def __init__(
        self,
        urdf_path: str,
        config_path: str = "config.yaml",
        use_gui: bool = True
    ):
        """
        Initialize the demo.
        
        Args:
            urdf_path: Path to the robot URDF file
            config_path: Path to the configuration file
            use_gui: Whether to use GUI visualization
        """
        # Store use_gui flag
        self.use_gui = use_gui
        
        # Load configuration
        self.config = self._load_config(config_path)
        
        # Initialize URDF loader (PyBullet)
        print("\n" + "="*60)
        print("Step 1: Loading URDF and initializing visualization")
        print("="*60)
        self.loader = URDFLoader(urdf_path, use_gui=use_gui)
        
        # Get end effector frame name
        self.end_effector_frame = self._get_end_effector_frame()
        
        # Setup fixed joint positions
        self.fixed_joint_positions = self._get_fixed_joint_positions()
        
        # Initialize IK solver (Pink)
        print("\n" + "="*60)
        print("Step 2: Initializing IK Solver (Pink with QP)")
        print("="*60)
        self.ik_solver = IKSolver(
            robot=self.loader.pin_robot,
            end_effector_frame=self.end_effector_frame,
            fixed_joint_positions=self.fixed_joint_positions,
            dt=self.config['simulation']['ik_dt']
        )
        
        # Generate waypoints
        print("\n" + "="*60)
        print("Step 3: Generating Square Trajectory Waypoints")
        print("="*60)
        self.waypoint_generator = WaypointGenerator(
            center=np.array(self.config['square']['center']),
            size=self.config['square']['size'],
            plane_normal='y'
        )
        
        # Visualize waypoints in PyBullet
        if use_gui:
            print("\nVisualizing waypoints in PyBullet...")
            self.waypoint_generator.visualize_waypoints(p, color=[1, 0, 0])
            
            print("\nVisualizing joint rotation axes...")
            self.loader.visualize_joint_axes(axis_length=0.15, line_width=4.0)
        
        # Simulation parameters
        self.dt = self.config['simulation']['dt']
        self.waypoint_duration = self.config['simulation']['waypoint_duration']
        
        # State
        self.current_waypoint_idx = 0
        self.time_at_waypoint = 0.0
        
    def _load_config(self, config_path: str) -> dict:
        """Load configuration from YAML file."""
        try:
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)
            print(f"Loaded configuration from {config_path}")
            return config
        except FileNotFoundError:
            print(f"Warning: {config_path} not found, using defaults")
            return {
                'fixed_joints': {
                    'joint_3': 0.0,
                    'joint_4': 0.0,
                    'joint_5': 0.0
                },
                'square': {
                    'size': 0.15,
                    'center': [0.4, 0.0, 0.3]
                },
                'simulation': {
                    'dt': 0.01,
                    'ik_dt': 0.01,
                    'waypoint_duration': 2.0
                }
            }
    
    def _get_end_effector_frame(self) -> str:
        """Get the end effector frame name from the robot model."""
        robot = self.loader.pin_robot
        
        # Try to find a frame with 'ee', 'end_effector', 'tool', or 'tcp' in the name
        for frame in robot.model.frames:
            name_lower = frame.name.lower()
            if any(keyword in name_lower for keyword in ['ee', 'end_effector', 'tool', 'tcp', 'tip']):
                print(f"Found end effector frame: {frame.name}")
                return frame.name
        
        # Otherwise use the last frame
        ee_frame = robot.model.frames[-1].name
        print(f"Using last frame as end effector: {ee_frame}")
        return ee_frame
    
    def _get_fixed_joint_positions(self) -> dict:
        """Get fixed joint positions from config."""
        fixed_joints_config = self.config.get('fixed_joints', {})
        
        # Convert from joint names to indices
        fixed_positions = {}
        for joint_name, position in fixed_joints_config.items():
            # Extract joint index from name (e.g., 'joint_3' -> 3)
            if 'joint_' in joint_name:
                joint_idx = int(joint_name.split('_')[-1])
                fixed_positions[joint_idx] = position
        
        print(f"Fixed joint positions: {fixed_positions}")
        return fixed_positions
    
    def get_current_target_waypoint(self) -> np.ndarray:
        """Get the current target waypoint based on time."""
        return self.waypoint_generator.get_waypoint(self.current_waypoint_idx)
    
    def update_waypoint_if_needed(self, fix=False):
        """Check if it's time to move to the next waypoint."""
        if not fix:
            self.time_at_waypoint += self.dt
        
        if self.time_at_waypoint >= self.waypoint_duration:
            # Move to next waypoint
            self.current_waypoint_idx = (self.current_waypoint_idx + 1) % self.waypoint_generator.len_waypoints()
            self.time_at_waypoint = 0.0
            
            print(f"\n>>> Moving to waypoint {self.current_waypoint_idx}: "
                  f"{self.get_current_target_waypoint()}")
    
    def run(self, max_duration: float = None):
        """
        Run the demo loop.
        
        Args:
            max_duration: Maximum duration in seconds (None for infinite)
        """
        print("\n" + "="*60)
        print("Step 4: Running Demo - Cycling Through Waypoints")
        print("="*60)
        print(f"Configuration:")
        print(f"  Time step: {self.dt} s")
        print(f"  Duration per waypoint: {self.waypoint_duration} s")
        print(f"  Starting at waypoint 0: {self.get_current_target_waypoint()}")
        print(f"\nPress Ctrl+C to stop")
        print("="*60 + "\n")
        
        start_time = time.time()
        iteration = 0
        
        joint_positions_in_degrees = []


        try:

            log_time = time.time()
            while True:
                elapsed = time.time() - start_time

                # Check if max duration reached
                if max_duration is not None:
                    if elapsed >= max_duration:
                        print(f"\nReached max duration of {max_duration}s")
                        break
                
                # Get current target waypoint
                target_position = self.get_current_target_waypoint()
                
                # Solve IK
                velocity = self.ik_solver.solve()
                self.ik_solver.integrate_velocity(velocity)
                
                # Get joint positions from IK solver
                joint_positions = self.ik_solver.get_joint_positions()


                q_in_degrees = np.degrees(joint_positions)
                q_in_degrees = np.round(q_in_degrees, 1)
                
                if time.time() - log_time > self.waypoint_duration:
                    joint_positions_in_degrees.append(q_in_degrees[:3])
                    print("Saved joint positions (degrees):", q_in_degrees[:3])
                    log_time = time.time()

                # print(joint_positions)
                # joint_positions *= 0.0
                # Update PyBullet visualization
                if len(joint_positions) >= len(self.loader.joint_indices):
                    # Extract positions for movable joints
                    movable_positions = joint_positions[:len(self.loader.joint_indices)]
                    self.loader.set_joint_positions(movable_positions)

                
                # Update joint axes visualization
                if self.use_gui and hasattr(self.loader, 'axis_line_ids'):
                    self.loader.update_joint_axes()
                
                # Step simulation
                self.loader.step_simulation()
                
                # Print status periodically
                if iteration % 100 == 0:
                    current_pos, _ = self.ik_solver.get_current_pose()
                    error = np.linalg.norm(current_pos - target_position)
                    print(f"Iteration {iteration:5d} | "
                          f"Waypoint {self.current_waypoint_idx} | "
                          f"Position error: {error:.4f} m | "
                          f"Current: [{current_pos[0]:.3f}, {current_pos[1]:.3f}, {current_pos[2]:.3f}] | "
                          f"Target: [{target_position[0]:.3f}, {target_position[1]:.3f}, {target_position[2]:.3f}]")
                
                # Update waypoint if needed

                if elapsed < 3.0:
                    self.update_waypoint_if_needed(fix=True)
                    log_time = time.time()
                else:
                    self.update_waypoint_if_needed()

                
                # Set new target for next iteration
                self.ik_solver.set_target_pose(self.get_current_target_waypoint())
                
                # Sleep to maintain real-time
                time.sleep(self.dt)
                iteration += 1

            # Save joint positions to CSV
            csv_filename = f"joint_positions_{int(time.time())}.csv"
            with open(csv_filename, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                writer.writerow(['Joint_0', 'Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_5'])
                writer.writerows(joint_positions_in_degrees)
            print(f"Saved joint positions to {csv_filename}")
                    
        except KeyboardInterrupt:
            print("\n\nDemo interrupted by user")
        
        finally:
            print("\n" + "="*60)
            print("Demo Complete")
            print("="*60)
            print(f"Total iterations: {iteration}")
            print(f"Total time: {time.time() - start_time:.2f} s")
            
    def cleanup(self):
        """Cleanup resources."""
        self.loader.disconnect()


def main():
    """Main entry point."""
    parser = argparse.ArgumentParser(
        description="6 DOF Robot Arm IK Demo with Square Trajectory"
    )
    parser.add_argument(
        '--urdf',
        type=str,
        help='Path to the robot URDF file',
        default='/home/user/git/codex_toy/model/qddarm2.urdf'
    )
    parser.add_argument(
        '--config',
        type=str,
        default='config.yaml',
        help='Path to configuration file (default: config.yaml)'
    )
    parser.add_argument(
        '--no-gui',
        action='store_true',
        help='Run without GUI (headless mode)'
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=None,
        help='Maximum duration in seconds (default: infinite)'
    )
    
    args = parser.parse_args()
    
    print("="*60)
    print("6 DOF Robot Arm IK Demo")
    print("Using PyBullet + Pink (QP-based IK)")
    print("="*60)
    
    # Create and run demo
    demo = RobotArmDemo(
        urdf_path=args.urdf,
        config_path=args.config,
        use_gui=not args.no_gui
    )
    
    try:
        demo.run(max_duration=args.duration)
    finally:
        demo.cleanup()


if __name__ == "__main__":
    main()
