#!/usr/bin/env python3
"""
Waypoint Generator for Square Trajectory

This module generates waypoints for a square trajectory on a plane parallel
to the rotation axes of the 2nd and 3rd joints of the robot arm.
"""

import numpy as np
from typing import List, Tuple


class WaypointGenerator:
    """
    Generate waypoints for a square trajectory.
    
    The square is drawn on a plane where the Z direction is parallel to the
    rotation axes of the 2nd and 3rd joints (typically the X-Z plane in the
    world frame for a typical robot arm configuration).
    """
    
    def __init__(
        self,
        center: np.ndarray,
        size: float,
        plane_normal: str = "y"
    ):
        """
        Initialize the waypoint generator.
        
        Args:
            center: Center position of the square [x, y, z] in world frame
            size: Side length of the square in meters
            plane_normal: Normal direction of the plane ("x", "y", or "z")
                         Default "y" means the square is in the X-Z plane
        """
        self.center = np.array(center)
        self.size = size
        self.plane_normal = plane_normal.lower()
        
        # Generate waypoints
        self.waypoints = self._generate_square_waypoints()
        
        print(f"Waypoint Generator initialized")
        print(f"  Center: {self.center}")
        print(f"  Size: {self.size} m")
        print(f"  Plane normal: {self.plane_normal}")
        print(f"  Number of waypoints: {len(self.waypoints)}")
        
    def _generate_square_waypoints(self) -> List[np.ndarray]:
        """
        Generate 4 corner waypoints of the square.
        
        Returns:
            List of 4 waypoint positions
        """
        half_size = self.size / 2.0
        waypoints = []
        
        if self.plane_normal == "y":
            # Square in X-Z plane (Y is constant)
            # Corners: bottom-left, bottom-right, top-right, top-left
            offsets = [
                np.array([-half_size, 0, -half_size]),  # Bottom-left
                np.array([half_size, 0, -half_size]),   # Bottom-right
                np.array([half_size, 0, half_size]),    # Top-right
                np.array([-half_size, 0, half_size]),   # Top-left
            ]

            # Interpolate 5 times between each offset
            interpolated_offsets = []
            for i in range(len(offsets)):
                start = offsets[i]
                end = offsets[(i + 1) % len(offsets)]
                for t in np.linspace(0, 1, 5, endpoint=False):
                    interpolated_offsets.append((1 - t) * start + t * end)
            offsets = interpolated_offsets
        elif self.plane_normal == "x":
            # Square in Y-Z plane (X is constant)
            offsets = [
                np.array([0, -half_size, -half_size]),  # Bottom-left
                np.array([0, half_size, -half_size]),   # Bottom-right
                np.array([0, half_size, half_size]),    # Top-right
                np.array([0, -half_size, half_size]),   # Top-left
            ]
        elif self.plane_normal == "z":
            # Square in X-Y plane (Z is constant)
            offsets = [
                np.array([-half_size, -half_size, 0]),  # Bottom-left
                np.array([half_size, -half_size, 0]),   # Bottom-right
                np.array([half_size, half_size, 0]),    # Top-right
                np.array([-half_size, half_size, 0]),   # Top-left
            ]
        else:
            raise ValueError(f"Invalid plane normal: {self.plane_normal}")
        
        # Add offsets to center
        for offset in offsets:
            waypoints.append(self.center + offset)
        
        return waypoints
    
    def get_waypoints(self) -> List[np.ndarray]:
        """
        Get the list of waypoints.
        
        Returns:
            List of waypoint positions [x, y, z]
        """
        return self.waypoints
    
    def get_waypoint(self, index: int) -> np.ndarray:
        """
        Get a specific waypoint by index.
        
        Args:
            index: Waypoint index (0-3 for square corners)
            
        Returns:
            Waypoint position [x, y, z]
        """
        return self.waypoints[index % len(self.waypoints)]
    
    def len_waypoints(self) -> int:
        """
        Get the number of waypoints.
        
        Returns:
            Number of waypoints
        """
        return len(self.waypoints)
    
    def visualize_waypoints(self, pybullet_client, color=[1, 0, 0], radius=0.02):
        """
        Visualize waypoints in PyBullet as colored spheres.
        
        Args:
            pybullet_client: PyBullet client (p)
            color: RGB color [r, g, b]
            radius: Sphere radius in meters
        """
        import pybullet as p
        
        visual_shapes = []
        
        for i, waypoint in enumerate(self.waypoints):
            # Create visual shape
            visual_shape_id = p.createVisualShape(
                shapeType=p.GEOM_SPHERE,
                radius=radius,
                rgbaColor=color + [1.0],  # Add alpha
                visualFramePosition=[0, 0, 0]
            )
            
            # Create multi-body for visualization
            body_id = p.createMultiBody(
                baseMass=0,
                baseVisualShapeIndex=visual_shape_id,
                basePosition=waypoint
            )
            
            visual_shapes.append(body_id)
            
            print(f"  Waypoint {i}: {waypoint}")
        
        # Draw lines connecting waypoints
        for i in range(len(self.waypoints)):
            start = self.waypoints[i]
            end = self.waypoints[(i + 1) % len(self.waypoints)]
            
            p.addUserDebugLine(
                lineFromXYZ=start,
                lineToXYZ=end,
                lineColorRGB=color,
                lineWidth=2.0
            )
        
        return visual_shapes
    
    def interpolate_waypoints(
        self,
        num_points_per_segment: int = 20
    ) -> List[np.ndarray]:
        """
        Generate interpolated points between waypoints for smooth motion.
        
        Args:
            num_points_per_segment: Number of interpolation points between each pair
            
        Returns:
            List of interpolated waypoint positions
        """
        interpolated = []
        
        for i in range(len(self.waypoints)):
            start = self.waypoints[i]
            end = self.waypoints[(i + 1) % len(self.waypoints)]
            
            # Linear interpolation
            for t in np.linspace(0, 1, num_points_per_segment, endpoint=False):
                interpolated.append((1 - t) * start + t * end)
        
        return interpolated


def generate_trajectory_from_config(config: dict) -> WaypointGenerator:
    """
    Generate waypoint trajectory from configuration dictionary.
    
    Args:
        config: Configuration dictionary with 'square' section
        
    Returns:
        WaypointGenerator instance
    """
    square_config = config.get('square', {})
    
    center = square_config.get('center', [0.4, 0.0, 0.3])
    size = square_config.get('size', 0.15)
    plane_normal = square_config.get('plane_normal', 'y')
    
    return WaypointGenerator(center, size, plane_normal)


if __name__ == "__main__":
    import yaml
    
    # Test the waypoint generator
    print("Testing Waypoint Generator\n")
    
    # Load config
    try:
        with open("config.yaml", "r") as f:
            config = yaml.safe_load(f)
        print("Loaded config from config.yaml")
    except FileNotFoundError:
        print("config.yaml not found, using defaults")
        config = {
            'square': {
                'size': 0.15,
                'center': [.4, 0.0, 0.3]
            }
        }
    
    # Generate waypoints
    generator = generate_trajectory_from_config(config)
    
    print("\nGenerated waypoints:")
    for i, wp in enumerate(generator.get_waypoints()):
        print(f"  Waypoint {i}: [{wp[0]:.3f}, {wp[1]:.3f}, {wp[2]:.3f}]")
    
    # Test interpolation
    print("\nTesting interpolation (5 points per segment):")
    interpolated = generator.interpolate_waypoints(5)
    print(f"  Total interpolated points: {len(interpolated)}")
    print(f"  First few points:")
    for i in range(min(6, len(interpolated))):
        pt = interpolated[i]
        print(f"    {i}: [{pt[0]:.3f}, {pt[1]:.3f}, {pt[2]:.3f}]")
