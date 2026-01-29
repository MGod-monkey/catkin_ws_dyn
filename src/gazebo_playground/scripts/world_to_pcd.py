#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
World to PCD Converter

This script parses Gazebo .world files (SDF format) and extracts static obstacles
to generate PCD (Point Cloud Data) files.

Usage:
    python world_to_pcd.py --world <path_to_world_file> [--config <config_file>] [--output <output_pcd_path>]

Example:
    python world_to_pcd.py --world ../worlds/corridor/corridor_dy_2.world --output /tmp/corridor.pcd
"""

import argparse
import os
import yaml
import numpy as np
import xml.etree.ElementTree as ET
from pathlib import Path
import math


class WorldToPcdConverter:
    def __init__(self, config):
        self.config = config
        self.static_model_prefixes = config.get('static_model_prefixes', ['box_', 'cylinder_', 'corridor'])
        self.excluded_model_prefixes = config.get('excluded_model_prefixes', ['dynamic_', 'person_', 'sphere_'])
        self.excluded_models = config.get('excluded_models', ['ground_plane', 'sun'])
        self.point_resolution = config.get('point_resolution', 0.1)
        self.output_directory = config.get('output_directory', 'default')
        self.use_state_positions = config.get('use_state_positions', True)  # Use <state> section positions
        self.processed_models = set()
        self.state_poses = {}  # Cache for state section poses
        
        # Mesh approximations for models without explicit geometry
        self.mesh_approximations = config.get('mesh_approximations', {
            'pine_tree': {'type': 'cylinder', 'radius': 0.3, 'height': 6.0},
            'oak_tree': {'type': 'cylinder', 'radius': 0.5, 'height': 5.0},
            'tree': {'type': 'cylinder', 'radius': 0.4, 'height': 5.0}
        })
        self.use_visual_geometry = config.get('use_visual_geometry', True)
        
    def parse_world_file(self, world_path):
        """Parse the .world file and extract static obstacle geometries."""
        tree = ET.parse(world_path)
        root = tree.getroot()
        
        points = []
        self.processed_models.clear()
        self.state_poses.clear()
        
        # Find the world element
        world = root.find('.//world')
        if world is None:
            world = root
        
        # First, parse the <state> section to get actual positions
        if self.use_state_positions:
            self._parse_state_section(world)
        
        # Process models that are direct children of world, NOT inside <state>
        for child in world:
            if child.tag == 'model':
                model_points = self._process_model(child)
                points.extend(model_points)
        
        return np.array(points) if points else np.array([])
    
    def _parse_state_section(self, world):
        """Parse the <state> section to extract actual model/link positions."""
        state = world.find('state')
        if state is None:
            return
        
        for model in state.findall('model'):
            model_name = model.get('name', '')
            model_pose = self._parse_pose(model.find('pose'))
            
            # Store model pose
            self.state_poses[model_name] = {
                'pose': model_pose,
                'links': {}
            }
            
            # Store link poses (these are ABSOLUTE positions in <state> section)
            for link in model.findall('link'):
                link_name = link.get('name', '')
                link_pose = self._parse_pose(link.find('pose'))
                self.state_poses[model_name]['links'][link_name] = link_pose
    
    def _process_model(self, model):
        """Process a single model and return its points."""
        points = []
        model_name = model.get('name', '')
        
        # Skip if already processed
        if model_name in self.processed_models:
            return points
        
        # Skip excluded models
        if model_name in self.excluded_models:
            return points
        
        # Skip excluded prefixes (dynamic objects)
        if any(model_name.startswith(prefix) for prefix in self.excluded_model_prefixes):
            print(f"Skipping dynamic model: {model_name}")
            return points
        
        # Check if model is static
        is_static = False
        static_elem = model.find('static')
        if static_elem is not None and static_elem.text in ['1', 'true', 'True']:
            is_static = True
        
        # Check if model matches our static prefixes
        matches_prefix = any(model_name.startswith(prefix) for prefix in self.static_model_prefixes)
        
        if not (is_static and matches_prefix):
            return points
            
        print(f"Processing model: {model_name}")
        self.processed_models.add(model_name)
        
        # Get model pose - prefer state section if available
        if self.use_state_positions and model_name in self.state_poses:
            model_pose = self.state_poses[model_name]['pose']
            print(f"  Using state position: {model_pose[:3]}")
        else:
            model_pose = self._parse_pose(model.find('pose'))
        
        # Process all links in the model
        for link in model.findall('link'):
            link_name = link.get('name', '')
            
            # Get link pose - prefer state section if available (ABSOLUTE in state)
            use_absolute_link_pose = False
            if self.use_state_positions and model_name in self.state_poses:
                if link_name in self.state_poses[model_name]['links']:
                    # State section contains ABSOLUTE link positions
                    link_absolute_pose = self.state_poses[model_name]['links'][link_name]
                    use_absolute_link_pose = True
            
            if use_absolute_link_pose:
                # Use absolute position from state section directly
                combined_pose = link_absolute_pose
            else:
                # Combine model pose and relative link pose
                link_pose = self._parse_pose(link.find('pose'))
                combined_pose = self._combine_poses(model_pose, link_pose)
            
            # Process collision geometries
            has_geometry = False
            for collision in link.findall('collision'):
                geom_pose = self._parse_pose(collision.find('pose'))
                # Combine with link pose (collision pose is always relative to link)
                final_pose = self._combine_poses(combined_pose, geom_pose)
                
                geometry = collision.find('geometry')
                if geometry is None:
                    continue
                
                # Extract box geometry
                box = geometry.find('box')
                if box is not None:
                    size_elem = box.find('size')
                    if size_elem is not None and size_elem.text:
                        size = [float(x) for x in size_elem.text.split()]
                        if len(size) == 3:
                            box_points = self._generate_box_points(size, final_pose)
                            points.extend(box_points)
                            has_geometry = True
                            continue
                
                # Extract cylinder geometry
                cylinder = geometry.find('cylinder')
                if cylinder is not None:
                    radius_elem = cylinder.find('radius')
                    length_elem = cylinder.find('length')
                    if radius_elem is not None and length_elem is not None:
                        radius = float(radius_elem.text)
                        length = float(length_elem.text)
                        cylinder_points = self._generate_cylinder_points(radius, length, final_pose)
                        points.extend(cylinder_points)
                        has_geometry = True
                        continue
                
                # Check for mesh geometry (approximate)
                mesh = geometry.find('mesh')
                if mesh is not None:
                    # Try to infer dimensions from mesh or use defaults
                    mesh_points = self._generate_mesh_approximation(model_name, combined_pose)
                    if mesh_points:
                        points.extend(mesh_points)
                        has_geometry = True
                        print(f"  Generated approximate geometry for collision mesh")
                        continue
            
            # Also check visual geometry if no collision geometry found and enabled
            if not has_geometry and self.use_visual_geometry:
                for visual in link.findall('visual'):
                    geom_pose = self._parse_pose(visual.find('pose'))
                    final_pose = self._combine_poses(combined_pose, geom_pose)
                    
                    geometry = visual.find('geometry')
                    if geometry is None:
                        continue
                    
                    # Extract box from visual
                    box = geometry.find('box')
                    if box is not None:
                        size_elem = box.find('size')
                        if size_elem is not None and size_elem.text:
                            size = [float(x) for x in size_elem.text.split()]
                            if len(size) == 3:
                                box_points = self._generate_box_points(size, final_pose)
                                points.extend(box_points)
                                has_geometry = True
                                print(f"  Using visual geometry (box)")
                                continue
                    
                    # Extract cylinder from visual
                    cylinder = geometry.find('cylinder')
                    if cylinder is not None:
                        radius_elem = cylinder.find('radius')
                        length_elem = cylinder.find('length')
                        if radius_elem is not None and length_elem is not None:
                            radius = float(radius_elem.text)
                            length = float(length_elem.text)
                            cylinder_points = self._generate_cylinder_points(radius, length, final_pose)
                            points.extend(cylinder_points)
                            has_geometry = True
                            print(f"  Using visual geometry (cylinder)")
                            continue
                    
                    # Check for mesh in visual
                    mesh = geometry.find('mesh')
                    if mesh is not None:
                        mesh_points = self._generate_mesh_approximation(model_name, combined_pose)
                        if mesh_points:
                            points.extend(mesh_points)
                            has_geometry = True
                            print(f"  Generated approximate geometry for visual mesh")
                            continue
        
        # If no geometry found at all, try to generate default geometry based on model name
        if not points:
            default_points = self._generate_mesh_approximation(model_name, model_pose)
            if default_points:
                points.extend(default_points)
                print(f"  Using default mesh approximation")
        
        return points
    
    def _generate_mesh_approximation(self, model_name, pose):
        """Generate approximate geometry for mesh models based on config.
        
        Supports:
        - cylinder: Simple cylinder (trunk only)
        - box: Simple box
        - cone: Cone shape
        - composite: Trunk (cylinder) + Canopy (cone) for realistic tree representation
        """
        for key, params in self.mesh_approximations.items():
            if key in model_name.lower():
                geom_type = params.get('type', 'cylinder')
                x, y, z, roll, pitch, yaw = pose
                
                if geom_type == 'composite':
                    # Composite geometry: trunk (cylinder) + canopy (cone)
                    points = []
                    
                    # Generate trunk (cylinder)
                    trunk_params = params.get('trunk', {})
                    trunk_radius = trunk_params.get('radius', 0.4)
                    trunk_height = trunk_params.get('height', 2.5)
                    trunk_pose = (x, y, trunk_height / 2.0, roll, pitch, yaw)
                    trunk_points = self._generate_cylinder_points(trunk_radius, trunk_height, trunk_pose)
                    points.extend(trunk_points)
                    print(f"  Generated trunk: radius={trunk_radius}, height={trunk_height}")
                    
                    # Generate canopy (cone)
                    canopy_params = params.get('canopy', {})
                    bottom_radius = canopy_params.get('bottom_radius', 2.0)
                    top_radius = canopy_params.get('top_radius', 0.2)
                    canopy_height = canopy_params.get('height', 4.0)
                    start_height = canopy_params.get('start_height', 1.5)
                    # Canopy center is at start_height + canopy_height/2
                    canopy_center_z = start_height + canopy_height / 2.0
                    canopy_pose = (x, y, canopy_center_z, roll, pitch, yaw)
                    canopy_points = self._generate_cone_points(bottom_radius, top_radius, canopy_height, canopy_pose)
                    points.extend(canopy_points)
                    print(f"  Generated canopy: bottom_r={bottom_radius}, top_r={top_radius}, height={canopy_height}, start_z={start_height}")
                    
                    return points
                
                elif geom_type == 'cylinder':
                    radius = params.get('radius', 0.4)
                    height = params.get('height', 5.0)
                    # Adjust pose to place cylinder on ground (z at half height)
                    adjusted_pose = (x, y, height / 2.0, roll, pitch, yaw)
                    return self._generate_cylinder_points(radius, height, adjusted_pose)
                
                elif geom_type == 'cone':
                    bottom_radius = params.get('bottom_radius', 1.0)
                    top_radius = params.get('top_radius', 0.1)
                    height = params.get('height', 3.0)
                    adjusted_pose = (x, y, height / 2.0, roll, pitch, yaw)
                    return self._generate_cone_points(bottom_radius, top_radius, height, adjusted_pose)
                
                elif geom_type == 'box':
                    size = params.get('size', [1.0, 1.0, 1.0])
                    return self._generate_box_points(size, pose)
                    
        return []
    
    def _parse_pose(self, pose_elem):
        """Parse a pose element and return (x, y, z, roll, pitch, yaw)."""
        if pose_elem is None or pose_elem.text is None:
            return (0, 0, 0, 0, 0, 0)
        values = [float(x) for x in pose_elem.text.split()]
        if len(values) >= 6:
            return tuple(values[:6])
        elif len(values) >= 3:
            return tuple(values[:3]) + (0, 0, 0)
        return (0, 0, 0, 0, 0, 0)
    
    def _combine_poses(self, parent_pose, child_pose):
        """Combine parent and child poses with rotation transformation."""
        px, py, pz, pr, pp, pyw = parent_pose
        cx, cy, cz, cr, cp, cyw = child_pose
        
        # Apply parent yaw rotation to child position
        cos_yaw = math.cos(pyw)
        sin_yaw = math.sin(pyw)
        
        rotated_cx = cx * cos_yaw - cy * sin_yaw
        rotated_cy = cx * sin_yaw + cy * cos_yaw
        
        return (px + rotated_cx, py + rotated_cy, pz + cz, pr + cr, pp + cp, pyw + cyw)
    
    def _generate_box_points(self, size, pose):
        """Generate point cloud for a box obstacle."""
        points = []
        x, y, z, roll, pitch, yaw = pose
        width, depth, height = size
        
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        
        # Generate points with the specified resolution
        for lx in np.arange(-width/2.0, width/2.0 + self.point_resolution, step=self.point_resolution):
            for ly in np.arange(-depth/2.0, depth/2.0 + self.point_resolution, step=self.point_resolution):
                for lz in np.arange(-height/2.0, height/2.0 + self.point_resolution, step=self.point_resolution):
                    # Apply yaw rotation
                    rotated_x = lx * cos_yaw - ly * sin_yaw
                    rotated_y = lx * sin_yaw + ly * cos_yaw
                    
                    px = x + rotated_x
                    py = y + rotated_y
                    pz = z + lz
                    points.append([px, py, pz])
        
        return points
    
    def _generate_cylinder_points(self, radius, length, pose):
        """Generate point cloud for a cylinder obstacle."""
        points = []
        x, y, z, roll, pitch, yaw = pose
        
        start_z = z - length / 2.0
        end_z = z + length / 2.0
        
        for px in np.arange(x - radius, x + radius + self.point_resolution, step=self.point_resolution):
            for py in np.arange(y - radius, y + radius + self.point_resolution, step=self.point_resolution):
                dist = math.sqrt((px - x) ** 2 + (py - y) ** 2)
                if dist <= radius:
                    for pz in np.arange(start_z, end_z + self.point_resolution, step=self.point_resolution):
                        points.append([px, py, pz])
        
        return points
    
    def _generate_cone_points(self, bottom_radius, top_radius, height, pose):
        """Generate point cloud for a cone/truncated cone obstacle.
        
        Args:
            bottom_radius: Radius at the bottom of the cone
            top_radius: Radius at the top of the cone (0 for pointed cone)
            height: Height of the cone
            pose: (x, y, z, roll, pitch, yaw) - z is the center height
        
        The cone starts at z - height/2 with bottom_radius and ends at
        z + height/2 with top_radius.
        """
        points = []
        x, y, z, roll, pitch, yaw = pose
        
        start_z = z - height / 2.0
        end_z = z + height / 2.0
        
        # Generate points layer by layer from bottom to top
        for pz in np.arange(start_z, end_z + self.point_resolution, step=self.point_resolution):
            # Calculate radius at this height (linear interpolation)
            t = (pz - start_z) / height if height > 0 else 0
            t = max(0, min(1, t))  # Clamp to [0, 1]
            current_radius = bottom_radius * (1 - t) + top_radius * t
            
            if current_radius < self.point_resolution:
                # Very small radius, just add center point
                points.append([x, y, pz])
                continue
            
            # Generate points in a circular cross-section at this height
            for px in np.arange(x - current_radius, x + current_radius + self.point_resolution, step=self.point_resolution):
                for py in np.arange(y - current_radius, y + current_radius + self.point_resolution, step=self.point_resolution):
                    dist = math.sqrt((px - x) ** 2 + (py - y) ** 2)
                    if dist <= current_radius:
                        points.append([px, py, pz])
        
        return points
    
    def create_pcd(self, points, filename):
        """Write points to PCD file format."""
        if len(points) == 0:
            print("Warning: No points to write!")
            return False
            
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z\n"
            "SIZE 4 4 4\n"
            "TYPE F F F\n"
            "COUNT 1 1 1\n"
            f"WIDTH {len(points)}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(points)}\n"
            "DATA ascii\n"
        )

        with open(filename, 'w') as file:
            file.write(header)
            for point in points:
                file.write(f"{point[0]:.4f} {point[1]:.4f} {point[2]:.4f}\n")
        
        print(f"PCD file saved: {filename}")
        print(f"Total points: {len(points)}")
        return True
    
    def convert(self, world_path, output_path=None):
        """Convert world file to PCD."""
        print(f"Parsing world file: {world_path}")
        points = self.parse_world_file(world_path)
        
        if len(points) == 0:
            print("No static obstacles found in the world file.")
            return False
        
        if output_path is None:
            if self.output_directory == 'default':
                world_dir = os.path.dirname(world_path)
                world_name = os.path.splitext(os.path.basename(world_path))[0]
                output_path = os.path.join(world_dir, f"{world_name}.pcd")
            else:
                world_name = os.path.splitext(os.path.basename(world_path))[0]
                output_path = os.path.join(self.output_directory, f"{world_name}.pcd")
        
        os.makedirs(os.path.dirname(output_path) if os.path.dirname(output_path) else '.', exist_ok=True)
        
        return self.create_pcd(points, output_path)


def load_config(config_path):
    """Load configuration from YAML file."""
    if config_path and os.path.exists(config_path):
        with open(config_path, 'r') as f:
            return yaml.safe_load(f)
    return {}


def main():
    parser = argparse.ArgumentParser(
        description='Convert Gazebo .world files to PCD point cloud files'
    )
    parser.add_argument('--world', '-w', required=True, help='Path to the .world file')
    parser.add_argument('--config', '-c', default=None, help='Path to YAML configuration file')
    parser.add_argument('--output', '-o', default=None, help='Output PCD file path')
    
    args = parser.parse_args()
    
    if args.config is None:
        script_dir = os.path.dirname(os.path.abspath(__file__))
        default_config = os.path.join(script_dir, 'world_to_pcd_config.yaml')
        if os.path.exists(default_config):
            args.config = default_config
    
    config = load_config(args.config)
    print(f"Config: {config}")
    
    converter = WorldToPcdConverter(config)
    success = converter.convert(args.world, args.output)
    
    return 0 if success else 1


if __name__ == "__main__":
    exit(main())
