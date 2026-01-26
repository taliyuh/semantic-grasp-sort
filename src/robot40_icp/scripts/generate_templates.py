#!/usr/bin/env python3
"""
Utility script to generate 2D templates from STL files for ICP matching.
Reads STLs from robot40_description and saves numpy arrays to robot40_icp/templates.
"""

import numpy as np
import os
import sys
from pathlib import Path

# Try to import trimesh, but allow script to run (with warning) if missing
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

def find_mesh_directory():
    """
    Locates the robot40_description/meshes directory by walking up 
    the tree to find the workspace 'src' folder.
    """
    # Start from current file path
    current_path = Path(__file__).resolve()
    
    # Walk up directories looking for 'src'
    for parent in current_path.parents:
        potential_mesh_dir = parent / 'robot40_description' / 'meshes'
        if potential_mesh_dir.exists():
            return potential_mesh_dir
            
    # Fallback: Try a hardcoded assumption based on standard colcon layout
    # Assuming we are in src/robot40_icp/robot40_icp/ or src/robot40_icp/scripts/
    potential_mesh_dir = current_path.parents[2] / 'robot40_description' / 'meshes'
    if potential_mesh_dir.exists():
        return potential_mesh_dir

    return None

def stl_to_template(stl_path, num_points=100):
    """
    Loads an STL, slices it at the center Z-height to get a 2D contour,
    resamples it to a fixed number of points, and centers it.
    """
    if not HAS_TRIMESH:
        print("Error: trimesh library is missing. Cannot process STL.")
        return None

    try:
        print(f"Processing {stl_path.name}...")
        mesh = trimesh.load(stl_path)
        
        # 1. Slice the mesh through the center to handle concave shapes (Star, Heart)
        # We slice along the XY plane (normal=[0,0,1]) at the mesh centroid
        slice_3d = mesh.section(plane_origin=mesh.centroid, plane_normal=[0,0,1])
        
        if slice_3d is None:
            print(f"  Warning: Could not slice {stl_path.name}. Mesh might be 2D or malformed.")
            return None

        # 2. Convert 3D slice to 2D planar path
        slice_2d, _ = slice_3d.to_planar()
        
        # 3. Get discrete points from the path
        # trimesh returns a 'discrete' property which is a list of loops. 
        # We usually want the longest loop (the outer perimeter).
        if len(slice_2d.discrete) == 0:
            return None
            
        # Concatenate all entities or find the largest closed loop
        points = np.vstack(slice_2d.discrete)
        
        # 4. Downsample/Resample to fixed number of points
        # Calculate cumulative distance
        diff = np.diff(points, axis=0)
        dist = np.linalg.norm(diff, axis=1)
        cum_dist = np.insert(np.cumsum(dist), 0, 0)
        total_len = cum_dist[-1]
        
        # Create even steps
        steps = np.linspace(0, total_len, num_points)
        
        # Interpolate new points
        new_x = np.interp(steps, cum_dist, points[:, 0])
        new_y = np.interp(steps, cum_dist, points[:, 1])
        resampled_points = np.column_stack((new_x, new_y))
        
        # 5. Center the template at (0,0)
        center_mass = np.mean(resampled_points, axis=0)
        centered_points = resampled_points - center_mass
        
        return centered_points

    except Exception as e:
        print(f"  Failed to process {stl_path.name}: {e}")
        return None

def main():
    print("Template Generation Utility for robot40_icp")
    print("=" * 50)
    
    if not HAS_TRIMESH:
        print("CRITICAL: 'trimesh' or 'scipy' not installed.")
        print("Please run: pip install trimesh scipy networkx")
        sys.exit(1)

    # 1. Setup Directories
    templates_dir = Path(__file__).parent.parent / 'templates'
    templates_dir.mkdir(parents=True, exist_ok=True)
    
    mesh_dir = find_mesh_directory()
    
    if not mesh_dir:
        print("Error: Could not find 'src/robot40_description/meshes'.")
        print("Make sure you are running this in the correct workspace structure.")
        sys.exit(1)
        
    print(f"Source Meshes: {mesh_dir}")
    print(f"Output Folder: {templates_dir}\n")

    # 2. Define Mapping: STL filename -> Template filename
    # Keys are the STL names in robot40_description, Values are output names
    files_to_process = {
        'cube.stl': 'square_template.npy',
        'cylinder.stl': 'circle_template.npy',
        'star.stl': 'star_template.npy',
        'heart.stl': 'heart_template.npy'
    }

    success_count = 0

    # 3. Process Files
    for stl_name, output_name in files_to_process.items():
        stl_path = mesh_dir / stl_name
        
        if not stl_path.exists():
            print(f"Skipping {stl_name}: File not found in mesh directory.")
            continue
            
        points = stl_to_template(stl_path)
        
        if points is not None:
            output_path = templates_dir / output_name
            np.save(output_path, points)
            print(f"  -> Saved {output_name} ({len(points)} points)")
            success_count += 1
        else:
            print(f"  -> Failed to generate {output_name}")

    print("=" * 50)
    print(f"Process complete. Generated {success_count}/{len(files_to_process)} templates.")
    
    if success_count > 0:
        return 0
    else:
        return 1

if __name__ == '__main__':
    sys.exit(main())