# Hydronom LiDAR Example Project

This example project implements a standalone (non-ROS) LiDAR pipeline to satisfy the Hydronom assignment.

Structure:
- py/lidar/lidar_node.py : simulates LaserScan -> PointCloud -> clustering -> outputs a JSON
- py/lidar/grid.py : creates an occupancy grid from points
- config/lidar.yaml : example configuration
- notebooks/lidar_eval.ipynb : minimal notebook showing how to load outputs
- docs/lidar_report.pdf or docs/lidar_report.md : auto-generated report (fallback to markdown if PDF library missing)
- csharp_contracts/LidarObstacles.cs : C# contract for integration
- requirements.txt : Python dependencies

Run:
1. python py/lidar/lidar_node.py
2. python py/lidar/grid.py
Outputs are placed in the `out/` folder.

