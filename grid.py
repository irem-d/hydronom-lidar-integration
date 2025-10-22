"""grid.py
Create a 2D occupancy grid (20x20 m, 0.1 m resolution) from point cloud (Nx2 numpy array).
Exports a nav_msgs-like occupancy grid as a simple JSON file (rows, cols, resolution, data list).
"""
import numpy as np
import json
import os
from pathlib import Path

OUTPUT_DIR = "out"
os.makedirs(OUTPUT_DIR, exist_ok=True)

def pointcloud_to_grid(points, width_m=20.0, height_m=20.0, resolution=0.1, origin=(-10.0, -10.0)):
    cols = int(width_m / resolution)
    rows = int(height_m / resolution)
    grid = np.zeros((rows, cols), dtype=np.int8)  # 0 free, 100 occupied, -1 unknown (unused)
    ox, oy = origin
    for x, y in points:
        col = int((x - ox) / resolution)
        row = int((y - oy) / resolution)
        if 0 <= row < rows and 0 <= col < cols:
            grid[row, col] = 100
    return {
        "rows": rows,
        "cols": cols,
        "resolution": resolution,
        "origin": {"x": ox, "y": oy},
        "data": grid.flatten().tolist()
    }

def main():
    # load sample points if available
    pfile = Path("out/points_xy.csv")
    if not pfile.exists():
        print("No points file found at out/points_xy.csv — run lidar_node.py first to generate sample points.")
        return
    import numpy as np
    pts = np.loadtxt(pfile, delimiter=",", skiprows=1)
    grid = pointcloud_to_grid(pts, width_m=20.0, height_m=20.0, resolution=0.1, origin=(-10.0,-10.0))
    with open("out/perception_local_grid.json", "w") as f:
        json.dump(grid, f, indent=2)
    print("Wrote out/perception_local_grid.json")

if __name__ == '__main__':
    main()
