"""lidar_node.py
Simulated LiDAR ROS-like node (standalone script).
Generates LaserScan-like frames, converts to PointCloud (numpy array),
applies simple voxel downsample, DBSCAN clustering, builds obstacle JSON,
and writes to a sample output file (out/perception_obstacles.json).
This file is written to be runnable without ROS for the assignment demo.
Dependencies: numpy, scipy, scikit-learn
Run: python lidar_node.py
"""
import json
import math
from datetime import datetime, timezone
import numpy as np
from sklearn.cluster import DBSCAN

OUTPUT_DIR = "out"
import os
os.makedirs(OUTPUT_DIR, exist_ok=True)

def simulate_laserscan(num_points=360, max_range=10.0, obstacles=None):
    """Generate ranges and angles (deg). obstacles is list of (bearing_deg, range_m, w, l)."""
    angles = np.linspace(-180, 179, num_points)  # degrees
    ranges = np.full_like(angles, max_range, dtype=float)
    # add some noise and obstacles
    if obstacles:
        for (bearing, r, w, l) in obstacles:
            # place Gaussian cluster around bearing
            for i, ang in enumerate(angles):
                ang_diff = min((ang - bearing + 180) % 360 - 180, key=lambda x:x) if False else (ang - bearing)
                # simpler: absolute difference
                if abs(((ang - bearing + 180) % 360) - 180) < 5:
                    # skip; handled above
                    pass
                if abs((ang - bearing + 180) % 360 - 180) <= 5:
                    ranges[i] = min(r + np.random.normal(0,0.05), ranges[i])
            # also inject a few point returns around the bearing in range
            for offset in np.linspace(-3,3,7):
                idx = int((bearing + offset + 180) % 360)
                ranges[idx] = min(r + np.random.normal(0,0.02), ranges[idx])
    # add random noise
    ranges += np.random.normal(0, 0.01, size=ranges.shape)
    ranges = np.clip(ranges, 0.02, max_range)
    return angles, ranges

def laserscan_to_points(angles_deg, ranges):
    angles_rad = np.deg2rad(angles_deg)
    xs = ranges * np.cos(angles_rad)
    ys = ranges * np.sin(angles_rad)
    pts = np.stack([xs, ys], axis=1)
    return pts

def voxel_downsample(points, voxel_size=0.05):
    # simple hashing by integer voxel index
    keys = (points / voxel_size).astype(int)
    uniq, idx = np.unique(keys, axis=0, return_index=True)
    return points[idx]

def cluster_points(points, eps=0.2, min_samples=3):
    if len(points) == 0:
        return []
    clustering = DBSCAN(eps=eps, min_samples=min_samples).fit(points)
    labels = clustering.labels_
    clusters = []
    for lab in set(labels):
        if lab == -1:
            continue
        pts = points[labels == lab]
        centroid = pts.mean(axis=0)
        # compute bounding box approximate width & length
        minx, miny = pts.min(axis=0)
        maxx, maxy = pts.max(axis=0)
        w = maxx - minx
        l = maxy - miny
        # convert to range & bearing
        range_m = math.hypot(centroid[0], centroid[1])
        bearing_deg = math.degrees(math.atan2(centroid[1], centroid[0]))
        clusters.append({"bearing_deg": round(bearing_deg,2),
                         "range_m": round(range_m,3),
                         "w": round(abs(w),3),
                         "l": round(abs(l),3)})
    return clusters

def make_obstacles_json(clusters):
    doc = {
        "ts": datetime.now(timezone.utc).isoformat(),
        "source": "lidar_sim_0",
        "obstacles": clusters
    }
    return doc

def main():
    # Example obstacles: (bearing_deg, range_m, w, l)
    example_obs = [(15.2, 3.8, 0.6, 0.5), (-32.4, 2.1, 0.4, 0.4), (110, 6.0, 0.8, 0.8)]
    angles, ranges = simulate_laserscan(num_points=360, max_range=10.0, obstacles=example_obs)
    points = laserscan_to_points(angles, ranges)
    points_ds = voxel_downsample(points, voxel_size=0.05)
    clusters = cluster_points(points_ds, eps=0.3, min_samples=4)
    doc = make_obstacles_json(clusters)
    outpath = os.path.join(OUTPUT_DIR, "perception_obstacles.json")
    with open(outpath, "w") as f:
        json.dump(doc, f, indent=2)
    print(f"Wrote {outpath}")
    # also save a simple CSV of points for quick viewing
    import numpy as np
    np.savetxt(os.path.join(OUTPUT_DIR, "points_xy.csv"), points_ds, delimiter=",", header="x,y", comments='')

if __name__ == '__main__':
    main()
