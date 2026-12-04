# Stage 2: Sparse Raw Depth point-cloud generation

This version adds machine-oriented point-cloud generation. It intentionally does **not** draw the cloud on screen.

## Processing
- Runs while ARCore camera tracking is `TRACKING`, throttled to about 4 Hz.
- Samples Raw Depth + confidence at a 10-pixel grid.
- Accepts depth 0.15–6.0 m and confidence >= 96.
- Uses scaled camera texture intrinsics to convert pixels to camera coordinates.
- Converts camera coordinates to ARCore world coordinates using the frame camera Pose.
- Keeps a bounded in-memory history (12,000 points) and reports the current-frame count and accumulated count.
- Computes current-frame camera/world bounding ranges, nearest/farthest range, mean confidence, and a 10-cm local forward grid-cell count for points within 4 m and a broad camera-relative vertical band.

## Coordinate convention
- Camera X: right
- Camera Y: up
- Camera Z: forward is negative
- World coordinates: ARCore Pose transform

## Recording outputs
When recording is enabled:
1. MP4 camera recording
2. Distance/diagnostic CSV, with point-cloud summary columns
3. `*_pointcloud.csv`, exported at roughly 1 Hz. Each exported point has timestamp, depth pixel, depth, confidence, camera XYZ and world XYZ.

The point-cloud CSV is shared together with the MP4 and distance CSV.

## Limitations / validation
- This is a sparse point cloud, not object segmentation or a final navigation occupancy map.
- The current 10-pixel sampling grid can miss thin/small objects.
- Confidence filtering can remove weak or textureless areas; this is intentional for the first validation stage.
- The local grid-cell count is only a point-density proxy. It does not yet distinguish floor, walls, furniture, or traversable space.
- ARCore world coordinates depend on tracking quality and may drift. Verify static-scene consistency while moving the phone slowly.
- Build/device validation is still required; the current environment could not download the Gradle distribution due to unavailable network.
