# Stage 3: Integrated point cloud and occupancy map

> **Superseded** by [`README_GROUND_OBSTACLE.md`](README_GROUND_OBSTACLE.md): the height-band filter and 2D ray clearing described below have been replaced by RANSAC floor fitting, per-point floor/obstacle classification and floor-hit-only free space.

This stage adds a preliminary 2D occupancy-grid map. It is intended as machine-readable output for later navigation work, not as a live visualization UI.

## Output files after recording is stopped
- `*_occupancy_map.png`: top-down overview. Black = occupied, white = free-space evidence, gray = unknown, blue = initial camera position and forward arrow.
- `*_occupancy.csv`: one row per grid cell, with row/column, local map X, forward distance, log-odds score and state.
- `*_pointcloud.csv`: sampled 3D points (existing output).
- Existing MP4 and distance CSV remain available.

## Map coordinate system and settings
- Map is anchored to the first tracked camera pose processed during recording; local +X is camera-right and map forward is camera-forward (-Z in ARCore camera coordinates).
- Grid resolution: 0.10 m/cell.
- Grid size: 120 x 120 (12 m wide; approximately 12 m forward/back combined, from 2 m behind to 10 m ahead).
- Obstacle endpoint height filter is a preliminary camera-relative band: -0.35 m to +1.80 m from the initial camera height. It is not a calibrated ground plane.
- Endpoint cells accumulate occupied evidence; cells along rays accumulate free-space evidence. Scores are clamped to [-4, +4]. `occupied` is score >= 1.0, `free` <= -0.45, otherwise `unknown`.

## Important limitations
- This is an experimental occupancy map, not yet a safety-rated navigation map.
- Floor/ground separation is only approximated by the camera-relative height filter. Depending on the camera mounting height/tilt, floor returns may leak into the occupied map or low obstacles may be excluded.
- ARCore world tracking drift can cause double walls or smeared obstacle edges during long recordings or weak tracking.
- No loop closure, ground-plane fitting, dynamic-object removal, robot-footprint inflation, or path planning is implemented yet.
- The map is generated at the existing sparse point-cloud processing rate. A frame with no accepted points contributes no update.

## Suggested first validation
Record a short static indoor scene, then a second clip while slowly moving the phone around the same objects. Check the PNG for the expected coarse layout and compare the two maps. Do not interpret white cells as guaranteed traversable; they only mean the current sensor rays supplied free-space evidence.
