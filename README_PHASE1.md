# Phase 1: Depth-sector obstacle sensing

This revision preserves the existing reticle distance measurement, recording, and CSV logging.
It adds a first-stage obstacle-distance estimate for three image sectors (left, center, right).

## Added behavior
- Samples ARCore Raw Depth 16-bit image and confidence map.
- Uses only pixels with depth 0.12–8.0 m and confidence >= 96.
- Samples the central 60% of the depth image vertically to reduce floor/sky influence.
- Divides the image into left/center/right thirds.
- Computes a median camera-to-point range for each sector (requires at least 5 valid samples).
- Shows the three estimates in the UI.
- Adds sector distances and valid-pixel counts to recording CSV.

## Important limitations
This is a preliminary distance-based obstacle indicator, not a complete obstacle classifier or a traversability map.
Sector medians can be misleading if a sector contains multiple surfaces; later phases should use local depth clusters, ground-plane estimation, point-cloud projection, and robot-footprint-aware occupancy mapping.
The sector sampling uses a sparse stride to limit CPU use and may miss thin obstacles.

## Build/test
Open the project in Android Studio and sync Gradle. Build and run on an ARCore Depth-supported Pixel.
This environment could not build the APK because Gradle 9.6.0 was not cached and external network access was unavailable.
