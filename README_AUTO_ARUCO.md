# PixelDepthEstimator — Auto ArUco detection update

## Changes
- Detects all `DICT_7X7_1000` markers in the full camera image; detection no longer depends on the Raw Depth reticle.
- Displays each detected marker's ID, polygon overlay, PnP range (when pose estimation succeeds), and marker-center Raw Depth (when available).
- Samples a 5x5 Raw Depth/confidence region at each marker center.
- ArUco calibration pairs use marker-center Raw Depth and marker PnP range. The reticle-centering requirement was removed; per-ID pairing cooldown is 0.8 seconds.
- Existing reticle Raw Depth validation (Stage 1) remains independent of ArUco. The global Raw Depth/Depth Point behavior is preserved.
- Recording CSV now adds detected marker count and a compact per-marker measurement field.
- OpenCV native loading keeps `initLocal()` and falls back to `System.loadLibrary("opencv_java5")` if it returns false. The uploaded project's `libc++_shared.so` in `jniLibs/arm64-v8a` is preserved.

## Test checklist on Pixel 10a / eventual Pixel 6a
1. Run app and point the camera at a marker without centering the reticle.
2. Verify an outlined marker box and `ID n` appear.
3. Verify the overlay reports `PnP` and `Raw` separately; Raw may show `--` if depth isn't available.
4. Place two or more markers in the field of view and confirm each ID is listed and boxed.
5. Start calibration and move markers through different distances without aiming the reticle at them. Calibration pair count should increase when the marker-center Raw Depth has enough valid/confident samples.
6. Confirm Stage 1 Raw Depth validation continues to use only the reticle Raw Depth and is not affected by ArUco.

## Build verification
This source update has not been built in Android Studio or run on a device in this environment. Open the project, sync Gradle, and build before installing.

### Build fix: marker overlay API
`MainActivity` calls `CrosshairOverlay.setMarkers(...)`; this method is implemented in `CrosshairOverlay.kt` and draws marker corner polygons and ID/range labels, independently of the movable Raw Depth reticle.

## PnP distance extraction fix

The tvec returned by solvePnP is a 3x1 Mat. The implementation now reads X, Y, and Z separately using `get(0,0)`, `get(1,0)`, and `get(2,0)`. Previously it attempted to retrieve all three components from one cell, which could leave PnP range unset despite successful marker detection. Additional Logcat warnings report solvePnP false, incomplete tvec, or out-of-range values.


## Marker Raw Depth sampling diagnostic update
- Marker Raw Depth is sampled from the inner polygon ROI, not only a 5x5 center patch.
- CPU camera image corner coordinates are transformed IMAGE_PIXELS -> TEXTURE_NORMALIZED before indexing depth/confidence.
- UI marker summaries show valid/strict pixel counts and per-marker sampling reason.
- Calibration-pair added is indicated on the UI.


## Marker Raw Depth sampling diagnostic update
- Marker Raw Depth samples the inner polygon ROI rather than only a 5x5 center patch.
- Camera CPU image corner coordinates are transformed IMAGE_PIXELS -> TEXTURE_NORMALIZED before indexing depth/confidence.
- UI summaries show valid/strict pixel counts and per-marker sampling reasons.
- Calibration-pair addition is shown as a UI indicator.
