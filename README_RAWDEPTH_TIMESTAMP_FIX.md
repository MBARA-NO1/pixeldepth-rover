# Raw Depth timestamp gate fix

This revision removes the incorrect hard rejection when `Image.timestamp` for Raw Depth is not exactly equal to `Frame.timestamp`. The app still validates that Raw Depth and confidence images have matching dimensions and samples pixels using the ARCore coordinate transform.

ARCore Raw Depth may be reprojected between fresh depth updates. The depth image timestamp can be compared with the previously acquired depth-image timestamp to determine whether a new depth estimate arrived. This revision does not yet add a dedicated fresh/reprojected indicator; it keeps the timestamp in diagnostic text and removes it as a hard gate.

This change affects Raw Depth sampling and sector sampling only. The PnP/ArUco detector and the existing first-stage Raw Depth reliability criteria remain unchanged.

Build and test on device; this project has not been built or run in an Android environment in this session.
