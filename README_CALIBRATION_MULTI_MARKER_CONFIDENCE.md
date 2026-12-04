# Multi-marker calibration and confidence evaluation update

This revision changes calibration sampling and Raw Depth confidence evaluation.

## Confidence evaluation
- Confidence is averaged over the high-confidence (`confidence >= 96`) subset when that subset exists, rather than diluted by low-confidence pixels across the ROI.
- The marker Raw Depth distance is computed from the median of high-confidence pixels when at least 3 are available; otherwise it falls back to the median of all valid pixels for diagnostics only.
- Calibration still requires at least 5 valid pixels and 3 high-confidence pixels, plus the strict-subset mean confidence gate (0.40), plausible Raw/PnP ranges (0.20–5.0 m), and the per-marker 0.8 s acquisition interval.
- The center Raw Depth sampling uses the same strict-subset preference. Stage 1 remains Raw Depth-only and requires 3 strict pixels, mean confidence >= 0.40, 5 stable frames, and temporal standard deviation <= 0.12 m.

## Multiple markers
- During calibration, every marker detected in the current frame is independently sampled and considered for a calibration pair. This is not limited to the first marker or the crosshair.
- A per-ID interval prevents the same marker from adding a pair on every camera frame, while different marker IDs visible together can each contribute in the same frame.
- UI now shows how many pairs were added on the current frame (`校正ペア+N`). CSV stores that per-frame count.
- The linear correction fit is withheld until there are at least 10 pairs and at least 0.50 m spread among the training Raw Depth distances, avoiding a fit from near-identical distances.

Build and test on the target Android device; this revision has not been built in an Android environment here.
