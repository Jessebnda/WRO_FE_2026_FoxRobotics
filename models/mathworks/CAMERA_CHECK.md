# BEV camera calibration check (MATLAB)

**Question.** Is the bird's-eye-view (BEV) camera calibration still correct after the camera was re-mounted?

**Method.** `verify_camera_calibration.m` runs in GitHub Actions (MATLAB R2025b, Computer Vision Toolbox) on one photo of a 10x7-square board (23.0 mm squares, measured) lying flat on the floor in front of the car (`data/camera/piso2.jpg`). A second photo of the same board on a 10 mm screen (`piso1.jpg`) is a sensitivity check.

1. **Pose from H.** The stored homography H (image to BEV px) is converted to floor mm with the BEV scale (2 mm/px) and decomposed with `newK` into camera height, tilt and roll.
2. **BEV scale.** `detectCheckerboardPoints` returns partial detections (corners it cannot see are NaN). The finite corners are mapped through H to floor mm. For each corner, the distance to its nearest neighbour is measured; the median should equal the square size. The photos are already undistorted with `newK`, so no lens correction is applied again.

No corner-to-grid indexing is needed.

**Numbers** (`evidence/camera_check.csv`, `evidence/camera_check_corners.csv`).

| Check | Result | Reference |
| --- | --- | --- |
| Camera height (from H) | 75.06 mm | calibrated 75.1 mm; OpenCV board pose 74.9 mm |
| Tilt below horizontal (from H) | 25.47° | OpenCV board pose 25.85°; calibrated 25.5° |
| Roll (from H) | 0.45° | OpenCV board pose 0.17° |
| BEV median nearest-neighbour spacing, piso2 | 23.15 mm (+0.64 %), 45 corners | 23.0 mm true; OpenCV 23.3 mm |
| Same, piso1 (board 10 mm higher) | 26.00 mm (+13.0 %), 42 corners | not a calibration check |

Distance bands: all 45 piso2 corners lie less than 600 mm ahead of the front axle, so the "far" band is empty. The 600 mm split is set in the script (`bandMM`). The CSV reports bands as `cerca`/`lejos`.

The piso1 spacing is larger because the board is 10 mm closer to the camera than the floor, so the floor mapping magnifies it. That is consistent with the geometry and is not a calibration error.

**Assertions (all pass in CI).** Height 75 ± 5 mm, tilt 25.5 ± 2°, |roll| < 2°, at least 20 corners on piso2, and BEV median spacing within ±5 % of 23.0 mm.

![Detected corners and BEV spacing](evidence/camera_check.png)

**Conclusion.** The BEV calibration still holds after the re-mount. The stored H implies a camera height of 75.06 mm, against 75.1 mm calibrated, and the BEV scale is within 0.7 % of the square size. No recalibration is needed on this evidence.

**Limits.** This is one photo, on the floor only, and it checks only the pose and scale. It does not measure position error at 0.3 to 1.5 m, and it has no far corners.

**Lesson.** Measure the square size before comparing. Using 25 mm instead of the measured 23.0 mm would show the BEV as 8.7 % too large (25 / 23 - 1), a false alarm.
