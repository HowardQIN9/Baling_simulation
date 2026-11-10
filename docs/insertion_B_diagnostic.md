# B insertion diagnostic — 2026-11-06

Unchanged material settings: 300 kg bale, ground friction 0.3, cutting 150 N per shaft (four shafts), angle -5 degrees. B has no force target, but its position controller actively follows a descending path.

| Run | Speed ceiling | Peak downward force | Maximum bale displacement | Maximum depth |
|---|---:|---:|---:|---:|
| insertion_20261106_004433_B_4012c5 (user) | 0.5 m/s | 4479.55 N | 0.12984 m | 0.68859 m |
| insertion_20261106_005121_B_f11edb (diagnostic) | 0.1 m/s | 1722.41 N | 0 m reported | 0.68906 m |

Both reached the configured target tolerance. Diagnostic Gazebo exited 0. Six controller tests passed after telemetry changes.

At the low-speed peak, the downward axial contribution (including cutting) is 126.23 N and transverse contribution is 1596.18 N. At the final sample, total downward force remains 1486.05 N, including 1414.88 N transverse; cutting is zero. Final height error is -0.044 mm and angle error 0.00849 degrees. Small final tracking error does not imply small deformation relative to the previously created material passage.

Material cells initialize transverse anchors when entered and retain them. Subsequent path and angle changes load these walls. The original fast run had roughly 5–10 mm height errors during insertion. The slower result supports speed/controller/path-history sensitivity, but does not isolate this from material damping or establish physical stiffness. One run per condition is diagnostic, not calibration. Slowing alone does not eliminate retained transverse force.

New trajectory diagnostics record target height, height and angle errors, axial and transverse world force vectors, cutting, signed axial friction, and lift angular speed. The existing signed axial telemetry includes cutting: it is not added twice. Pose and force samples may differ slightly in timestamp.

Next: improve entry/path/angle tracking and compare the same B condition before changing stiffness or friction. A zero-force servo for B would redefine the control condition rather than simply remove a bug. These runs do not establish that preload is necessary.
