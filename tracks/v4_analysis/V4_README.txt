F1 MuJoCo — V4 racing line geometry candidate (offline only)

Included:
- custom_waypoints_corner_v4_candidate.csv: x,y,heading,s format; 2541 points, 0.25 m s increments and exact XY loop closure.
- v4_validation_metrics.csv: 2541 distance-indexed comparisons with V3.
- v4_curvature_comparison.png: full-loop curvature and gradient plots.
- v4_validation_summary.txt: numerical validation and caveats.
- generate_v4.py: reproducible offline analysis (requires V3 CSV and f1_track_geometry.zip in same folder; Python numpy, pandas, scipy, shapely, matplotlib).

Generation method: mild periodic Gaussian smoothing of the V3 x/y centreline with sigma=6 waypoints (1.5 metres). It is a global small adjustment, not local-only smoothing. Headings are recomputed from the smoothed trajectory. V3 and MuJoCo/MPC settings have not been changed.

Compared using geometric finite differences:
- max |curvature gradient| V3 0.020817 --> V4 0.009695 1/m^2 (53.4% reduction)
- max |curvature| V3 0.090955 --> V4 0.083207 1/m
- max position change 0.0954 m
- consistent road mesh width 13 m

IMPORTANT LIMITATION: Both baseline V3 and V4 have approximate car-footprint points outside the road's polygon near the start/finish mesh seam; V4 has 13 sampled locations and V3 has 12 at 0.5m spacing. This is caused by the coarse closing road polygon/geometry mismatch and must be checked/corrected BEFORE using V4 for autonomous simulation. Do not substitute V4 for V3 in MPC until seam and runtime safety are verified.

The mesh is visual; collision flags must be assessed separately. Road footprint uses a conservative 4.322m x 1.966m rectangular envelope, not swept-volume dynamics. This is not a formal safety certification. Speed-dependent feasibility and MPC performance are untested.
