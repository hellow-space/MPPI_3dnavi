# HeightObstacleLayer

This Nav2 costmap plugin samples a 3 x 3 neighborhood around every elevation-map
cell. If the known local maximum minus minimum is greater than or equal to
`max_height_jump`, the cell is written as `LETHAL_OBSTACLE` (254). Unknown
samples are ignored by default. Put Nav2's `InflationLayer` immediately after
this plugin to inflate the binary obstacles.

When `rasterize_obstacle_cells` is enabled, an elevation cell classified as
an obstacle marks each finer costmap cell centered inside it. The local
height-difference test still uses `jump_radius`. Inflation handles the
clearance around classified cells. The flag defaults to false.

When `unknown_cluster_min_neighbors` is positive (1–9), an in-map unknown
elevation cell with at least that many in-map unknown samples in its 3 x 3
neighborhood (excluding out-of-map edges) is marked `LETHAL_OBSTACLE` to guard
against occluded cliff drop-offs while ignoring isolated scan holes. Setting
`startup_unknown_ignore_radius` exempts only unknown marks inside a circle
captured once in the fixed global frame on the first fresh map (never moving
with the robot and never exempting known height-jump obstacles). An optional
`unknown_cluster_max_range` restricts unknown-cluster marks to near-field cells.

After initialization, `reset()`, or stale-to-fresh recovery, the layer forces a
one-time update window on the next fresh map so downstream `InflationLayer`
becomes `current` even on obstacle-free flat ground.

Each valid map replaces the previous snapshot, so disappeared obstacles are
cleared on the next costmap update. Missing, invalid, or stale input never
turns the old snapshot into free space: the layer keeps the last valid marks
and reports itself non-current. The independent `HeightJumpCritic` can remain
enabled as the controller-side stale/out-of-map fail-safe.

The optional `height_difference_map` publisher exposes a single GridMap layer
named `height_difference` for RViz and rosbag verification.
