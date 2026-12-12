# Learned cone-map regression

`fsds_learned_cones.csv` was captured from `/mapping/track` after the mapping
lap of FSDS TrainingMap trial `20261212_091638`. Columns are landmark ID, color,
estimated x/y in metres, and observation count. It contains 218 landmarks,
including 207 blue/yellow boundary cones. No referee geometry or reference
odometry was used to create it, and the runtime never loads this fixture.

The map exposes a 7.08 m longitudinal gap between otherwise aligned gates.
This previously failed closure because the 6 m cross-track edge-width limit
was also used as the along-track seam limit. The complete proposed centreline
has 1.43 m minimum sampled cone clearance. Replay must produce a cached route
under the independent 9 m seam limit, retaining tangent and clearance checks.
