# Piper geometry

The joint transforms and limits come from AgileX [agx_arm_urdf](https://github.com/agilexrobotics/agx_arm_urdf/tree/f6642ce0d7872c686f29c99e9e10cd23d1d49313/piper/urdf)
at f6642ce0d7872c686f29c99e9e10cd23d1d49313, under the included MIT license.
The two arms instantiate this same six-axis model. The URDF omits meshes, inertias
and actuated fingers. The standard grasp center is 4.5 + 138 mm along link6 Z.
Geometry settings replace the nominal tip distance and rotate a nonstandard
mount about the flange normal. Verify both against the physical pads.
The separate collision model includes the full finger travel and any configured camera mounts.

When two boxes on the same arm overlap, the checker refines selected pairs
with convex outer hulls in `clearance.json` (millimetres). Pairs without both
hulls retain the box result, as do the table, site obstacles, cameras and all
inter-arm pairs.

From the repository root, regenerate the asset with the pinned meshes and
the station environment, then compare the output before updating it.

```bash
python scripts/install/piper/build_collision_hulls.py "$URDF_REPO/piper/meshes" /tmp/piper-clearance.json
cmp /tmp/piper-clearance.json pear/deploy/station/control/robots/piper/description/clearance.json
```

The generator clips the STL triangles into slices, splits the two proximal
fork ears and verifies that every rounded convex hull encloses the vertices
of its clipped mesh. For the shoulder and wrist pitch housings it expands
the actual convex hull of each slice by at least 0.01 mm before rounding.
This avoids excess material between sampled support planes on curved faces.
These nominal housing surfaces do not measure cable
routing, case deformation, camera brackets or nonstandard finger pads.
