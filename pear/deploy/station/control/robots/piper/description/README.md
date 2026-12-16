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
inter-arm pairs. Folded recovery checks collision clearance at the commanded
target and measured handoff only. A still-folded peer may have a smaller
shoulder-to-pitch gap. The software does not check the starting pose,
intermediate positions or differences in progress between arms during
recovery. Passing the endpoint checks cannot establish clearance along
the motion. The two CAN buses can deliver their commands at different times.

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

## IK panel

The browser uses a separate visual model built from the same AgileX revision and MIT license above.
The build combines `piper_description.urdf`, `piper_with_gripper_description.xacro` and their DAE
visuals into a single compressed GLB. It retains the URDF axes (Z up, meters), original joint origins,
part colors and split normals. Each revolute link turns around its local Z axis. The mirrored finger
frames move by half the opening each. The station supplies the base offsets, flange rotation and TCP.
The model represents the standard gripper. A custom TCP changes the displayed tool frame only.

The checked-in browser asset needs no ROS installation or network access. To rebuild it, use
a Python environment with NumPy, SciPy, pycollada 0.9.3 and trimesh 5.1.0. Run from the repository root.

```bash
python scripts/install/piper/build_visual_model.py "$URDF_REPO/piper" pear/deploy/station/gui/page/src/piper.glb.gz
cd pear/deploy/station/gui/page
npm run build
npm run check-bundle
```
