# Blender sources

`.blend` files are Git LFS tracked. Install LFS before committing here.

## What Blender is for in this project

**Mesh reduction.** The URDF's visual meshes total ~474k triangles, and
`L5.STL` alone is 315k of them (15.7 MB). That is far more than a dashboard
viewport needs. Decimating these is the main job.

**A rig, not animation clips.** The distinction matters:

- A *rig* is pivots at the joint locations with the meshes parented to them, and
  no keyframes. Unity sets the rotations directly from the six angles
  `arm_sim` emits, and all six joints work as soon as the rig exists.
- *Clips* are baked keyframed motion. Unity plays them along a timeline, so
  responding to keystrokes means scrubbing clip time. That works for one or two
  joints but does not extend — you cannot reach an arbitrary combination of six
  joint angles by blending canned clips without layers and avatar masks.

Go with the rig.

## Do not re-derive the joint axes by eye

`rover_workspace/src/arm_urdf/urdf/uorover_ik_urdf.urdf` already has exact joint
origins and axes, generated from the SolidWorks mates, and verified against the
current CAD to ~3 mm (see the root README). Unity's URDF Importer builds the
hierarchy from that file automatically.

So if Blender is used for the rig too, match the URDF's origins rather than
placing pivots by hand, or the two will disagree and the viewport will not
match the real arm's kinematics.

## Source CAD

The original exports live outside this repo:

```
UOR25-RA-0-A-001-Main-win11.STEP   23 MB   full named assembly tree
UOR25-RA-0-A-001-Main-win11.obj    52 MB   199 unnamed objects, Y-up
```

Prefer the STEP if a part ever needs re-deriving: it carries the real assembly
names (`UOR23-ARM-0-A-002-BASE`, `UOR24-ARM-3-A-001-Lower_Arm`,
`UOR24-ARM-4-A-001-Upper_arm`, `UOR25-ARM-1-A-EE_ASSEMBLY`, ...), whereas the
OBJ has lost them to `empty_2` … `empty_200`. The OBJ also contains degenerate
faces that produce non-finite values when sampled.
