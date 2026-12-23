# ROBOTIS RH-P12-RN(A) gripper (standalone) — source description

This folder holds the source files the standalone gripper USD is converted from (v2 component; the v1 robot
`../ur5_rh_p12_d435i` is unchanged). With them, the conversion runs on any machine without ROS, xacro or the
original repositories.

## Contents

| Path | What | Origin | License |
|---|---|---|---|
| `urdf/rh_p12_rn_a.urdf` | Standalone URDF, root link `rh_p12_rn_base` | Expanded once from `data_collection_ur5_gripper` @ `50563c1` (branch `isaacsim_v6.1.0`), `isaacsim/ur5_rh_p12_description/urdf/rh_p12_rn_a.urdf.xacro` (macro `rh_p12_rn_a`), itself from ROBOTIS-GIT/open_manipulator @ `d31000d`, `open_manipulator_description/urdf/omy_f3m/rh_p12_rn_a.urdf.xacro` | Apache-2.0 |
| `meshes/*.stl` | Gripper meshes (base, r1, r2, l1, l2), visual and collision | ROBOTIS-GIT/open_manipulator @ `d31000d` (`open_manipulator_description/meshes/rh_p12_rn_a/`), byte-identical to `../ur5_rh_p12_d435i/meshes/rh_p12_rn_a/` | Apache-2.0, see `LICENSES/open_manipulator_LICENSE.txt` |

## How the URDF was made

The macro was expanded with `prefix = ""` and `mesh_dir = ../meshes`, and its mount joint (to the caller's parent
link) was removed, so `rh_p12_rn_base` is the root link. Nothing else changed: the links and joints are
identical to the gripper part of `../ur5_rh_p12_d435i/urdf/ur5_rh_p12_d435i.urdf` (checked element by element).

Changes the source macro already had relative to ROBOTIS's original:

- inertia tensors recomputed from the STL meshes (uniform density, original masses); the original 1e-6 placeholders
  made PhysX unstable
- a massless TCP frame `rh_p12_rn_tcp` at z = 0.11 m between the finger pads

## Frames and joints

- `rh_p12_rn_base`: mount face at z = 0, +z toward the fingertips, +-y finger opening direction. The v2 arm
  assembly attaches this link to the flange (plus adapter) with one fixed joint.
- `rh_r1_joint` (driven): 0 (open) ~ 1.1351 rad (closed); the real raw command 0 ~ 1150 maps linearly.
- `rh_r2`, `rh_l1`, `rh_l2`: mimic `rh_r1_joint`, multiplier 1 (no `_joint` suffix, as in v1). Parallel fingers:
  the real gripper's passive adaptive joints are not modelled.
- `rh_p12_rn_tcp` is massless, so it becomes a plain Xform. In Isaac Lab use `rh_p12_rn_base` + 0.11 m along z.

## Known gaps

- Total mass 0.416 kg (base 0.236 + 2 x 0.068 + 2 x 0.022); ROBOTIS lists 500 g. The 84 g difference (fingertips,
  cable, or different original values) is not resolved.
- Max gripping force 170 N in the ROBOTIS spec does not say per finger or total.
- No finger pads; contact friction is set by the scene, not here.

## Converted USD

```bash
uv run --extra isaacsim python scripts/convert_assets.py --assets rh_p12_rn_a
```

writes `assets/data/robots/rh_p12_rn_a/rh_p12_rn_a/rh_p12_rn_a.usda` (committed, Git LFS) with the same options as
the v1 robot (no fixed-joint merging, no collision from visuals, convex-hull colliders, no self collision, base not
fixed at import; position drives with zero gains, the gains come from `assets/grippers.py`). The script then
stiffens the mimic coupling in the `mujoco` physics variant for Newton. Check the result with

```bash
uv run --extra isaacsim python scripts/check_gripper.py --backend isaacsim_physx
uv run python scripts/check_gripper.py --backend newton_mjwarp
```
