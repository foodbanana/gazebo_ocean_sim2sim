# Rainbow Robotics RB10-1300 arm (E-series model) — source description

This folder holds the source files the standalone RB10 USD is converted from (v2 component; the v1 UR5 robot is
unchanged). With them, the conversion runs on any machine without ROS, xacro or the original repositories.

The name says which model this is: **`rb10_1300e`**, the official E-series description. The lab's real arm is the
older **N version** (serial R1013-2108006, made 2021-08). Rainbow Robotics has no N-version URDF, manual or SDK and
said to use the published files (support emails, 2026-12). Where the two may differ is listed under *Known gaps*.

## Contents

| Path | What | Origin | License |
|---|---|---|---|
| `urdf/rb10_1300e.urdf` | Arm URDF, root link `link0` | RainbowRobotics/rbpodo_ros2 @ `5e8294a`, `rbpodo_description/robots/rb10_1300e.urdf` (xacro output), changed as below | Apache-2.0 |
| `meshes/visual/link0..6.dae` | Visual meshes (Collada, with the official colours) | same commit, `rbpodo_description/meshes/rb10_1300e/visual/` (byte-identical) | Apache-2.0 |
| `meshes/collision/link0..6.stl` | Collision meshes | same commit, `rbpodo_description/meshes/rb10_1300e/collision/` (byte-identical) | Apache-2.0 |
| `LICENSES/rbpodo_ros2_LICENSE.txt` | License text | `rbpodo_description/LICENSE` | Apache-2.0 |

## Changes to the official URDF

| What | Official | Here | Why |
|---|---|---|---|
| mesh paths | `package://rbpodo_description/meshes/rb10_1300e/...` | `../meshes/...` | no ROS package lookup |
| joint position limits | +-3.14 rad all joints | +-6.2832 rad, elbow +-2.8798 rad (+-165 deg) | RB10-1300 spec (+-360 deg, elbow +-165 deg); the same values as the lab's earlier `rb10_ws` description |
| joint velocity | 3.14 rad/s | 3.14159 rad/s | 180 deg/s spec |
| joint effort | 1000 N·m (placeholder) | 433 / 433 / 204 / 70 / 70 / 70 N·m | official maximum torque (Rainbow Robotics support, 2026-12); rated 281 / 281 / 140 / 51 / 51 / 51 N·m |
| `link0` inertial | none | 2.9 kg at z 0.05 m, solid cylinder r 0.098 m h 0.1 m (Ixx = Iyy 0.00938, Izz 0.01393) | **estimate**: E spec 37.1 kg minus the link masses 34.195 kg. Only matters for a moving base (Stewart top plate) |
| `ros2_control` block | mock hardware | removed | not a robot description |

Link masses, inertias, joint origins, axes and the massless `tcp` link (link6 + 0.1153 m along -y = the default
TCP, 1 mm short of the flange face) are unchanged.

Checked before copying (2026-12-23): the local `~/rb10_ws` copy of rbpodo_ros2 equals GitHub HEAD `5e8294a`; the
lab's earlier `rb10_ws` URDF / Gazebo SDF have the same kinematics and meshes as the official file (forward
kinematics equal at zero and at [0, -30, 90, 30, 90, 0] deg: flange at (0, -0.27155, 1.497) m), but their efforts
330 / 330 / 150 / 56 N·m were estimates. The official dimension drawing (A-I: 1300, 197, 612.7, 570.15, 117.15,
187.5, 151.4, 117.15, 115.3 mm) matches this URDF except G (wrist1 lateral offset), see below.

## Frames and joints

- `link0`: base mount face at z = 0, +z up. Joint order `base`, `shoulder`, `elbow`, `wrist1`, `wrist2`, `wrist3`
  (Control Box J0..J5). All zero = arm straight up, flange at (0, -0.2716, 1.497) m.
- Tool flange: `link6` + (0, -0.1153, 0) m (Control Box default TCP; the physical spigot face is 1.0 mm further
  in the mesh and in the official STEP), tool axis link6 -y. ISO 9409-1-50-4-M6 (same as UR5), see
  `assets/wrist_mount_v2.py`. `tcp` is massless, so it becomes a plain Xform in the USD; in Isaac Lab use
  `RB10_1300E_FLANGE_BODY_NAME` + `RB10_1300E_FLANGE_OFFSET_POS` (`assets/arms.py`).

## Known gaps (N arm vs this model)

- **wrist1 lateral offset**: 148.4 mm here (E model); the U model `rb10_1300e_u` and the current dimension drawing
  have 151.4 mm (G). Everything else in the E and U files is identical. Which one the N arm has is unknown (3 mm
  sideways at the flange). Check on the real arm: `rb10_tools probe` in `rb10_ws` (Control Box TCP vs this FK), or
  ask Rainbow Robotics.
- **mass**: this model 37.1 kg (E spec); the N arm nameplate says 33 kg. Link masses and inertias are E values;
  randomize them in training until the arm is identified.
- **dynamics**: no armature (gear ratio 100:1 is known, rotor inertia is not) and no joint friction. Rainbow
  Robotics' mechanical team was to answer later.
- **acceleration limit**: not published; the real controller limits it, the simulation does not.
- Collision meshes become one convex hull per link (conversion option), so concave regions (elbow recess, wrist
  housings) are filled.

## Converted USD

```bash
uv run --extra isaacsim python scripts/convert_assets.py --assets rb10_1300e
```

writes `assets/data/robots/rb10_1300e/rb10_1300e/rb10_1300e.usda` (committed, Git LFS) with the same options as
the other robots (no fixed-joint merging, no collision from visuals, convex-hull colliders, no self collision in the
USD (`assets/arms.py` turns it on), base not fixed at import; position drives with zero gains, the gains come from
`assets/arms.py`). The `.dae` visuals keep their materials.

Checks: `scripts/check_arm.py` (names, mass, limits, forward kinematics vs this URDF, gravity sag, step response,
jitter, speed limit) on PhysX and Newton. Gains: `scripts/compute_arm_gains.py`.
