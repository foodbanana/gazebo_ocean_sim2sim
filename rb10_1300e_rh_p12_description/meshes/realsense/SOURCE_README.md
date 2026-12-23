# Intel RealSense camera bodies (D456, D435i)

Source files for the wrist camera USDs of v2 (`assets/cameras.py`, `scripts/build_camera_usd.py`), copied unchanged
from the ROS 2 Jazzy package `realsense2_description` 4.58.4 (Apache License 2.0, `LICENSES/`):

| file | use |
|---|---|
| `urdf/_d455.urdf.xacro`, `meshes/d455.stl` | D456 body. The D456 is a D455 in an IP65 housing: the D400 datasheet shows both with the same drawing (Fig. 10-12 / 10-15, MD0645501 Rev 02), so the same housing (124 x 29 x 26 mm), lenses and rear screws (2 x M4, 95 mm apart) |
| `urdf/_d435.urdf.xacro`, `meshes/d435.dae` | D435i body (the D435i has the D435 housing; same file as `../ur5_rh_p12_d435i/meshes/realsense/d435.dae`) |

The builder reads the numeric xacro properties (lens offsets, housing size, glass offsets) instead of copying them by
hand, and checks the mesh bounding box against the housing size.

Mechanical values used with them (RealSense D400 Series Product Family Datasheet, Rev 023, March 2026,
doc. 337029-017): rear screws D456 2 x M4, 95 mm, max insertion 4 mm (Fig. 10-15); D435i 2 x M3, 45 mm, max insertion
3 mm, 0.4 N·m (Fig. 10-9); both symmetric about the housing center at mid-height. Weights 116 g / 75 g (3.8.1).

Rebuild (from the repository root, no ROS needed):

    uv run python scripts/build_camera_usd.py
