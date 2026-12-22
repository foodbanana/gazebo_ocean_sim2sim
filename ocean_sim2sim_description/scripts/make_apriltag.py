#!/usr/bin/env python3
# =============================================================
# make_apriltag.py - texture + mesh of an AprilTag plate for Gazebo (urdf/apriltag.xacro, docs/apriltag.md)
#
#   Writes <out>/tag36h11_<id>.png (the tag with one white quiet-zone cell around it), .mtl and .obj:
#   a unit box (-0.5 .. 0.5 on every axis) whose top face (+z) carries the texture (image top = +x, image right = -y)
#   and whose other faces are white. apriltag.xacro scales it to the plate size and thickness.
#   Codes: OpenCV cv2.aruco DICT_APRILTAG_36h11 (the AprilTag 3 tag36h11 family).
#   Grid: 10 x 10 cells = 1 white quiet zone + 1 black border + 6 x 6 data + 1 black border + 1 white quiet zone.
#   The tag size of AprilTag detectors (apriltag_ros "size") = the black square = 8 of the 10 cells.
#
#   python3 make_apriltag.py --id 0 [--px-per-cell 64] [--out ../meshes/apriltag]
# =============================================================
import argparse
import os

import cv2
import numpy as np

CELLS_TAG = 8          # black square incl. its border (6 data + 2 border cells)
CELLS_ALL = 10         # + one white quiet-zone cell on each side


def main():
    ap = argparse.ArgumentParser(description='AprilTag tag36h11 plate texture + mesh for Gazebo')
    ap.add_argument('--id', type=int, default=0)
    ap.add_argument('--px-per-cell', type=int, default=64)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'apriltag'))
    a = ap.parse_args()
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)   # OpenCV >= 4.6 and 4.7+ APIs below
    if not 0 <= a.id < len(d.bytesList):
        raise SystemExit(f'tag36h11 ids are 0 .. {len(d.bytesList) - 1}')
    c = a.px_per_cell
    if hasattr(cv2.aruco, 'generateImageMarker'):
        tag = cv2.aruco.generateImageMarker(d, a.id, CELLS_TAG * c, borderBits=1)
    else:
        tag = cv2.aruco.drawMarker(d, a.id, CELLS_TAG * c, borderBits=1)
    img = np.full((CELLS_ALL * c, CELLS_ALL * c), 255, np.uint8)
    img[c:c + CELLS_TAG * c, c:c + CELLS_TAG * c] = tag
    # self check: OpenCV finds this id again in the written image
    if hasattr(cv2.aruco, 'ArucoDetector'):
        _, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(img)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(img, d, parameters=cv2.aruco.DetectorParameters_create())
    if ids is None or list(ids.flatten()) != [a.id]:
        raise SystemExit(f'self check failed: detected {ids}')
    os.makedirs(a.out, exist_ok=True)
    name = f'tag36h11_{a.id:05d}'
    cv2.imwrite(os.path.join(a.out, name + '.png'), img)
    with open(os.path.join(a.out, name + '.mtl'), 'w') as f:
        f.write(f'# AprilTag tag36h11 id {a.id} plate (make_apriltag.py)\n'
                'newmtl tag\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nNs 1\nillum 1\nmap_Kd ' + name + '.png\n\n'
                'newmtl plate\nKa 1 1 1\nKd 0.95 0.95 0.95\nKs 0 0 0\nNs 1\nillum 1\n')
    # unit box. Top face texture: u = image column (right = -y), v = image row from the bottom (top of image = +x)
    v = [(-0.5, -0.5, -0.5), (0.5, -0.5, -0.5), (0.5, 0.5, -0.5), (-0.5, 0.5, -0.5),
         (-0.5, -0.5, 0.5), (0.5, -0.5, 0.5), (0.5, 0.5, 0.5), (-0.5, 0.5, 0.5)]
    with open(os.path.join(a.out, name + '.obj'), 'w') as f:
        f.write(f'# AprilTag tag36h11 id {a.id} plate, unit box, texture on +z (make_apriltag.py)\nmtllib {name}.mtl\n')
        for p in v:
            f.write('v %g %g %g\n' % p)
        # uv of top corners: (+x,+y)->(0,1), (+x,-y)->(1,1), (-x,-y)->(1,0), (-x,+y)->(0,0)
        f.write('vt 0 1\nvt 1 1\nvt 1 0\nvt 0 0\n')
        f.write('vn 0 0 1\nvn 0 0 -1\nvn 1 0 0\nvn -1 0 0\nvn 0 1 0\nvn 0 -1 0\n')
        f.write('usemtl tag\n')
        f.write('f 7/1/1 8/4/1 5/3/1\nf 7/1/1 5/3/1 6/2/1\n')       # top (+z), counter-clockwise seen from above
        f.write('usemtl plate\n')
        f.write('f 1//2 3//2 2//2\nf 1//2 4//2 3//2\n')             # bottom
        f.write('f 2//3 3//3 7//3\nf 2//3 7//3 6//3\n')             # +x
        f.write('f 1//4 5//4 8//4\nf 1//4 8//4 4//4\n')             # -x
        f.write('f 3//5 4//5 8//5\nf 3//5 8//5 7//5\n')             # +y
        f.write('f 1//6 2//6 6//6\nf 1//6 6//6 5//6\n')             # -y
    print(f'{a.out}/{name}.png / .mtl / .obj: tag36h11 id {a.id}, {img.shape[1]} px, self check ok')


if __name__ == '__main__':
    main()
