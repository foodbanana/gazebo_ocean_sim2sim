#!/usr/bin/env python3
"""Copy the RB10-1300E wrist assembly from drone_grasp_rl (the single source) into this package.

The source is the generated assembly URDF of drone_grasp_rl (scripts/build_arm_assembly_urdf.py):
  src/drone_grasp_rl/assets/data/source/rb10_1300e_rh_p12_d456/urdf/rb10_1300e_rh_p12_d456.urdf
plus the meshes it points to (relative paths into the sibling source folders). This script

  - copies every referenced mesh to meshes/<part>/... (and each part's LICENSES/ and README.md),
  - writes urdf/rb10_1300e_rh_p12_d456.urdf.xacro: the URDF unchanged except
      mesh paths   -> package://rb10_1300e_rh_p12_description/meshes/...
      gripper joint efforts -> xacro args gripper_effort_limit (rh_r1_joint) / gripper_mimic_effort_limit (mimics),
                     default = the source value (the Gazebo launch lowers the driven joint, as for the UR5)
      + link wrist_camera_color_frame (Gazebo camera axes: x forward, z up) at the color optical frame origin, for the
        wrist camera sensor (the optical frame stays the image frame_id)
  - prints the source commit, the total mass and the changes.

Do not edit the generated files by hand: when drone_grasp_rl changes (e.g. RB10 N version values), run this again.

  python3 scripts/import_assembly.py --source ~/isaaclab_ws/drone_grasp_rl
  python3 scripts/import_assembly.py --source <...>/assets/data/source --check   # only compare, write nothing
"""
import argparse
import hashlib
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from datetime import date
from pathlib import Path

PKG = 'rb10_1300e_rh_p12_description'
ASSEMBLY = 'rb10_1300e_rh_p12_d456'
SOURCE_SUBDIR = Path('src/drone_grasp_rl/assets/data/source')
XACRO_NAME = f'{ASSEMBLY}.urdf.xacro'
GRIPPER_JOINT = 'rh_r1_joint'
CAMERA_OPTICAL = 'wrist_camera_color_optical_frame'
CAMERA_FRAME = 'wrist_camera_color_frame'


def source_dir(path):
    p = Path(path).expanduser().resolve()
    for cand in (p / SOURCE_SUBDIR, p):
        if (cand / ASSEMBLY / 'urdf' / f'{ASSEMBLY}.urdf').is_file():
            return cand
    sys.exit(f'no {ASSEMBLY}/urdf/{ASSEMBLY}.urdf under {p} or {p / SOURCE_SUBDIR}')


def git_info(path):
    def run(*a):
        r = subprocess.run(['git', '-C', str(path), *a], capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else ''
    commit = run('rev-parse', '--short', 'HEAD')
    if not commit:
        return 'not a git checkout'
    dirty = run('status', '--porcelain', '--', '.')
    return f"{run('rev-parse', '--abbrev-ref', 'HEAD')} @ {commit}" + (' (uncommitted changes)' if dirty else '')


def mesh_target(rel):
    """'../../rb10_1300e/meshes/visual/link0.dae' -> ('rb10_1300e', 'rb10_1300e/visual/link0.dae')."""
    parts = [s for s in Path(rel).parts if s not in ('..', '.')]
    part = parts[0]
    rest = parts[2:] if len(parts) > 2 and parts[1] == 'meshes' else parts[1:]
    return part, str(Path(part, *rest))


def total_mass(robot):
    return sum(float(m.get('value')) for m in robot.iter('mass'))


def build(src, pkg_dir):
    urdf_path = src / ASSEMBLY / 'urdf' / f'{ASSEMBLY}.urdf'
    text = urdf_path.read_text()
    robot = ET.fromstring(text)
    files, parts = {}, set()
    for mesh in robot.iter('mesh'):
        rel = mesh.get('filename')
        if rel.startswith('package://'):
            sys.exit(f'unexpected package:// mesh in the source: {rel}')
        part, target = mesh_target(rel)
        files[target] = (urdf_path.parent / rel).resolve()
        parts.add(part)
        mesh.set('filename', f'package://{PKG}/meshes/{target}')
    missing = [str(p) for p in files.values() if not p.is_file()]
    if missing:
        sys.exit('missing meshes: ' + ', '.join(missing))

    # gripper efforts -> xacro args (first declaration wins: the boat xacro sets the Gazebo values)
    efforts = {}
    for j in robot.findall('joint'):
        lim = j.find('limit')
        if lim is None:
            continue
        if j.get('name') == GRIPPER_JOINT:
            efforts['gripper_effort_limit'] = lim.get('effort')
            lim.set('effort', '$(arg gripper_effort_limit)')
        elif j.find('mimic') is not None and j.find('mimic').get('joint') == GRIPPER_JOINT:
            efforts.setdefault('gripper_mimic_effort_limit', lim.get('effort'))
            lim.set('effort', '$(arg gripper_mimic_effort_limit)')
    if set(efforts) != {'gripper_effort_limit', 'gripper_mimic_effort_limit'}:
        sys.exit(f'gripper joints not found ({GRIPPER_JOINT} and its mimic joints)')

    # camera frame for the Gazebo sensor: same origin as the optical frame, axes of the parent (ROS camera_link)
    opt = [j for j in robot.findall('joint') if j.find('child').get('link') == CAMERA_OPTICAL]
    if len(opt) != 1:
        sys.exit(f'no joint to {CAMERA_OPTICAL}')
    o = opt[0].find('origin')
    cam_parent = opt[0].find('parent').get('link')
    if any(e.get('name') == CAMERA_FRAME for e in robot.findall('link')):
        sys.exit(f'{CAMERA_FRAME} already in the source: drop the addition here')
    j = ET.SubElement(robot, 'joint', {'name': f'{CAMERA_FRAME}_joint', 'type': 'fixed'})
    ET.SubElement(j, 'origin', {'xyz': o.get('xyz'), 'rpy': '0 0 0'})
    ET.SubElement(j, 'parent', {'link': cam_parent})
    ET.SubElement(j, 'child', {'link': CAMERA_FRAME})
    ET.SubElement(robot, 'link', {'name': CAMERA_FRAME})

    ET.indent(robot, space='  ')
    body = '\n'.join(ET.tostring(robot, encoding='unicode').splitlines()[1:-1])   # children, indented, no root tag
    sha = hashlib.sha256(text.encode()).hexdigest()[:16]
    header = f'''<?xml version="1.0"?>
<!--
  GENERATED by {PKG}/scripts/import_assembly.py - do not edit by hand, run the script again.

  RB10-1300E (E model, temporary for the lab's RB10-1300 N arm) + wrist mount v2 + gripper bracket + RH-P12-RN(A)
  + RealSense D456 wrist camera. Source (single source of truth): drone_grasp_rl
    {SOURCE_SUBDIR / ASSEMBLY / 'urdf' / (ASSEMBLY + '.urdf')}
    {git_info(src)}, sha256 {sha}, imported {date.today().isoformat()}
  Total mass {total_mass(robot):.4f} kg. Root link link0 (base mount face, z = 0, x = forward), not welded to the world.
  Arm joints base, shoulder, elbow, wrist1, wrist2, wrist3; gripper rh_r1_joint + mimics rh_r2, rh_l1, rh_l2.

  Changes to the source: mesh paths (package://), gripper joint efforts as xacro args (source value as default),
  added link {CAMERA_FRAME} (Gazebo camera sensor axes, same origin as {CAMERA_OPTICAL}).
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="{robot.get('name')}">
  <xacro:arg name="gripper_effort_limit" default="{efforts['gripper_effort_limit']}"/>
  <xacro:arg name="gripper_mimic_effort_limit" default="{efforts['gripper_mimic_effort_limit']}"/>
'''
    xacro = header + body + '\n</robot>\n'

    extras = {}                                  # part LICENSES / README (copied next to its meshes)
    for part in sorted(parts):
        d = src / part
        if (d / 'LICENSES').is_dir():
            for f in sorted((d / 'LICENSES').iterdir()):
                extras[str(Path(part, 'LICENSES', f.name))] = f
        if (d / 'README.md').is_file():
            extras[str(Path(part, 'SOURCE_README.md'))] = d / 'README.md'
    return xacro, files, extras, robot


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--source', required=True, help='drone_grasp_rl repository (or its assets/data/source folder)')
    ap.add_argument('--package', default=str(Path(__file__).resolve().parents[1]), help='this package (default)')
    ap.add_argument('--check', action='store_true', help='only report whether the package is up to date')
    a = ap.parse_args()
    src, pkg = source_dir(a.source), Path(a.package)
    xacro, files, extras, robot = build(src, pkg)
    out = pkg / 'urdf' / XACRO_NAME

    def same(dst, srcf):
        return dst.is_file() and dst.read_bytes() == srcf.read_bytes()

    def strip_date(s):
        return '\n'.join(line for line in s.splitlines() if 'imported 20' not in line)

    stale = []
    if not (out.is_file() and strip_date(out.read_text()) == strip_date(xacro)):
        stale.append(str(out.relative_to(pkg)))
    copies = {**{f'meshes/{t}': s for t, s in files.items()}, **{f'meshes/{t}': s for t, s in extras.items()}}
    stale += [t for t, s in copies.items() if not same(pkg / t, s)]
    print(f'source {src} ({git_info(src)})')
    print(f'{len(files)} meshes, {len(extras)} license/readme files, total mass {total_mass(robot):.4f} kg')
    if a.check:
        print('up to date' if not stale else 'OUT OF DATE: ' + ', '.join(stale))
        sys.exit(1 if stale else 0)
    for t, s in copies.items():
        (pkg / t).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(s, pkg / t)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(xacro)
    print(f'wrote {out.relative_to(pkg)}' + (f' and {len(stale)} changed files' if stale else ' (no change)'))


if __name__ == '__main__':
    main()
