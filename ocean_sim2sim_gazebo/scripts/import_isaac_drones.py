#!/usr/bin/env python3
"""Copy the Gazebo drone models of drone_grasp_rl (the single source) into ocean_sim2sim_gazebo/models.

drone_grasp_rl generates gz-sim model folders from its Isaac Lab drone USDs (scripts/build_drone_sdf.py):
  src/drone_grasp_rl/assets/data/drones/<drone>/gazebo/<model>/   model.sdf, model.config, flight.yaml, meshes/
They have the links, plugins and topics of iris_075, so the scene, the PX4 bridge and the tag follow use them as they
are (launch arg drone:=...). This script copies each folder unchanged (byte for byte) to models/<model>/ and adds

  SOURCE_README.md   the drone's README in drone_grasp_rl (shape source, frames, marker), unchanged
  SOURCE.md          where it came from (repository path, commit) and the license

so this repository runs without drone_grasp_rl. Do not edit the copied files: when drone_grasp_rl changes the models,
run this again (and the checks in docs/spry_plus.md).

  python3 scripts/import_isaac_drones.py --source ~/isaaclab_ws/drone_grasp_rl
  python3 scripts/import_isaac_drones.py --source ~/isaaclab_ws/drone_grasp_rl --check   # only compare
"""
import argparse
import filecmp
import shutil
import subprocess
import sys
from datetime import date
from pathlib import Path

DRONES_SUBDIR = Path('src/drone_grasp_rl/assets/data/drones')
# model folder name -> (folder in the drones data dir, README of the drone)
MODELS = {
    'spry_plus': ('spry_plus/gazebo/spry_plus', 'spry_plus/README.md'),
    'spry_plus_aruco': ('spry_plus/gazebo/spry_plus_aruco', 'spry_plus/README.md'),
}
MODELS_DIR = Path(__file__).resolve().parents[1] / 'models'
ADDED = ('SOURCE.md', 'SOURCE_README.md')


def drones_dir(path):
    p = Path(path).expanduser().resolve()
    for cand in (p / DRONES_SUBDIR, p):
        if all((cand / src / 'model.sdf').is_file() for src, _ in MODELS.values()):
            return cand
    sys.exit(f'no {", ".join(s for s, _ in MODELS.values())} (model.sdf) under {p} or {p / DRONES_SUBDIR}')


def git_info(path):
    def run(*a):
        r = subprocess.run(['git', '-C', str(path), *a], capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else ''
    commit = run('rev-parse', '--short', 'HEAD')
    if not commit:
        return 'not a git checkout'
    dirty = run('status', '--porcelain', '--', '.')
    return f"{run('rev-parse', '--abbrev-ref', 'HEAD')} @ {commit}" + (' (uncommitted changes)' if dirty else '')


def source_md(name, src_rel, readme_rel, commit):
    return f"""# {name}: copied from drone_grasp_rl (do not edit)

| | |
|---|---|
| Source | drone_grasp_rl `{DRONES_SUBDIR / src_rel}/` (generated there by `scripts/build_drone_sdf.py` from the Isaac Lab USD) |
| Commit | {commit} |
| Copied | {date.today().isoformat()} by `ocean_sim2sim_gazebo/scripts/import_isaac_drones.py` (files unchanged) |
| `SOURCE_README.md` | drone_grasp_rl `{DRONES_SUBDIR / readme_rel}` (unchanged; its paths are drone_grasp_rl paths) |
| License | Apache-2.0, like this repository: the drone model is the author's own (measurements and photos, no third-party geometry), released under Apache-2.0 by the author (2026-12-28) |

Use: `ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone:={name}`, see `docs/spry_plus.md`.
To update: run the import script again; it replaces this folder.
"""


def files(d):
    return sorted(str(p.relative_to(d)) for p in d.rglob('*') if p.is_file())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--source', required=True, help='drone_grasp_rl checkout (or its assets/data/drones folder)')
    ap.add_argument('--check', action='store_true', help='only report whether the copies are up to date')
    a = ap.parse_args()
    src_root = drones_dir(a.source)
    commit = git_info(src_root)
    print(f'source: {src_root} ({commit})')

    stale = False
    for name, (src_rel, readme_rel) in MODELS.items():
        src, dst = src_root / src_rel, MODELS_DIR / name
        want = files(src)
        if a.check:
            have = [f for f in files(dst) if f not in ADDED] if dst.is_dir() else []
            diff = sorted(set(want) ^ set(have))
            diff += [f for f in want if f in have and not filecmp.cmp(src / f, dst / f, shallow=False)]
            readme_ok = (dst / 'SOURCE_README.md').is_file() and filecmp.cmp(
                src_root / readme_rel, dst / 'SOURCE_README.md', shallow=False)
            if diff or not readme_ok:
                stale = True
                print(f'{name}: OUT OF DATE ({len(diff)} files differ{"" if readme_ok else ", SOURCE_README.md"}): '
                      + ', '.join(diff[:8]) + (' ...' if len(diff) > 8 else ''))
            else:
                print(f'{name}: up to date ({len(want)} files)')
            continue
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
        shutil.copyfile(src_root / readme_rel, dst / 'SOURCE_README.md')
        (dst / 'SOURCE.md').write_text(source_md(name, src_rel, readme_rel, commit), encoding='utf-8')
        size = sum((dst / f).stat().st_size for f in files(dst)) / 1e6
        print(f'{name}: copied {len(want)} files ({size:.1f} MB) -> {dst.relative_to(MODELS_DIR.parents[1])}')
    if a.check and stale:
        sys.exit(1)


if __name__ == '__main__':
    main()
