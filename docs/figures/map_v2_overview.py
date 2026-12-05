#!/usr/bin/env python3
"""Regenerate docs/figures/map_v2_overview.png from files in this repository.

Shows the cell classes of warehouse_map_v2 (known-free, occupied, unknown), the four surveyed
station goals labelled in mission order, the start pose and, as thin lines, the floor markings
of the Gazebo floor mesh. Reads only repository files, resolved relative to this script:

    python3 docs/figures/map_v2_overview.py

Requires numpy, matplotlib, Pillow and PyYAML.

Provenance:
- Station goals are STATIONS_MAP in src/warehouse_bringup/warehouse_bringup/stations.py (the
  surveyed map-frame goals). Mission order and marker IDs follow WAYPOINTS in the same file;
  step 5 returns to the home dock.
- The start pose (spawn_entity.py arguments in warehouse_simulation_camera.launch.py) and the
  floor markings (GroundB_01 floor mesh) are in the Gazebo world frame and are drawn without
  transformation. Map and world frames agree within 0.71 deg / 4 cm
  (docs/validation/phase2b_slam_remap/REPORT.md).
"""
import ast
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.collections import PatchCollection  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch, Polygon, Rectangle  # noqa: E402
from PIL import Image  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
MAP_YAML = REPO / 'src/warehouse_bringup/maps/warehouse_map_v2.yaml'
STATIONS_PY = REPO / 'src/warehouse_bringup/warehouse_bringup/stations.py'
FLOOR_DAE = REPO / ('src/warehouse_gazebo/models/aws_robomaker_warehouse_GroundB_01/meshes/'
                    'aws_robomaker_warehouse_GroundB_01_visual.DAE')
CAMERA_LAUNCH = REPO / 'src/warehouse_bringup/launch/warehouse_simulation_camera.launch.py'
OUT = HERE / 'map_v2_overview.png'

# PGM values written by map_saver_cli for this map (trinary mode).
PGM_FREE, PGM_UNKNOWN, PGM_OCCUPIED = 254, 205, 0
FREE, UNKNOWN, OCCUPIED = 0, 1, 2

# Mission order and marker IDs (WAYPOINTS in stations.py), and where each label sits: just
# outside the map, beyond the wall that carries the station's marker.
STATION_LABELS = {
    'home_dock': ('1 Home charging dock (marker 0)\nstep 5 returns here', 'top'),
    'loading_zone': ('2 Loading zone\n(marker 1)', 'top'),
    'inventory_scan': ('3 Inventory scan station\n(marker 2)', 'bottom'),
    'dispatch_zone': ('4 Dispatch zone\n(marker 3)', 'bottom'),
}
ROS_FREE, ROS_UNKNOWN, ROS_OCCUPIED = '#ffffff', '#cdcdcd', '#000000'
STATION_COLOUR, START_COLOUR, MARKING_COLOUR = '#e85d04', '#0077b6', '#b5dcd4'
MARGIN = 2.2  # m of blank space above and below the map for the station labels


def load_map():
    meta = yaml.safe_load(MAP_YAML.read_text())
    img = np.array(Image.open(MAP_YAML.parent / meta['image']))
    unexpected = set(np.unique(img).tolist()) - {PGM_FREE, PGM_UNKNOWN, PGM_OCCUPIED}
    assert not unexpected, f'unexpected PGM values {unexpected}'
    cls = np.full(img.shape, UNKNOWN, dtype=np.uint8)
    cls[img == PGM_FREE] = FREE
    cls[img == PGM_OCCUPIED] = OCCUPIED
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    h, w = img.shape
    return cls, [ox, ox + w * res, oy, oy + h * res]


def load_stations():
    """STATIONS_MAP from stations.py, read as a literal (the module is not imported)."""
    for node in ast.parse(STATIONS_PY.read_text()).body:
        if isinstance(node, ast.Assign) and any(
                getattr(t, 'id', None) == 'STATIONS_MAP' for t in node.targets):
            return ast.literal_eval(node.value)
    raise RuntimeError('STATIONS_MAP not found')


def load_start_pose():
    """Spawn x, y passed to spawn_entity.py in the camera simulation launch file."""
    src = CAMERA_LAUNCH.read_text()
    x = float(re.search(r"'-x',\s*'([-0-9.]+)'", src).group(1))
    y = float(re.search(r"'-y',\s*'([-0-9.]+)'", src).group(1))
    return x, y


def load_floor_marking_triangles():
    """Triangles of the floor mesh's marking material (the one textured with GroundB_02.png)."""
    s = FLOOR_DAE.read_text()
    scale = float(re.search(r'<unit meter="([0-9.]+)"', s).group(1))

    def array(name):
        m = re.search(r'float_array id="[^"]*%s-array"[^>]*>([^<]*)' % name, s)
        return np.array(m.group(1).split(), dtype=float)

    pos = array('POSITION').reshape(-1, 3) * scale
    # material id -> effect -> image -> texture file
    images = dict(re.findall(r'<image id="([^"]+)"[^>]*>\s*<init_from>([^<]+)</init_from>', s))
    effects = {}
    for m in re.finditer(r'<effect id="([^"]+)-fx".*?<texture texture="([^"]+)"', s, re.S):
        effects[m.group(1)] = images[m.group(2)]
    tris = []
    for m in re.finditer(r'<triangles count="\d+" material="([^"]+)">.*?<p>([^<]*)</p>', s, re.S):
        if not effects.get(m.group(1), '').endswith('GroundB_02.png'):
            continue
        idx = np.array(m.group(2).split(), dtype=int).reshape(-1, 3, 3)[:, :, 0]
        tris.extend(pos[idx][:, :, :2])
    assert tris, 'no floor-marking triangles found'
    return tris


def main():
    cls, extent = load_map()
    stations = load_stations()
    assert set(stations) == set(STATION_LABELS), 'station names changed'
    start = load_start_pose()
    markings = load_floor_marking_triangles()

    fig, ax = plt.subplots(figsize=(8.5, 11))
    ax.imshow(cls, cmap=ListedColormap([ROS_FREE, ROS_UNKNOWN, ROS_OCCUPIED]), vmin=0, vmax=2,
              origin='upper', extent=extent, interpolation='nearest')
    border = ax.add_patch(Rectangle((extent[0], extent[2]), extent[1] - extent[0],
                                    extent[3] - extent[2], fill=False, ec='#666666', lw=0.8))
    lines = ax.add_collection(PatchCollection(
        [Polygon(tri, closed=True) for tri in markings], fc=MARKING_COLOUR, ec='none', lw=0))
    lines.set_clip_path(border)  # some marking lines run past the map edge

    for name, (x, y, yaw) in stations.items():
        text, side = STATION_LABELS[name]
        ax.plot(x, y, 'o', color=STATION_COLOUR, ms=7, zorder=5)
        ax.arrow(x, y, 0.6 * np.cos(np.radians(yaw)), 0.6 * np.sin(np.radians(yaw)),
                 head_width=0.2, color=STATION_COLOUR, zorder=5)
        ty = extent[3] + 0.5 if side == 'top' else extent[2] - 0.5
        ax.annotate(text, (x, y), xytext=(x, ty), ha='center',
                    va='bottom' if side == 'top' else 'top', fontsize=9, color='#7a3000',
                    arrowprops=dict(arrowstyle='-', color=STATION_COLOUR, lw=0.8,
                                    shrinkA=2, shrinkB=4), zorder=6)
    ax.plot(*start, '*', color=START_COLOUR, ms=15, mec='white', mew=0.6, zorder=5)

    ax.legend(handles=[
        Patch(fc=ROS_FREE, ec='#888888', label='known-free'),
        Patch(fc=ROS_OCCUPIED, label='occupied'),
        Patch(fc=ROS_UNKNOWN, label='unknown (unmapped)'),
        Patch(fc=MARKING_COLOUR, label='floor markings'),
        Line2D([], [], marker='o', ls='', color=STATION_COLOUR,
               label='station goal (arrow = heading)'),
        Line2D([], [], marker='*', ls='', ms=13, color=START_COLOUR, label='start pose'),
    ], loc='upper left', bbox_to_anchor=(1.02, 1.0), fontsize=9, frameon=False)
    ax.set_title('Occupancy map used for navigation, with station goals', fontsize=12, pad=10)
    ax.set_xlim(extent[0] - 0.3, extent[1] + 0.3)
    ax.set_ylim(extent[2] - MARGIN, extent[3] + MARGIN)
    ax.set_aspect('equal')
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.set_xticks(np.arange(-6, 6, 2))
    ax.set_yticks(np.arange(-10, 11, 5))
    ax.tick_params(length=3, labelsize=8, colors='#444444')
    ax.set_xlabel('x [m]', fontsize=9, color='#444444')
    ax.set_ylabel('y [m]', fontsize=9, color='#444444')
    fig.savefig(OUT, dpi=110, bbox_inches='tight', pad_inches=0.15,
                metadata={'Software': None})
    print(f'wrote {OUT.relative_to(REPO)}')


if __name__ == '__main__':
    main()
