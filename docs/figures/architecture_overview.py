#!/usr/bin/env python3
"""Regenerate docs/figures/architecture_overview.svg, the README's high-level architecture figure.

A simplified block diagram of the main components and their relationships. The node-level graph
(topics, actions, TF) is in docs/ARCHITECTURE.md. Text is stored as paths, the background is
white and the output carries no timestamp, so the file renders the same everywhere and a rerun
gives an identical file (trailing whitespace is stripped):

    python3 docs/figures/architecture_overview.py

Requires matplotlib. Pass a .png path as the first argument to write a raster preview instead.
"""
import io
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE / 'architecture_overview.svg'

W, H = 950, 500                       # canvas in drawing units (y grows downward)
TEXT, MUTED = '#1b2430', '#55606e'
UP_FILL, UP_EDGE = '#eef2f6', '#7a8794'       # existing frameworks
OUR_FILL, OUR_EDGE = '#fff1e3', '#e85d04'     # developed for this project
CMD = '#e85d04'

# name: (x, y, w, h, title, subtitle, ours, dashed)
BOXES = {
    'carto': (30, 30, 200, 70, 'Cartographer', 'offline mapping', False, True),
    'loc': (330, 30, 220, 70, 'Map server + AMCL', 'localization', False, False),
    'rviz': (710, 30, 210, 70, 'RViz', 'visualization', False, False),
    'gz': (30, 180, 200, 100, 'Gazebo Classic', 'TurtleBot3 · LiDAR · camera', False, False),
    'nav': (330, 180, 220, 100, 'Nav2', 'planning · control · recovery', False, False),
    'mm': (710, 180, 210, 100, 'Warehouse mission\nsupervisor', None, True, False),
    'det': (330, 340, 220, 70, 'ArUco station\ndetector', None, True, False),
}


def side(name, where, frac=0.5):
    x, y, w, h = BOXES[name][:4]
    return {'top': (x + w * frac, y), 'bottom': (x + w * frac, y + h),
            'left': (x, y + h * frac), 'right': (x + w, y + h * frac)}[where]


def draw_box(ax, x, y, w, h, title, subtitle, ours, dashed):
    ax.add_patch(FancyBboxPatch(
        (x, y), w, h, boxstyle='round,pad=0,rounding_size=10',
        fc=OUR_FILL if ours else UP_FILL, ec=OUR_EDGE if ours else UP_EDGE,
        lw=3.0 if ours else 1.3, ls=(0, (4, 3)) if dashed else '-', zorder=2))
    cy = y + h / 2 - (9 if subtitle else 0)
    ax.text(x + w / 2, cy, title, ha='center', va='center', fontsize=12.5,
            fontweight='bold', color=TEXT, linespacing=1.15, zorder=3)
    if subtitle:
        ax.text(x + w / 2, y + h / 2 + 15, subtitle, ha='center', va='center',
                fontsize=10, color=MUTED, zorder=3)


def arrow(ax, path, label=None, at=None, kind='data', ha='center'):
    colour = CMD if kind == 'command' else MUTED
    lw = 3.2 if kind == 'command' else 1.4
    ls = (0, (4, 3)) if kind == 'monitor' else '-'
    for a, b in zip(path[:-2], path[1:-1]):          # straight polyline legs
        ax.plot([a[0], b[0]], [a[1], b[1]], color=colour, lw=lw, ls=ls, zorder=1,
                solid_capstyle='butt')
    ax.add_patch(FancyArrowPatch(path[-2], path[-1], arrowstyle='-|>',
                                 mutation_scale=16 if kind == 'command' else 13,
                                 color=colour, lw=lw, ls=ls, zorder=1, shrinkA=0, shrinkB=1))
    if label:
        ax.text(*at, label, ha=ha, va='center', fontsize=10,
                color=CMD if kind == 'command' else TEXT,
                fontweight='bold' if kind == 'command' else 'normal', zorder=4,
                bbox=dict(boxstyle='round,pad=0.18', fc='white', ec='none'))


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    plt.rcParams['svg.hashsalt'] = 'architecture_overview'
    plt.rcParams['svg.fonttype'] = 'path'
    fig = plt.figure(figsize=(W / 100, H / 100))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis('off')
    fig.patch.set_facecolor('white')

    for spec in BOXES.values():
        draw_box(ax, *spec)

    arrow(ax, [side('carto', 'right'), side('loc', 'left')], 'saved map', (280, 52))
    arrow(ax, [side('gz', 'top', 0.75), side('loc', 'bottom', 0.2)], 'scan · odometry',
          (230, 140))
    arrow(ax, [side('loc', 'bottom', 0.6), side('nav', 'top', 0.6)], 'map · pose (TF)',
          (472, 140), ha='left')
    arrow(ax, [side('gz', 'right', 0.3), side('nav', 'left', 0.3)], 'scan', (280, 198))
    arrow(ax, [side('nav', 'left', 0.7), side('gz', 'right', 0.7)], 'velocity\ncommands',
          (280, 262))
    arrow(ax, [side('mm', 'left', 0.3), side('nav', 'right', 0.3)], 'NavigateToPose',
          (630, 196), kind='command')
    arrow(ax, [side('nav', 'right', 0.7), side('mm', 'left', 0.7)], 'lifecycle ·\naction status',
          (630, 262), kind='monitor')
    arrow(ax, [side('gz', 'bottom', 0.5), (130, 375), side('det', 'left')], 'camera images',
          (130, 318))
    arrow(ax, [side('det', 'right'), (780, 375), side('mm', 'bottom', 0.333)], 'stamped detections',
          (780, 318))
    arrow(ax, [side('gz', 'bottom', 0.2), (70, 445), (871.7, 445), side('mm', 'bottom', 0.77)],
          'odometry', (460, 445), kind='monitor')
    arrow(ax, [side('loc', 'right'), side('rviz', 'left')], None, None, kind='monitor')

    # Legend
    lx, ly = 30, 482
    ax.add_patch(FancyBboxPatch((lx, ly - 8), 26, 16, boxstyle='round,pad=0,rounding_size=4',
                                fc=OUR_FILL, ec=OUR_EDGE, lw=2.5))
    ax.text(lx + 36, ly, 'developed for this project', va='center', fontsize=10, color=TEXT)
    ax.plot([lx + 250, lx + 290], [ly, ly], color=CMD, lw=3.2)
    ax.text(lx + 300, ly, 'command (Nav2 action)', va='center', fontsize=10, color=TEXT)
    ax.plot([lx + 480, lx + 520], [ly, ly], color=MUTED, lw=1.4)
    ax.text(lx + 530, ly, 'data', va='center', fontsize=10, color=TEXT)
    ax.plot([lx + 590, lx + 630], [ly, ly], color=MUTED, lw=1.4, ls=(0, (4, 3)))
    ax.text(lx + 640, ly, 'monitoring / display', va='center', fontsize=10, color=TEXT)

    if out.suffix == '.svg':
        # matplotlib ends many SVG lines with a space. Strip it so the file passes
        # `git diff --check`; a line break is equivalent whitespace in SVG path data.
        buf = io.StringIO()
        fig.savefig(buf, format='svg', facecolor='white', metadata={'Date': None})
        lines = buf.getvalue().splitlines()
        out.write_text('\n'.join(line.rstrip() for line in lines) + '\n', encoding='utf-8')
    else:
        fig.savefig(out, facecolor='white', metadata={'Software': None}, dpi=100)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
