#!/usr/bin/env python3
"""Generate docs/img/pipeline-light.svg and pipeline-dark.svg (README "How it works").

GitHub shows README images as <img>, which cannot inherit the page's text colour, so the figure
is written twice (light / dark palette) and the README switches with <picture>.
Edit the boxes / arrows below, then run:  python3 docs/img/make_pipeline.py
"""
import os

W, H = 1010, 400
BW, BH = 130, 50                       # box size
COL = [40, 240, 440, 640, 840]         # box x positions (grid)
ROW = [50, 190, 330]                   # box y positions: estimate / decide / act

PALETTES = {
    'light': dict(fg='#1f2328', muted='#59636e', fill='#f6f8fa', stroke='#d1d9e0', accent='#cf222e'),
    'dark':  dict(fg='#e6edf3', muted='#9198a1', fill='#151b23', stroke='#3d444d', accent='#ff7b72'),
}

# name: (column, row, title, subtitle)
BOXES = {
    'lidar':   (0, 0, 'LiDAR', 'Seyond D1R'),
    'ground':  (1, 0, 'Ground filter', 'floor fit every scan'),
    'odom':    (2, 0, 'LiDAR odometry', 'GICP scan matching'),
    'ekf':     (3, 0, 'EKF', 'position + heading'),
    'imu':     (4, 0, 'IMU', 'BNO055'),
    'goal':    (0, 1, 'Goal', 'go_to.py'),
    'planner': (1, 1, 'Planner', 'planning map'),
    'control': (2, 1, 'Controller', 'local map'),
    'gate':    (2, 2, 'Safety gate', 'can only stop'),
    'motor':   (3, 2, 'Motor driver', 'speed control'),
    'truck':   (4, 2, 'DAC → remote', '→ truck'),
}


def box_xy(name):
    c, r, _, _ = BOXES[name]
    return COL[c], ROW[r]


def svg(p):
    out = []
    a = out.append
    a(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
      f'role="img" aria-label="How the truck drives: LiDAR and IMU give the position; the planner '
      f'and controller turn a goal into speed and steering; the safety gate reads LiDAR obstacles '
      f'directly and can stop the truck before the motor driver.">')
    a('<defs>')
    for key in ('fg', 'accent'):
        a(f'<marker id="arrow-{key}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
          f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{p[key]}"/></marker>')
    a('</defs>')
    font = 'font-family="-apple-system, Segoe UI, Helvetica, Arial, sans-serif"'

    def text(x, y, s, size=11, color=None, anchor='middle', weight='normal', italic=False):
        style = ' font-style="italic"' if italic else ''
        a(f'<text x="{x}" y="{y}" {font} font-size="{size}" font-weight="{weight}" '
          f'fill="{color or p["muted"]}" text-anchor="{anchor}"{style}>{s}</text>')

    def line(points, color='fg', arrow=True, dash=False, width=1.6):
        d = ' '.join(f'{x},{y}' for x, y in points)
        extra = ' stroke-dasharray="6 4"' if dash else ''
        m = f' marker-end="url(#arrow-{color})"' if arrow else ''
        a(f'<polyline points="{d}" fill="none" stroke="{p[color]}" stroke-width="{width}" '
          f'stroke-linejoin="round"{extra}{m}/>')

    # section headers
    text(40, 34, 'WHERE AM I?', 11, p['muted'], 'start', 'bold')
    text(40, 178, 'WHERE TO GO?', 11, p['muted'], 'start', 'bold')
    text(640, 318, 'MOVE', 11, p['muted'], 'start', 'bold')

    # ---- arrows (drawn first, boxes on top) ----
    y1, y2, y3 = ROW[0] + BH / 2, ROW[1] + BH / 2, ROW[2] + BH / 2
    # estimate row
    line([(170, y1), (238, y1)]); text(204, y1 - 8, 'scans 10 Hz')
    line([(370, y1), (438, y1)]); text(404, y1 - 8, 'points')
    line([(570, y1), (638, y1)]); text(604, y1 - 8, 'motion')
    line([(840, y1), (772, y1)]); text(806, y1 - 8, 'heading')
    # obstacles to both maps (planner + controller)
    gx = COL[1] + BW / 2                                   # 305
    line([(gx, ROW[0] + BH), (gx, ROW[1] - 2)])
    line([(gx, 145), (COL[2] + BW / 2, 145), (COL[2] + BW / 2, ROW[1] - 2)])
    a(f'<circle cx="{gx}" cy="145" r="3" fill="{p["fg"]}"/>')
    text(405, 138, 'obstacles')
    # pose: EKF -> controller (right side)
    ex = COL[3] + BW / 2                                   # 705
    line([(ex, ROW[0] + BH), (ex, y2), (COL[2] + BW + 2, y2)])
    text(ex + 8, 150, 'pose 30 Hz', anchor='start')
    # decide row (goal arrow broken where the bypass crosses it)
    line([(170, y2), (202, y2)], arrow=False)
    line([(218, y2), (238, y2)])
    text(186, y2 - 8, 'goal')
    line([(370, y2), (438, y2)]); text(404, y2 - 8, 'path'); text(404, y2 + 16, 'every 3 s')
    # controller -> gate
    cx = COL[2] + BW / 2                                   # 505
    line([(cx, ROW[1] + BH), (cx, ROW[2] - 2)]); text(cx + 8, 280, 'speed + steering, 10 Hz', anchor='start')
    # act row
    line([(570, y3), (638, y3)]); text(604, y3 - 8, 'allowed'); text(604, y3 + 16, 'or stop')
    line([(770, y3), (838, y3)]); text(804, y3 - 8, 'volts 50 Hz')
    # the point of the figure: the gate reads obstacles directly, bypassing the maps
    bx = 210
    line([(COL[1], ROW[0] + 38), (bx, ROW[0] + 38), (bx, y3), (COL[2] - 2, y3)], color='accent', width=2.2)
    text(325, y3 + 20, 'obstacle points, every scan (no map)', 11, p['accent'])

    # ---- boxes ----
    for name, (c, r, title, sub) in BOXES.items():
        x, y = COL[c], ROW[r]
        stroke = p['accent'] if name == 'gate' else p['stroke']
        sw = 2.2 if name == 'gate' else 1.2
        a(f'<rect x="{x}" y="{y}" width="{BW}" height="{BH}" rx="8" fill="{p["fill"]}" '
          f'stroke="{stroke}" stroke-width="{sw}"/>')
        text(x + BW / 2, y + 22, title, 13, p['fg'], weight='bold')
        text(x + BW / 2, y + 38, sub, 11)
    a('</svg>')
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    for name, palette in PALETTES.items():
        with open(os.path.join(here, f'pipeline-{name}.svg'), 'w') as f:
            f.write(svg(palette))
    print('wrote pipeline-light.svg, pipeline-dark.svg')
