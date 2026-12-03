#!/usr/bin/env python3
"""Make worlds/hendbot_arena.sdf from worlds/hendbot_empty.sdf + a walled room for SLAM.

An empty world gives the lidar nothing to see, so SLAM has nothing to match.
This room has walls, two half walls, pillars and boxes = lots of corners for the lidar.

Run from the package folder:  python3 tools/make_arena_world.py
"""
WALL_H = 1.0     # wall height (m) - well above the lidar (0.21 m)
WALL_T = 0.10    # wall thickness (m)
X0, X1 = -2.0, 8.0   # room inside, robot starts at (0, 0) facing +x
Y0, Y1 = -4.0, 4.0

WALL = '0.78 0.79 0.82'
STRIPE = '1.0 0.12 0.55'     # neon magenta line on top of every wall (visual only)
PILLAR = '0.0 0.85 0.9'      # cyan
BOX = '0.35 0.36 0.40'


def material(color, emissive=False):
    e = f'<emissive>{color} 1</emissive>' if emissive else ''
    return f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>{e}</material>'


def box_model(name, x, y, sx, sy, sz, color, yaw=0.0, stripe=False):
    top = ''
    if stripe:
        top = f"""
        <visual name="stripe">
          <pose>0 0 {sz / 2 + 0.001:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} 0.002</size></box></geometry>
          {material(STRIPE, True)}
        </visual>"""
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 {yaw:.3f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          {material(color)}
        </visual>{top}
      </link>
    </model>
"""


def pillar(name, x, y, r=0.15, h=WALL_H):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="v">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          {material(PILLAR)}
        </visual>
      </link>
    </model>
"""


def wall(name, xa, ya, xb, yb):
    """Straight wall between two points (axis aligned)."""
    cx, cy = (xa + xb) / 2, (ya + yb) / 2
    sx = abs(xb - xa) + WALL_T
    sy = abs(yb - ya) + WALL_T
    return box_model(name, cx, cy, sx, sy, WALL_H, WALL, stripe=True)


def main():
    src = open('worlds/hendbot_empty.sdf').read()
    head = src.split('    <!-- reference boxes -->')[0]
    head = head.replace(
        '<!-- Simple world for hendbot v2: flat ground, sun, and a few boxes to see that the robot is moving. -->',
        f'<!-- Arena world for hendbot v2 (made by tools/make_arena_world.py): a {X1 - X0:.0f} x {Y1 - Y0:.0f} m walled\n'
        f'     room with half walls, pillars and boxes, so the lidar has something to map (SLAM). -->')
    head = head.replace('<world name="hendbot_world">', '<world name="hendbot_arena">')
    # studio camera: high corner view over the whole room
    head = head.replace('<pose>-1.5 -1.5 1.0 0 0.44 0.785</pose>', '<pose>-1.5 -5.5 5.0 0 0.75 0.9</pose>')

    parts = [
        '    <!-- outer walls -->\n',
        wall('wall_south', X0, Y0, X1, Y0),
        wall('wall_north', X0, Y1, X1, Y1),
        wall('wall_west', X0, Y0, X0, Y1),
        wall('wall_east', X1, Y0, X1, Y1),
        '    <!-- half walls: split the room into areas with doorways -->\n',
        wall('half_wall_1', 2.0, Y0, 2.0, -1.0),
        wall('half_wall_2', 5.0, 1.0, 5.0, Y1),
        wall('half_wall_3', 5.0, -2.0, 6.5, -2.0),
        '    <!-- pillars and boxes -->\n',
        pillar('pillar_1', 3.5, 2.0),
        pillar('pillar_2', 6.5, 0.5),
        pillar('pillar_3', 0.5, -2.5),
        box_model('box_1', 6.8, 2.8, 0.5, 0.5, 0.5, BOX),
        box_model('box_2', -1.0, 2.6, 0.6, 0.4, 0.4, BOX, yaw=0.5),
        box_model('box_3', 3.5, -3.0, 0.8, 0.4, 0.3, BOX, yaw=-0.3),
    ]
    open('worlds/hendbot_arena.sdf', 'w').write(head + ''.join(parts) + '  </world>\n</sdf>\n')
    print('wrote worlds/hendbot_arena.sdf')


if __name__ == '__main__':
    main()
