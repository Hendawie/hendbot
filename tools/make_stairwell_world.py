#!/usr/bin/env python3
"""Make worlds/hendbot_stairwell.sdf = hendbot_stairs.sdf + walls, pillars and boxes around it.

3D SLAM (RTAB-Map) lines up what the depth camera sees. The plain stairs world has only a floor
and the stairs -> almost nothing to line up, RTAB-Map can't correct anything.
Real stairs are inside a building, so: a 2 m high room around the stairs + a few objects.

Run from the package folder (after make_stairs_world.py):  python3 tools/make_stairwell_world.py
"""
from make_arena_world import BOX, PILLAR, WALL, box_model, pillar

H = 2.0                       # wall height: the camera is ~0.9 m high when on the platform
T = 0.10
X0, X1 = -1.5, 7.5            # stairs: up x 1.5..2.7, platform ..3.9, down ..5.1 (width 1.2)
Y0, Y1 = -2.5, 3.0            # practice step sits at y 1.4..2.6


def wall(name, xa, ya, xb, yb):
    cx, cy = (xa + xb) / 2, (ya + yb) / 2
    return box_model(name, cx, cy, abs(xb - xa) + T, abs(yb - ya) + T, H, WALL, stripe=True)


def main():
    src = open('worlds/hendbot_stairs.sdf').read()
    head, tail = src.rsplit('  </world>', 1)
    head = head.replace('<world name="hendbot_stairs">', '<world name="hendbot_stairwell">')
    parts = [
        '    <!-- stairwell walls (tools/make_stairwell_world.py) -->\n',
        wall('wall_south', X0, Y0, X1, Y0),
        wall('wall_north', X0, Y1, X1, Y1),
        wall('wall_west', X0, Y0, X0, Y1),
        wall('wall_east', X1, Y0, X1, Y1),
        '    <!-- things to look at -->\n',
        pillar('pillar_1', 6.5, -1.3, h=H),
        pillar('pillar_2', 0.3, -1.6, h=H),
        box_model('box_1', 6.6, 1.6, 0.6, 0.6, 0.6, BOX),
        box_model('box_2', 3.3, -1.7, 0.8, 0.5, 0.4, BOX, yaw=0.4),
        box_model('box_3', 3.3, 2.0, 0.5, 0.5, 1.0, BOX, yaw=-0.3),
    ]
    open('worlds/hendbot_stairwell.sdf', 'w').write(head + ''.join(parts) + '  </world>' + tail)
    print('wrote worlds/hendbot_stairwell.sdf')


if __name__ == '__main__':
    main()
