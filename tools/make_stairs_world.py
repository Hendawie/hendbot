#!/usr/bin/env python3
"""Make worlds/hendbot_stairs.sdf from worlds/hendbot_empty.sdf + a staircase.

Run from the package folder:  python3 tools/make_stairs_world.py
Change the stair numbers below, run again, then colcon build.
"""
RISE, RUN, WIDTH = 0.15, 0.30, 1.2   # step height, step depth, stair width (m)
X0 = 1.5                             # first step edge; robot starts at x = 0 facing +x
PLAT = 1.2                           # platform depth (m)
N = 4                                # rises up (and the same down)

GRAYS = ['0.55 0.56 0.60', '0.48 0.49 0.53']
STRIPE = '1.0 0.12 0.55'             # neon magenta edge on every step (visual only)
NOSE_R = 0.02                        # rounded step edge (nosing) radius, like real stairs.
# Why: a sharp box corner gives the physics engine a bad contact normal (sideways), so the
# track belt pushed the robot up/down instead of along the belly and the robot got stuck
# balancing on the first step edge.


def nosing(name, x, height):
    """Rounded edge: a cylinder along y whose top is flush with the step top."""
    return f"""        <collision name="{name}_nose">
          <pose>{x:.3f} 0 {height - NOSE_R:.3f} 1.5708 0 0</pose>
          <geometry><cylinder><radius>{NOSE_R}</radius><length>{WIDTH}</length></cylinder></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
"""


def block(name, x, length, height, color, edge_x=None, nose_x=None):
    z = height / 2
    s = f"""        <collision name="{name}_c">
          <pose>{x:.3f} 0 {z:.3f} 0 0 0</pose>
          <geometry><box><size>{length:.3f} {WIDTH} {height:.3f}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="{name}_v">
          <pose>{x:.3f} 0 {z:.3f} 0 0 0</pose>
          <geometry><box><size>{length:.3f} {WIDTH} {height:.3f}</size></box></geometry>
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>
        </visual>
"""
    if nose_x is not None:
        s += nosing(name, nose_x, height)
    if edge_x is not None:
        s += f"""        <visual name="{name}_edge">
          <pose>{edge_x:.3f} 0 {height + 0.001:.3f} 0 0 0</pose>
          <geometry><box><size>0.03 {WIDTH} 0.002</size></box></geometry>
          <material><ambient>{STRIPE} 1</ambient><diffuse>{STRIPE} 1</diffuse><emissive>{STRIPE} 1</emissive></material>
        </visual>
"""
    return s


def main():
    src = open('worlds/hendbot_empty.sdf').read()
    head = src.split('    <!-- reference boxes -->')[0]
    head = head.replace(
        '<!-- Simple world for hendbot v2: flat ground, sun, and a few boxes to see that the robot is moving. -->',
        f'<!-- Stairs world for hendbot v2 (made by tools/make_stairs_world.py): a practice step, then a staircase\n'
        f'     up to a platform and down the other side. {N} rises of {RISE*100:.0f} cm, {RUN*100:.0f} cm deep. -->')
    head = head.replace('<world name="hendbot_world">', '<world name="hendbot_stairs">')
    head = head.replace('<pose>-1.5 -1.5 1.0 0 0.44 0.785</pose>', '<pose>1.5 -3.0 1.4 0 0.33 1.19</pose>')

    parts = []
    for i in range(N - 1):  # going up: solid blocks from the ground, no gaps underneath
        x = X0 + i * RUN
        parts.append(block(f'up_{i+1}', x + RUN / 2, RUN, (i + 1) * RISE, GRAYS[i % 2], edge_x=x + 0.015, nose_x=x))
    px = X0 + (N - 1) * RUN
    parts.append(block('platform', px + PLAT / 2, PLAT, N * RISE, '0.40 0.41 0.45', edge_x=px + 0.015, nose_x=px))
    parts.append(nosing('platform_back', px + PLAT, N * RISE))
    for i in range(N - 1):  # going down on the other side
        x = px + PLAT + i * RUN
        parts.append(block(f'down_{i+1}', x + RUN / 2, RUN, (N - 1 - i) * RISE, GRAYS[i % 2], edge_x=x + RUN - 0.015,
                           nose_x=x + RUN))

    stairs = f"""    <!-- Staircase: {N} rises of {RISE*100:.0f} cm, {RUN*100:.0f} cm deep, {WIDTH} m wide, platform {N*RISE:.2f} m high -->
    <model name="stairs">
      <static>true</static>
      <link name="link">
{''.join(parts)}      </link>
    </model>

    <!-- Practice step: one 10 cm step to the left of the start, to learn the flipper timing first -->
    <model name="practice_step">
      <static>true</static>
      <pose>1.2 2.0 0 0 0 0</pose>
      <link name="link">
{block('step', 0.4, 0.8, 0.10, GRAYS[1], edge_x=0.015, nose_x=0.0)}      </link>
    </model>
  </world>
</sdf>
"""
    open('worlds/hendbot_stairs.sdf', 'w').write(head + stairs)
    print('wrote worlds/hendbot_stairs.sdf')


if __name__ == '__main__':
    main()
