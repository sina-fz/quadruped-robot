"""The workshop around the robot. Looks only, apart from the floor, which is the same flat floor the tests use."""
import random


def _box(size, pos, mat, rot=0):
    return (f'<geom type="box" size="{size[0] / 2:.4g} {size[1] / 2:.4g} {size[2] / 2:.4g}" pos="{pos[0]:.4g} {pos[1]:.4g} {pos[2]:.4g}" '
            f'euler="0 0 {rot:.4g}" material="{mat}" contype="0" conaffinity="0" group="1"/>')


def _pallet(x, y, rot, rows, cols, layers, rng):
    """A wooden pallet with taped cardboard boxes on it."""
    import math
    c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
    at = lambda u, v, z: (x + u * c - v * s, y + u * s + v * c, z)
    w, d, h = .40, .32, .28
    W, D = rows * w, cols * d
    g = [_box((W, .10, .022), at(0, v, .129), "wood", rot) for v in [-D / 2 + .05 + i * (D - .1) / 4 for i in range(5)]]
    g += [_box((.09, D, .10), at(u, 0, .065), "wood", rot) for u in (-W / 2 + .05, 0, W / 2 - .05)]
    for k in range(layers):
        for i in range(rows):
            for j in range(cols):
                if k == layers - 1 and rng.random() < .3:
                    continue
                u, v, z = (i - (rows - 1) / 2) * w, (j - (cols - 1) / 2) * d, .14 + h * (k + .5)
                g.append(_box((w - .012, d - .012, h - .008), at(u, v, z), rng.choice(("card", "card", "card2")), rot))
                g.append(_box((w - .010, .045, h - .006), at(u, v, z), "tape", rot))
    return g


def workshop():
    """Returns (visual settings, assets, world) as MJCF text."""
    rng = random.Random(4)
    assets = '''
    <texture name="concrete" type="2d" builtin="flat" mark="random" random="0.12" rgb1=".60 .605 .61" rgb2=".60 .605 .61" markrgb=".565 .57 .575" width="1024" height="1024"/>
    <material name="concrete" texture="concrete" texrepeat="10 10" specular=".25" shininess=".3" roughness=".72" metallic="0" reflectance="0"/>
    <material name="wall" rgba=".80 .82 .84 1" roughness=".95" metallic="0" specular="0"/>
    <material name="skirt" rgba=".30 .33 .37 1" roughness=".9" metallic="0" specular="0"/>
    <material name="line" rgba=".93 .70 .12 1" roughness=".7" metallic="0" specular=".1"/>
    <material name="wood" rgba=".62 .47 .30 1" roughness=".9" metallic="0" specular="0"/>
    <material name="card" rgba=".66 .49 .33 1" roughness=".95" metallic="0" specular="0"/>
    <material name="card2" rgba=".73 .57 .40 1" roughness=".95" metallic="0" specular="0"/>
    <material name="tape" rgba=".82 .72 .55 1" roughness=".5" metallic="0" specular=".2"/>
    <material name="rack" rgba=".13 .30 .55 1" roughness=".6" metallic=".1" specular=".3"/>
    <material name="beam" rgba=".88 .45 .12 1" roughness=".6" metallic=".1" specular=".3"/>'''
    g = ['<light name="sun" mode="trackcom" directional="true" pos="2 -.4 5" dir="-.55 .12 -1" diffuse="1.5 1.47 1.41" specular=".5 .5 .5" castshadow="true"/>',
         '<light name="fill" directional="true" pos="0 -4 3" dir=".35 .9 -.35" diffuse=".28 .29 .30" specular="0 0 0" castshadow="false"/>',
         '<geom name="floor" type="plane" size="30 30 .1" material="concrete" contype="1" conaffinity="1"/>']
    # Walls: behind the robot as the default camera sees it, and at both ends of the drive.
    g += [_box((30, .1, 5), (6, 5.2, 2.5), "wall"), _box((30, .12, .35), (6, 5.19, .175), "skirt"),
          _box((.1, 16, 5), (16, -2, 2.5), "wall"), _box((.1, 16, 5), (-6.5, -2, 2.5), "wall")]
    for y in (-1.6, 1.6):
        g.append(_box((24, .07, .002), (5, y, .001), "line"))
    # Racking along the back wall
    for i in range(6):
        x = -3.5 + i * 2.6
        for yy in (4.75, 3.95):
            g.append(_box((.09, .09, 3.6), (x, yy, 1.8), "rack"))
        if i < 5:
            for z in (1.25, 2.45):
                for yy in (4.75, 3.95):
                    g.append(_box((2.6, .06, .11), (x + 1.3, yy, z), "beam"))
                g.append(_box((2.5, .80, .03), (x + 1.3, 4.35, z + .06), "wood"))
                for k in range(5):
                    if rng.random() < .75:
                        h = rng.uniform(.25, .55)
                        g.append(_box((.42, .5, h), (x + .42 + k * .45, 4.35 + rng.uniform(-.06, .06), z + .075 + h / 2), rng.choice(("card", "card2")), rng.uniform(-6, 6)))
    for x, y, r, n in ((-2.6, 3.0, 4, 3), (.4, 3.1, -3, 2), (3.4, 2.9, 6, 3), (6.4, 3.1, -5, 4), (9.4, 2.9, 3, 2), (12.6, .5, 88, 3), (12.4, -2.4, 95, 2)):
        g += _pallet(x, y, r, 3, 2, n, rng)
    # "extent" tells MuJoCo how big the interesting part is. Leave it out and the shadows get smeared over the whole room.
    visual = '''<statistic extent="3" center="0 0 .4"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight ambient=".4 .4 .4" diffuse=".3 .3 .3" specular="0 0 0"/><quality shadowsize="4096"/></visual>'''
    return visual, assets, "\n    ".join(g)
