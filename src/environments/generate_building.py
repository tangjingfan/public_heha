#!/usr/bin/env python3
"""Generate the three-storey building: a Gazebo model, a world and the matching point cloud.

Everything is made of boxes. All lengths are in metres, floor n (1 to 3) is at z = 3 * (n - 1).

The stairwell is in the corner x > 16.6, y > 4.6. Between two floors, a first flight goes up
in +x to a landing, and a second flight comes back in -x. There is no roof.
"""

import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
OUTPUT = HERE / "meshes" / "building"
SPACING = 0.05  # between the points of the cloud

X0, X1, Y0, Y1 = -2.0, 22.0, -8.0, 8.0  # inside of the outer walls
STOREY = 3.0
SLAB = 0.2
WALL = 0.2
DOOR_WIDTH, DOOR_HEIGHT = 1.6, 2.2

# Stairs: two flights of 12 risers per storey, gentle enough for the planner of the dog
RISER, TREAD, STEPS = 0.125, 0.35, 12
STAIR_X, STAIR_Y = 16.6, 4.6  # start of the stairwell
FLIGHT = 1.6                  # width of a flight
LANDING_X = STAIR_X + (STEPS - 1) * TREAD

COLOURS = {
    "slab": (0.62, 0.62, 0.60), "outer": (0.55, 0.70, 0.85), "stairs": (0.90, 0.60, 0.20),
    "wall1": (0.85, 0.85, 0.80), "wall2": (0.75, 0.87, 0.75), "wall3": (0.90, 0.78, 0.75),
    "furniture": (0.50, 0.35, 0.22),
}

boxes = []  # (colour, lower corner, upper corner)


def box(colour, x0, x1, y0, y1, z0, z1):
    boxes.append((colour, np.array([x0, y0, z0]), np.array([x1, y1, z1])))


def wall(floor, axis, position, start, end, doors=()):
    """Inner wall along x or y, centred on position, with doors at the given centres."""
    z0 = STOREY * (floor - 1)
    z1 = z0 + STOREY - SLAB

    def part(a, b, low, high):
        sides = (position - WALL / 2, position + WALL / 2)
        box(f"wall{floor}", *((a, b) + sides if axis == "x" else sides + (a, b)), low, high)

    for door in sorted(doors):
        part(start, door - DOOR_WIDTH / 2, z0, z1)
        part(door - DOOR_WIDTH / 2, door + DOOR_WIDTH / 2, z0 + DOOR_HEIGHT, z1)
        start = door + DOOR_WIDTH / 2
    part(start, end, z0, z1)


def furniture(floor, x, y, length, width, height):
    """Box centred on (x, y), standing on the floor."""
    z = STOREY * (floor - 1)
    box("furniture", x - length / 2, x + length / 2, y - width / 2, y + width / 2, z, z + height)


def shell():
    box("slab", X0, X1, Y0, Y1, -SLAB, 0.0)
    for z in (STOREY, 2 * STOREY):  # leave the stairwell open
        box("slab", X0, STAIR_X, Y0, Y1, z - SLAB, z)
        box("slab", STAIR_X, X1, Y0, STAIR_Y, z - SLAB, z)
    top = 3 * STOREY - SLAB
    box("outer", X0 - WALL, X0, Y0 - WALL, Y1 + WALL, -SLAB, top)
    box("outer", X1, X1 + WALL, Y0 - WALL, Y1 + WALL, -SLAB, top)
    box("outer", X0, X1, Y0 - WALL, Y0, -SLAB, top)
    box("outer", X0, X1, Y1, Y1 + WALL, -SLAB, top)


def stairs():
    first = (STAIR_Y, STAIR_Y + FLIGHT)
    second = (Y1 - FLIGHT, Y1)
    for storey in range(2):
        z = storey * STOREY

        def step(x0, x1, y, top):
            box("stairs", x0, x1, *y, 0.0 if storey == 0 else top - 0.3, top)

        for i in range(1, STEPS):
            near, far = STAIR_X + (i - 1) * TREAD, STAIR_X + i * TREAD
            step(near, far, first, z + i * RISER)
            step(STAIR_X + LANDING_X - far, STAIR_X + LANDING_X - near, second,
                 z + (STEPS + i) * RISER)
        step(LANDING_X, X1, (STAIR_Y, Y1), z + STEPS * RISER)
    # Between the two flights, and a railing on the third floor
    railing = 2 * STOREY + 1.0
    box("stairs", STAIR_X, LANDING_X, first[1], second[0], 0.0, railing)
    box("stairs", STAIR_X, STAIR_X + 0.1, *first, 2 * STOREY, railing)
    # Between the stairwell and the rooms
    for floor in (1, 2, 3):
        wall(floor, "x", STAIR_Y - WALL / 2, STAIR_X, X1)


def rooms():
    # Floor 1: an open hall for the car, with three large rooms
    wall(1, "x", -3.0, X0, X1, doors=(2.0, 11.0, 19.0))
    wall(1, "y", 6.5, Y0, -3.1)
    wall(1, "y", 15.0, Y0, -3.1)
    for x in (4.0, 9.0, 14.0):
        furniture(1, x, 3.0, 0.4, 0.4, STOREY - SLAB)  # columns
    furniture(1, 6.5, 6.8, 3.0, 1.0, 1.2)
    furniture(1, 0.0, 6.5, 1.2, 1.2, 1.0)
    furniture(1, 2.0, -7.2, 2.5, 0.8, 1.5)
    furniture(1, 9.0, -6.5, 1.5, 1.5, 1.0)
    furniture(1, 20.5, -6.5, 1.2, 2.0, 1.2)

    # Floor 2: a corridor with rooms on both sides
    wall(2, "x", 1.5, X0, 14.0, doors=(2.0, 10.0))
    wall(2, "x", -1.5, X0, X1, doors=(1.0, 7.0, 13.0, 19.0))
    wall(2, "y", 6.0, 1.6, Y1, doors=(6.0,))
    wall(2, "y", 14.0, 1.4, Y1)
    for x in (4.0, 10.0, 16.0):
        wall(2, "y", x, Y0, -1.6)
    furniture(2, 2.0, 5.0, 2.0, 1.0, 0.8)
    furniture(2, 10.0, 5.5, 3.0, 1.2, 0.8)
    furniture(2, 12.8, 7.4, 1.6, 0.6, 2.0)
    furniture(2, 1.0, -6.0, 1.6, 0.8, 0.8)
    furniture(2, 7.0, -5.0, 0.5, 3.0, 2.0)
    furniture(2, 13.0, -6.0, 2.0, 1.0, 0.8)
    furniture(2, 19.0, -5.5, 0.6, 2.5, 2.0)

    # Floor 3: a few large rooms
    wall(3, "y", 6.0, Y0, Y1, doors=(-4.0, 4.0))
    wall(3, "x", 0.0, X0, 5.9, doors=(2.0,))
    wall(3, "x", -2.0, 6.1, X1, doors=(10.0, 18.0))
    wall(3, "y", 14.0, Y0, -2.1, doors=(-5.0,))
    furniture(3, 0.0, 5.0, 2.0, 1.0, 0.8)
    furniture(3, 1.0, -5.5, 1.0, 2.5, 1.2)
    furniture(3, 11.0, 4.0, 3.0, 1.2, 0.8)
    furniture(3, 9.0, -6.0, 1.0, 1.0, 1.0)
    furniture(3, 19.0, -6.0, 2.0, 1.0, 0.8)


def surface_points():
    """Points on the visible faces of the boxes."""
    points = []
    for _, low, high in boxes:
        for axis in range(3):
            others = [i for i in range(3) if i != axis]
            grids = []
            for i in others:
                count = max(1, round((high[i] - low[i]) / SPACING))
                grids.append(low[i] + (np.arange(count) + 0.5) * (high[i] - low[i]) / count)
            u, v = (g.ravel() for g in np.meshgrid(*grids, indexing="ij"))
            for side, direction in ((low, -1.0), (high, 1.0)):
                face = np.empty((len(u), 3))
                face[:, axis], face[:, others[0]], face[:, others[1]] = side[axis], u, v
                # A point is hidden when another box is right in front of it
                front = face.copy()
                front[:, axis] += 1e-3 * direction
                hidden = np.zeros(len(face), bool)
                for _, a, b in boxes:
                    if (a < front.max(0)).all() and (b > front.min(0)).all():
                        hidden |= ((front > a) & (front < b)).all(1)
                points.append(face[~hidden])
    return np.concatenate(points).astype("<f4")


def model():
    parts = []
    for i, (colour, low, high) in enumerate(boxes):
        centre = " ".join(f"{v:.4f}" for v in (low + high) / 2)
        size = " ".join(f"{v:.4f}" for v in high - low)
        shape = (f"<pose>{centre} 0 0 0</pose>"
                 f"<geometry><box><size>{size}</size></box></geometry>")
        rgb = " ".join(map(str, COLOURS[colour]))
        # See-through outer walls, to look inside; the lidar uses the collision boxes
        glass = "<transparency>0.7</transparency>" if colour == "outer" else ""
        parts.append(
            f'      <collision name="c{i}">{shape}</collision>\n'
            f'      <visual name="v{i}">{shape}{glass}<material><ambient>{rgb} 1</ambient>'
            f'<diffuse>{rgb} 1</diffuse></material></visual>\n')
    return ('<?xml version="1.0"?>\n<sdf version="1.6">\n  <model name="building">\n'
            '    <static>true</static>\n    <link name="link">\n' + "".join(parts)
            + "    </link>\n  </model>\n</sdf>\n")


CONFIG = """<?xml version="1.0"?>
<model>
  <name>building</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Three-storey building with stairs</description>
</model>
"""

# Same plugin and physics as the worlds of the ground stack: no gravity
WORLD = """<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://building</uri></include>
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><shadows>false</shadows></scene>
    <gui>
      <camera name="user_camera"><pose>-8 -22 20 0 0.65 0.95</pose></camera>
    </gui>
    <gravity>0 0 0</gravity>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
  </world>
</sdf>
"""


def main():
    shell()
    stairs()
    rooms()
    points = surface_points()

    (OUTPUT / "preview").mkdir(parents=True, exist_ok=True)
    (OUTPUT / "model.sdf").write_text(model())
    (OUTPUT / "model.config").write_text(CONFIG)
    (OUTPUT / "building.world").write_text(WORLD)
    ply = (f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
           "property float x\nproperty float y\nproperty float z\nend_header\n")
    pcd = ("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
           f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\n"
           "DATA binary\n")
    for suffix, header in (("ply", ply), ("pcd", pcd)):  # ply: car, pcd: dog and drone
        path = OUTPUT / "preview" / f"pointcloud.{suffix}"
        path.write_bytes(header.encode() + points.tobytes())


if __name__ == "__main__":
    main()
