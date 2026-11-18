"""Building blocks for the simulated rooms (used by make_office_world.py and make_lab_world.py).

Every function appends a static Gazebo model to `parts`; write_world() writes the SDF file.
"""
import math
import os

WALL_T, WALL_H = 0.15, 2.2
parts = []  # SDF snippets for <model> elements
_n = 0


def _name(prefix):
    global _n
    _n += 1
    return f"{prefix}_{_n}"


def color(r, g, b):
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def geom_box(sx, sy, sz):
    return f"<box><size>{sx} {sy} {sz}</size></box>"


def geom_cyl(r, h):
    return f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"


def model(prefix, x, y, yaw, links):
    """links: list of (geometry_xml, (px,py,pz), material_xml)"""
    name = _name(prefix)
    body = ""
    for i, (g, (px, py, pz), mat) in enumerate(links):
        body += (f"<collision name='c{i}'><pose>{px} {py} {pz} 0 0 0</pose><geometry>{g}</geometry></collision>"
                 f"<visual name='v{i}'><pose>{px} {py} {pz} 0 0 0</pose><geometry>{g}</geometry>{mat}</visual>")
    parts.append(f"<model name='{name}'><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose>"
                 f"<link name='link'>{body}</link></model>")


# ---------------- building blocks ----------------
WALL_C = color(0.92, 0.9, 0.85)


def wall(x1, y1, x2, y2):
    length = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    model("wall", (x1 + x2) / 2, (y1 + y2) / 2, yaw,
          [(geom_box(length + WALL_T, WALL_T, WALL_H), (0, 0, WALL_H / 2), WALL_C)])


def desk(x, y, yaw=0.0, w=1.4, d=0.7):
    """Office desk: top + two solid side panels (what a 2D lidar actually sees)."""
    wood, metal = color(0.75, 0.6, 0.42), color(0.3, 0.3, 0.32)
    model("desk", x, y, yaw, [
        (geom_box(w, d, 0.03), (0, 0, 0.735), wood),
        (geom_box(0.03, d - 0.04, 0.72), (-w / 2 + 0.03, 0, 0.36), metal),
        (geom_box(0.03, d - 0.04, 0.72), (w / 2 - 0.03, 0, 0.36), metal),
        (geom_box(w - 0.1, 0.02, 0.35), (0, d / 2 - 0.05, 0.5), metal),  # modesty panel
    ])


def office_chair(x, y, yaw=0.0):
    """Swivel chair: low star base (disk), thin column, seat, backrest."""
    dark, black = color(0.15, 0.15, 0.18), color(0.05, 0.05, 0.05)
    model("chair", x, y, yaw, [
        (geom_cyl(0.30, 0.06), (0, 0, 0.05), black),
        (geom_cyl(0.035, 0.40), (0, 0, 0.28), black),
        (geom_box(0.48, 0.48, 0.07), (0, 0, 0.5), dark),
        (geom_box(0.05, 0.44, 0.5), (-0.22, 0, 0.82), dark),
    ])


def conference_table(x, y, w=3.0, d=1.2):
    wood, metal = color(0.45, 0.3, 0.2), color(0.3, 0.3, 0.32)
    legs = [(geom_cyl(0.04, 0.72), (sx * (w / 2 - 0.15), sy * (d / 2 - 0.15), 0.36), metal)
            for sx in (-1, 1) for sy in (-1, 1)]
    model("conference_table", x, y, 0, [(geom_box(w, d, 0.04), (0, 0, 0.74), wood)] + legs)


def box(prefix, x, y, sx, sy, sz, rgb, yaw=0.0):
    model(prefix, x, y, yaw, [(geom_box(sx, sy, sz), (0, 0, sz / 2), color(*rgb))])


def plant(x, y):
    model("plant", x, y, 0, [(geom_cyl(0.2, 0.45), (0, 0, 0.225), color(0.55, 0.35, 0.25)),
                             (geom_cyl(0.3, 0.7), (0, 0, 0.8), color(0.15, 0.5, 0.2))])




def write_world(world_name, filename, floor_center, floor_size):
    """Write worlds/<filename> with every model created so far."""
    cx, cy = floor_center
    sx, sy = floor_size
    world = f"""<?xml version="1.0"?>
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-contact-system" name="gz::sim::systems::Contact" />
    <plugin filename="ignition-gazebo-imu-system" name="gz::sim::systems::Imu" />
    <plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />
    <plugin filename="ignition-gazebo-sensors-system" name="gz::sim::systems::Sensors" />
    <plugin filename="ignition-gazebo-user-commands-system" name="gz::sim::systems::UserCommands" />
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background></scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <pose>{cx} {cy} 0 0 0 0</pose>
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry>
          {color(0.55, 0.57, 0.6)}</visual>
      </link>
    </model>
    {chr(10).join('    ' + p for p in parts)}
  </world>
</sdf>
"""
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "worlds", filename)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        f.write(world)
    print(f"wrote {os.path.abspath(out)} ({len(parts)} models)")
