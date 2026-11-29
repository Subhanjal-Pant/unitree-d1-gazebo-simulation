"""Build a Gazebo world that shows the field the planner is working on.

Uses the same numbers as the Fields2Cover planner, so the picture in Gazebo
always lines up with the planned path:

  * brown ground   = headland (turning strip around the edge, no crops)
  * dark soil      = crop area (where the passes are)
  * low border     = field edge
  * green plants   = crop rows, placed BETWEEN the robot's passes, so the
                     robot drives in the gap between two plant rows

Everything is visual only by default (no collision), so the LiDAR and Nav2
do not treat plants as obstacles. Set crop_collision=True to make plants solid.
"""
import math


def _box_visual(name, x, y, z, sx, sy, sz, rgb):
    r, g, b = rgb
    return f"""
        <visual name="{name}">
          <pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>"""


def _plant(name, x, y, height, radius, collision):
    leaf, stem = (0.15, 0.55, 0.15), (0.25, 0.4, 0.15)
    xml = f"""
        <visual name="{name}_stem">
          <pose>{x:.3f} {y:.3f} {height * 0.35:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{radius * 0.3:.3f}</radius><length>{height * 0.7:.3f}</length></cylinder></geometry>
          <material><ambient>{stem[0]} {stem[1]} {stem[2]} 1</ambient><diffuse>{stem[0]} {stem[1]} {stem[2]} 1</diffuse></material>
        </visual>
        <visual name="{name}_leaves">
          <pose>{x:.3f} {y:.3f} {height * 0.75:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{radius:.3f}</radius></sphere></geometry>
          <material><ambient>{leaf[0]} {leaf[1]} {leaf[2]} 1</ambient><diffuse>{leaf[0]} {leaf[1]} {leaf[2]} 1</diffuse></material>
        </visual>"""
    if collision:
        xml += f"""
        <collision name="{name}_col">
          <pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder></geometry>
        </collision>"""
    return xml


def swath_positions(start, end, op_width):
    """Centre lines of the passes across [start, end].

    Fields2Cover's brute-force swath generator puts the first pass half a
    working width inside the edge and steps by the working width.
    """
    pos, c = [], start + op_width / 2.0
    while c <= end - op_width / 2.0 + 1e-6:
        pos.append(c)
        c += op_width
    return pos


def make_world(field_x0, field_y0, field_length, field_width, headland_width,
               op_width, swath_angle_deg=-1.0, plant_spacing=0.5,
               plant_height=0.5, plant_radius=0.12, crop_collision=False):
    x0, y0 = field_x0, field_y0
    x1, y1 = x0 + field_length, y0 + field_width
    ix0, iy0, ix1, iy1 = x0 + headland_width, y0 + headland_width, \
        x1 - headland_width, y1 - headland_width
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    icx, icy = (ix0 + ix1) / 2, (iy0 + iy1) / 2

    ground = ""
    # Headland: brown strip over the whole field; crop area drawn on top.
    ground += _box_visual("headland", cx, cy, 0.001, field_length, field_width,
                          0.002, (0.55, 0.42, 0.28))
    ground += _box_visual("crop_area", icx, icy, 0.002, ix1 - ix0, iy1 - iy0,
                          0.002, (0.30, 0.22, 0.14))
    # Low border along the field edge (10 cm high, 8 cm wide).
    t, h, bc = 0.08, 0.10, (0.85, 0.85, 0.85)
    ground += _box_visual("edge_s", cx, y0, h / 2, field_length + t, t, h, bc)
    ground += _box_visual("edge_n", cx, y1, h / 2, field_length + t, t, h, bc)
    ground += _box_visual("edge_w", x0, cy, h / 2, t, field_width, h, bc)
    ground += _box_visual("edge_e", x1, cy, h / 2, t, field_width, h, bc)

    # Which way do the passes run? Fields2Cover's automatic choice (fewest
    # passes) runs them along the longer side for a rectangle.
    if swath_angle_deg < 0:
        along_x = field_length >= field_width
    else:
        a = swath_angle_deg % 180.0
        if min(abs(a - 0), abs(a - 180)) < 1e-3:
            along_x = True
        elif abs(a - 90) < 1e-3:
            along_x = False
        else:
            along_x = None   # diagonal passes: crop rows not drawn

    plants, n_plants = "", 0
    if along_x is not None:
        if along_x:
            passes = swath_positions(iy0, iy1, op_width)
            run_start, run_end = ix0, ix1
        else:
            passes = swath_positions(ix0, ix1, op_width)
            run_start, run_end = iy0, iy1
        # Plant rows halfway between passes, plus one outside each outer pass.
        rows = [p - op_width / 2 for p in passes] + \
               ([passes[-1] + op_width / 2] if passes else [])
        n_along = max(1, int(math.floor((run_end - run_start) / plant_spacing)))
        for r, row in enumerate(rows):
            for k in range(n_along + 1):
                s = run_start + k * plant_spacing
                x, y = (s, row) if along_x else (row, s)
                plants += _plant(f"p{r}_{k}", x, y, plant_height, plant_radius,
                                 crop_collision)
                n_plants += 1

    world = f"""<?xml version="1.0" ?>
<!-- Generated by field_world.py from the same settings as the planner. -->
<sdf version="1.6">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>

    <model name="field">
      <static>true</static>
      <link name="ground_link">{ground}
      </link>
    </model>

    <model name="crops">
      <static>true</static>
      <link name="plants_link">{plants}
      </link>
    </model>

    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
  </world>
</sdf>
"""
    return world, n_plants


if __name__ == "__main__":
    # Quick check: python3 field_world.py > /tmp/field.world
    w, n = make_world(1.0, -5.0, 20.0, 10.0, 2.0, 1.0)
    print(w)
