#!/usr/bin/env python3
"""Replace the Scout Mini's heavy mesh collisions with simple shapes.

Usage: python3 simplify_scout_collisions.py path/to/scout_mini.sdf
Visual meshes are left untouched; only <collision> geometry changes.
A backup is written next to the file as scout_mini.sdf.bak.
"""
import re
import shutil
import sys

path = sys.argv[1]
text = open(path).read()
shutil.copy(path, path + ".bak")

# Body: 0.56 x 0.39 x 0.18 m box measured from the mesh bounds.
BODY = """<collision name='base_link_collision'>
        <pose>0.018 0 -0.022 0 0 0</pose>
        <geometry>
          <box><size>0.56 0.39 0.18</size></box>
        </geometry>
      </collision>"""

body_re = re.compile(r"<collision name='base_link_collision'>.*?</collision>", re.S)
text, n_body = body_re.subn(BODY, text)

# Wheels: 0.08 m radius, 0.13 m wide cylinder along the joint (z) axis.
# Keeps each wheel's existing <surface> (friction) block.
wheel_re = re.compile(
    r"(<collision name='\w+_wheel_link_collision'>)\s*<geometry>.*?</geometry>", re.S)
WHEEL_GEOM = r"""\1
        <pose>0 0 0.019 0 0 0</pose>
        <geometry>
          <cylinder><radius>0.08</radius><length>0.13</length></cylinder>
        </geometry>"""
text, n_wheel = wheel_re.subn(WHEEL_GEOM, text)

if n_body != 1 or n_wheel != 4:
    shutil.copy(path + ".bak", path)
    sys.exit(f"Unexpected file layout (body={n_body}, wheels={n_wheel}); no changes made.")

open(path, "w").write(text)
print("Done: body -> box, 4 wheels -> cylinders. Backup:", path + ".bak")
