#!/usr/bin/env python3
"""Side-mounted RGB-D camera for the Scout Mini (Gazebo Classic).

One place for the camera's position, used by:
  * this script, to add the camera to the robot model file (run once), and
  * sim.launch.py, to publish the matching TF so RViz can place the images.

Run once:
  python3 side_camera.py <path to scout_mini.sdf>
A backup is written as scout_mini.sdf.before_camera. Running it again does
nothing (it checks whether the camera is already there).

Topics (Gazebo depth camera plugin, robot namespace scout_mini):
  /scout_mini/side_camera/image_raw          colour image
  /scout_mini/side_camera/depth/image_raw    depth image
  /scout_mini/side_camera/points             3D point cloud
"""
import math
import shutil
import sys

# Camera position relative to the robot centre (base_link), metres / radians.
# On top of the robot, on its right side, looking sideways (right) at the
# plant row and tilted a little down.
CAM_X, CAM_Y, CAM_Z = 0.0, -0.18, 0.15
CAM_ROLL, CAM_PITCH, CAM_YAW = 0.0, 0.25, -math.pi / 2

# Roughly like an Intel RealSense D435i (69 deg horizontal view).
WIDTH, HEIGHT, FOV, RATE = 640, 480, 1.2043, 10
NEAR, FAR = 0.1, 6.0

MARKER = "<!-- side RGB-D camera (added by side_camera.py) -->"


def sdf_snippet():
    return f"""
    {MARKER}
    <link name="side_camera_link">
      <pose>{CAM_X} {CAM_Y} {CAM_Z} {CAM_ROLL} {CAM_PITCH} {CAM_YAW:.6f}</pose>
      <inertial>
        <mass>0.1</mass>
        <inertia><ixx>1e-4</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-4</iyy><iyz>0</iyz><izz>1e-4</izz></inertia>
      </inertial>
      <visual name="side_camera_visual">
        <geometry><box><size>0.03 0.09 0.03</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="side_camera" type="depth">
        <always_on>true</always_on>
        <update_rate>{RATE}</update_rate>
        <visualize>false</visualize>
        <camera name="side_camera">
          <horizontal_fov>{FOV}</horizontal_fov>
          <image><width>{WIDTH}</width><height>{HEIGHT}</height><format>R8G8B8</format></image>
          <clip><near>{NEAR}</near><far>{FAR}</far></clip>
        </camera>
        <plugin name="side_camera_plugin" filename="libgazebo_ros_camera.so">
          <ros><namespace>/robot_namespace</namespace></ros>
          <camera_name>side_camera</camera_name>
          <frame_name>side_camera_optical_frame</frame_name>
          <hack_baseline>0.0</hack_baseline>
          <min_depth>{NEAR}</min_depth>
          <max_depth>{FAR}</max_depth>
        </plugin>
      </sensor>
    </link>
    <joint name="side_camera_joint" type="fixed">
      <parent>base_link</parent>
      <child>side_camera_link</child>
    </joint>
"""


def patch(sdf_path):
    text = open(sdf_path).read()
    if MARKER in text:
        print("Camera already in the model, nothing to do.")
        return
    if "</model>" not in text:
        sys.exit("No </model> tag found; is this the Scout Mini SDF?")
    shutil.copy(sdf_path, sdf_path + ".before_camera")
    text = text.replace("</model>", sdf_snippet() + "  </model>", 1)
    open(sdf_path, "w").write(text)
    print(f"Added side camera to {sdf_path} (backup: {sdf_path}.before_camera)")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    patch(sys.argv[1])
