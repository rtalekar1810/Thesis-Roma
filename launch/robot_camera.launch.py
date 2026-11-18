"""Everything camera-related that runs ON the real robot (inside the slam_roma_camera container):

  1. the RealSense D435 driver (launch/realsense_d435.launch.py, 640x480 @ 15 Hz, topics /camera/...)
  2. base_link -> camera_link from the measured mounting position (the ROSbot XL's robot model has no camera)
  3. scripts/depth_obstacles.py: depth image -> /camera/obstacles, /camera/clearing, /camera/points

Only the small point clouds leave the robot; the raw depth images (about 9 MB/s) stay on the Jetson.

  ros2 launch /slam-roma/launch/robot_camera.launch.py x:=0.17 z:=0.10 pitch:=0.21
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=d)
            for n, d in [("x", "0.17"), ("y", "0.0"), ("z", "0.10"), ("pitch", "0.21"),
                         ("min_height", "0.05")]]   # real depth noise: floor below 5 cm is floor
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(HERE, "realsense_d435.launch.py")),
        launch_arguments={"urdf_has_camera": "false",
                          "x": LaunchConfiguration("x"), "y": LaunchConfiguration("y"),
                          "z": LaunchConfiguration("z"), "pitch": LaunchConfiguration("pitch")}.items(),
    )
    depth = ExecuteProcess(
        cmd=["python3", "-W", "ignore", os.path.join(REPO, "scripts", "depth_obstacles.py"),
             "--ros-args", "-p", "use_sim_time:=false", "-p", ["min_height:=", LaunchConfiguration("min_height")]],
        output="screen",
    )
    return LaunchDescription(args + [camera, depth])
