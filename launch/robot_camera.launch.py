"""Everything camera-related that runs ON the real robot (inside the slam_roma_camera container):

  1. the camera driver, 15 Hz, topics /camera/...:
       camera:=oakd       Luxonis OAK-D     (launch/oakd.launch.py, 640x400 depth)
       camera:=realsense  RealSense D435    (launch/realsense_d435.launch.py, 640x480 depth)
  2. base_link -> camera from the measured mounting position (the ROSbot XL's robot model has no camera)
  3. scripts/depth_obstacles.py: depth image -> /camera/obstacles, /camera/clearing, /camera/points

Only the small point clouds leave the robot; the raw depth images (about 8-9 MB/s) stay on the Jetson.

  ros2 launch /slam-roma/launch/robot_camera.launch.py camera:=oakd x:=0.17 z:=0.10 pitch:=0.21
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)

DEPTH = {  # camera -> (depth topic, camera_info topic, minimum range m); the same as in rosbot.sh
    "oakd": ("/camera/stereo/image_raw", "/camera/stereo/camera_info", "0.35"),
    "realsense": ("/camera/depth/image_rect_raw", "/camera/depth/camera_info", "0.28"),
}


def generate_launch_description():
    L = LaunchConfiguration
    args = [DeclareLaunchArgument(n, default_value=d)
            for n, d in [("camera", "oakd"), ("x", "0.17"), ("y", "0.0"), ("z", "0.10"), ("pitch", "0.21"),
                         ("min_height", "0.05")]]   # real depth noise: floor below 5 cm is floor
    pos = {"x": L("x"), "y": L("y"), "z": L("z"), "pitch": L("pitch")}
    oakd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(HERE, "oakd.launch.py")),
        launch_arguments=pos.items(),
        condition=LaunchConfigurationEquals("camera", "oakd"),
    )
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(HERE, "realsense_d435.launch.py")),
        launch_arguments={**pos, "urdf_has_camera": "false"}.items(),
        condition=LaunchConfigurationEquals("camera", "realsense"),
    )
    depth = [ExecuteProcess(
        cmd=["python3", "-W", "ignore", os.path.join(REPO, "scripts", "depth_obstacles.py"),
             "--ros-args", "-p", "use_sim_time:=false", "-p", ["min_height:=", L("min_height")],
             "-p", f"depth_topic:={topic}", "-p", f"info_topic:={info}", "-p", f"min_range:={rmin}"],
        output="screen",
        condition=LaunchConfigurationEquals("camera", cam),
    ) for cam, (topic, info, rmin) in DEPTH.items()]
    return LaunchDescription(args + [oakd, realsense] + depth)
