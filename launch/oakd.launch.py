"""Real Luxonis OAK-D on the ROSbot, configured to match the simulated camera.

  ros2 launch ~/slam-roma/launch/oakd.launch.py x:=0.17 z:=0.10 pitch:=0.21

Needs:  sudo apt install ros-humble-depthai-ros-driver   (robot: built into robot/Dockerfile.camera)
Topics: /camera/stereo/image_raw (16UC1, mm), /camera/stereo/camera_info  (settings: config/oakd.yaml)
        -- the same names as the simulated OAK-D, so depth_obstacles.py works unchanged.

TF: the driver publishes base_link -> camera (x/y/z/pitch: MEASURE them on the robot, robot/robot.env)
and the lens frames from the camera's own factory calibration (camera_right_camera_optical_frame, ...).
The depth image is in camera_right_camera_optical_frame. This file adds camera_depth_optical_frame at the
same place: the frame name Nav2's costmaps use for the camera (shared with the D435 and the simulation).

Not depthai_ros_driver's camera.launch.py: that one also starts a robot_state_publisher on
/robot_description, which would replace the ROSbot's own robot model for RViz.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode, ParameterFile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def setup(context):
    v = {n: LaunchConfiguration(n).perform(context) for n in ("x", "y", "z", "pitch")}
    tf = {"camera": {  # the same keys as depthai_ros_driver's camera.launch.py (publish_tf_from_calibration)
        "i_publish_tf_from_calibration": True, "i_tf_tf_prefix": "camera", "i_tf_camera_model": "",
        "i_tf_base_frame": "camera", "i_tf_parent_frame": "base_link",
        "i_tf_cam_pos_x": v["x"], "i_tf_cam_pos_y": v["y"], "i_tf_cam_pos_z": v["z"],
        "i_tf_cam_roll": "0.0", "i_tf_cam_pitch": v["pitch"], "i_tf_cam_yaw": "0.0",
        "i_tf_imu_from_descr": "false"}}
    driver = ComposableNodeContainer(
        name="camera_container", namespace="", package="rclcpp_components", executable="component_container",
        composable_node_descriptions=[ComposableNode(
            package="depthai_ros_driver", plugin="depthai_ros_driver::Camera", name="camera", namespace="",
            parameters=[ParameterFile(os.path.join(REPO, "config", "oakd.yaml"), allow_substs=True), tf])],
        output="both",
    )
    depth_frame = Node(
        package="tf2_ros", executable="static_transform_publisher", name="oakd_depth_frame_tf",
        arguments=["--frame-id", "camera_right_camera_optical_frame", "--child-frame-id", "camera_depth_optical_frame"],
    )
    return [driver, depth_frame]


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=d)
            for n, d in [("x", "0.17"), ("y", "0.0"), ("z", "0.10"), ("pitch", "0.21")]]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
