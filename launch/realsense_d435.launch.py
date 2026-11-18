"""Real Intel RealSense D435 on the ROSbot, configured to match the simulated camera.

  ros2 launch ~/slam-roma/launch/realsense_d435.launch.py                 # URDF already has the camera
  ros2 launch ~/slam-roma/launch/realsense_d435.launch.py urdf_has_camera:=false x:=0.0 z:=0.18 pitch:=0.21

Needs:  sudo apt install ros-humble-realsense2-camera
Topics: /camera/depth/image_rect_raw (16UC1, mm), /camera/depth/camera_info, /camera/color/image_raw
        -- the same names as in Gazebo, so depth_obstacles.py / furniture_mapper.py work unchanged.

urdf_has_camera:=true  (default) the robot description (robot_config/.../custom.yaml, CAM02) already
                       contains camera_link and its optical frames -> the driver must NOT publish TF.
urdf_has_camera:=false the driver publishes its own (factory-calibrated) frames and this file adds
                       base_link -> camera_link from x/y/z/pitch: measure them on your robot!
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    has = LaunchConfiguration("urdf_has_camera")
    args = [DeclareLaunchArgument("urdf_has_camera", default_value="true")]
    for name, default in [("x", "0.0"), ("y", "0.0"), ("z", "0.18"), ("pitch", "0.21")]:
        args.append(DeclareLaunchArgument(name, default_value=default))

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"])),
        launch_arguments={
            "camera_namespace": "",
            "camera_name": "camera",
            "depth_module.depth_profile": "640,480,15",   # (older driver versions: depth_module.profile)
            "depth_module.profile": "640x480x15",
            "rgb_camera.color_profile": "640,480,15",
            "rgb_camera.profile": "640x480x15",
            "enable_color": "true",
            "enable_infra1": "false",
            "enable_infra2": "false",
            "align_depth.enable": "false",
            "pointcloud.enable": "false",          # depth_obstacles.py builds its own, lighter clouds
            "spatial_filter.enable": "true",       # smooths flat surfaces (floor, table tops)
            "temporal_filter.enable": "true",      # removes flicker
            "hole_filling_filter.enable": "false",  # would invent geometry at object edges
            "decimation_filter.enable": "false",   # depth_obstacles.py decimates (stride)
            "publish_tf": PythonExpression(["'false' if '", has, "'.lower() == 'true' else 'true'"]),
            "initial_reset": "true",
        }.items(),
    )
    static_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="base_to_camera_tf",
        condition=UnlessCondition(has),
        arguments=["--x", LaunchConfiguration("x"), "--y", LaunchConfiguration("y"), "--z", LaunchConfiguration("z"),
                   "--pitch", LaunchConfiguration("pitch"), "--frame-id", "base_link", "--child-frame-id", "camera_link"],
    )
    return LaunchDescription(args + [realsense, static_tf])
