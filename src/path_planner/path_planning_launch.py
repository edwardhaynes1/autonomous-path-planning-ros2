from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("goal_x", default_value="10.0"),
        DeclareLaunchArgument("goal_y", default_value="10.0"),
        DeclareLaunchArgument("goal_z", default_value="5.0"),

        Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            name="gz_ros_bridge",
            arguments=[
                "/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image"
                "@sensor_msgs/msg/Image@gz.msgs.Image",
                "/depth_camera@sensor_msgs/msg/Image@gz.msgs.Image",
                "/depth_camera/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
                "--ros-args",
                "-r", "/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image:=/camera/color/image",
                "-r", "/depth_camera:=/camera/depth/image",
                "-r", "/depth_camera/points:=/camera/depth/points",
            ],
            output="screen",
        ),

        Node(
            package="path_planner",
            executable="path_planner_node",
            name="path_planner",
            output="screen",
            parameters=[{
                "goal_x": LaunchConfiguration("goal_x"),
                "goal_y": LaunchConfiguration("goal_y"),
                "goal_z": LaunchConfiguration("goal_z"),
                "min_altitude": 3.0,
                "max_altitude": 15.0,
                "no_fly_zones": [5.0, 5.0, 3.0],
            }],
        ),

        Node(
            package="local_planner",
            executable="local_planner_node",
            name="local_planner",
            output="screen",
            parameters=[{
                "k_att": 1.0,
                "k_rep": 3.0,
                "d0": 2.5,
                "max_speed": 2.0,
            }],
        ),
    ])
