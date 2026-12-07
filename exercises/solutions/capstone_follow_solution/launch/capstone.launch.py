"""The whole follower, assembled. Assumes `course sim` and `course bringup`
are already running.

    ros2 launch capstone_follow_solution capstone.launch.py score:=true

On the real aircraft add real:=true. That does three things: uses the
computer's clock (there is no simulation clock), turns on the safety limits
(5 m/s, 10 m floor, 50 m fence), and waits for the pilot to arm and switch to
Offboard instead of doing it automatically. Scoring is off on the real aircraft.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context).lower()
    real = arg("real") == "true"
    clock = {"use_sim_time": not real}

    guidance = {"start_enabled": False, "feedforward": arg("feedforward") == "true"}
    if real:
        guidance.update({"max_speed": 5.0, "altitude_floor": 10.0, "geofence_radius": 50.0})

    out = [
        Node(package="lab4_perception_solution", executable="target_locator.py",
             name="target_locator", output="screen", parameters=[clock]),
        Node(package="lab4_perception_solution", executable="gimbal_pointer.py",
             name="gimbal_pointer", output="screen", parameters=[clock]),
        Node(package="lab5_follow_solution", executable="target_tracker.py",
             name="target_tracker", output="screen", parameters=[clock]),
        Node(package="lab5_follow_solution", executable="follow_guidance.py",
             name="follow_guidance", output="screen", parameters=[clock, guidance]),
        Node(package="capstone_follow_solution", executable="mission_manager.py",
             name="mission_manager", output="screen",
             parameters=[clock, {"auto_start": not real}]),
    ]
    if arg("score") == "true" and not real:
        out.append(Node(package="drone_course_sim", executable="scoring_node.py",
                        name="scoring", output="screen",
                        parameters=[clock, {"duration": float(arg("duration")),
                                            "tier": int(arg("tier"))}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("real", default_value="false"),
        DeclareLaunchArgument("feedforward", default_value="true"),
        DeclareLaunchArgument("score", default_value="false"),
        DeclareLaunchArgument("duration", default_value="120.0"),
        DeclareLaunchArgument("tier", default_value="1"),
        OpaqueFunction(function=nodes),
    ])
