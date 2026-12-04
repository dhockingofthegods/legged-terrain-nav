import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("legged_nav_bringup")

    robot_arg = DeclareLaunchArgument("robot", default_value="g1")
    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="sim",
        description="sim (/odometry/high_rate, /lidar/points) or legged_lio (/legged_lio/odometry, /legged_lio/deskewed_cloud)",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    launch_rviz_arg = DeclareLaunchArgument("rviz", default_value="false")

    robot = LaunchConfiguration("robot")
    odom_source = LaunchConfiguration("odom_source")
    use_sim_time = LaunchConfiguration("use_sim_time")

    profile_yaml = PythonExpression([
        f"'{os.path.join(pkg_share, 'config', 'robot_profile_')}' + '",
        robot,
        "' + '.yaml'",
    ])
    odom_topic = PythonExpression([
        "'/legged_lio/odometry' if '",
        odom_source,
        "' == 'legged_lio' else '/odometry/high_rate'",
    ])
    lidar_topic = PythonExpression([
        "'/legged_lio/deskewed_cloud' if '",
        odom_source,
        "' == 'legged_lio' else '/lidar/points'",
    ])

    nav2_params = os.path.join(pkg_share, "config", "nav2_legged_params.yaml")
    bt_xml = os.path.join(pkg_share, "config", "bt", "legged_navigate_to_pose.xml")
    rviz_cfg = os.path.join(pkg_share, "rviz", "legged_terrain_nav.rviz")

    elevation_mapper_node = Node(
        package="terrain_elevation_mapping",
        executable="elevation_mapper_node",
        name="elevation_mapper_node",
        output="screen",
        parameters=[
            profile_yaml,
            {
                "use_sim_time": use_sim_time,
                "topics.odom": odom_topic,
                "topics.lidar": lidar_topic,
                "topics.rgbd": "/rgbd/points",
            },
        ],
    )

    footstep_node = Node(
        package="footstep_feasibility",
        executable="footstep_feasibility_node",
        name="footstep_feasibility_node",
        output="screen",
        parameters=[
            profile_yaml,
            {
                "use_sim_time": use_sim_time,
                "topics.odom": odom_topic,
                "topics.cmd_vel_raw": "/cmd_vel_raw",
                "topics.cmd_vel_safe": "/cmd_vel_safe",
            },
        ],
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_params, {"use_sim_time": use_sim_time}],
    )

    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_params, {"use_sim_time": use_sim_time, "odom_topic": odom_topic}],
        remappings=[
            ("cmd_vel", "/cmd_vel_raw"),
            ("/cmd_vel", "/cmd_vel_raw"),
            ("odom", odom_topic),
            ("/odom", odom_topic),
        ],
    )

    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[nav2_params, {"use_sim_time": use_sim_time}],
    )

    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            nav2_params,
            {
                "use_sim_time": use_sim_time,
                "odom_topic": odom_topic,
                "default_nav_to_pose_bt_xml": bt_xml,
                "default_nav_through_poses_bt_xml": bt_xml,
            },
        ],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["planner_server", "controller_server", "behavior_server", "bt_navigator"],
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_cfg],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        robot_arg,
        odom_source_arg,
        use_sim_time_arg,
        launch_rviz_arg,
        elevation_mapper_node,
        footstep_node,
        planner_server,
        controller_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
        rviz_node,
    ])
