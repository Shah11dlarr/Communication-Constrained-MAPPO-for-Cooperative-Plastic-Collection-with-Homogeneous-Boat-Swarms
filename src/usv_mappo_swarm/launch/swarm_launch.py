from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pickup_radius_arg = DeclareLaunchArgument("pickup_radius_m", default_value="2.8")
    max_cap_arg = DeclareLaunchArgument("max_capacity_items", default_value="4")
    delay_min_arg = DeclareLaunchArgument("delay_min_ms", default_value="100.0")
    delay_max_arg = DeclareLaunchArgument("delay_max_ms", default_value="600.0")
    loss_rate_arg = DeclareLaunchArgument("packet_loss_rate", default_value="0.15")

    network_filter = Node(
        package="usv_mappo_swarm",
        executable="network_filter",
        name="network_filter_node",
        output="screen",
        parameters=[
            {
                "delay_min_ms": ParameterValue(LaunchConfiguration("delay_min_ms"), value_type=float),
                "delay_max_ms": ParameterValue(LaunchConfiguration("delay_max_ms"), value_type=float),
                "packet_loss_rate": ParameterValue(LaunchConfiguration("packet_loss_rate"), value_type=float),
            }
        ],
    )

    pickup_node = Node(
        package="usv_mappo_swarm",
        executable="pickup_node",
        name="pickup_node",
        output="screen",
        parameters=[
            {
                "pickup_radius_m": ParameterValue(LaunchConfiguration("pickup_radius_m"), value_type=float),
                "max_capacity_items": ParameterValue(LaunchConfiguration("max_capacity_items"), value_type=int),
            }
        ],
    )

    swarm_master = Node(
        package="usv_mappo_swarm",
        executable="swarm_master_node",
        name="swarm_master_node",
        output="screen",
    )

    mappo_node = Node(
        package="usv_mappo_swarm",
        executable="mappo_node",
        name="mappo_node",
        output="screen",
        parameters=[
            {
                "max_capacity_items": ParameterValue(LaunchConfiguration("max_capacity_items"), value_type=int),
            }
        ],
    )

    vision_node = Node(
        package="usv_mappo_swarm",
        executable="debris_vision_node",
        name="debris_vision_node",
        output="screen",
    )

    dashboard = Node(
        package="usv_mappo_swarm",
        executable="swarm_dashboard_bridge",
        name="swarm_dashboard_bridge",
        output="screen",
    )

    return LaunchDescription([
        pickup_radius_arg,
        max_cap_arg,
        delay_min_arg,
        delay_max_arg,
        loss_rate_arg,
        network_filter,
        pickup_node,
        swarm_master,
        mappo_node,
        vision_node,
        dashboard,
    ])
