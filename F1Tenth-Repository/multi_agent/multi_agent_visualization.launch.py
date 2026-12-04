from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    folder = Path(__file__).resolve().parent

    package = Path(
        get_package_share_directory("f1tenth_gym_ros")
    )

    map_path = str(
        Path.home() /
        "F1Tenth-Repository/src/f1tenth_gym_ros/"
        "maps/SaoPaulo_obs_map.yaml"
    )

    ego_xacro = package / "launch/ego_racecar.xacro"

    original_description = subprocess.check_output(
        ["xacro", str(ego_xacro)],
        text=True
    )

    actions = []

    # SHARED MAP SERVER

    actions.append(
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{
                "yaml_filename": map_path,
                "topic": "map",
                "frame_id": "map",
                "use_sim_time": False
            }]
        )
    )

    # MAP LIFECYCLE MANAGER

    actions.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["map_server"]
            }]
        )
    )

    # FOUR ROBOT STATE PUBLISHERS

    robots = [
        ("ego", "ego_racecar"),
        ("robot1", "robot1"),
        ("robot2", "robot2"),
        ("robot3", "robot3")
    ]

    for name, frame in robots:

        description = original_description.replace(
            "ego_racecar",
            frame
        )

        root = ET.fromstring(description)

        root.set("name", frame)

        # INDIVIDUAL ROBOT COLORS

        colors = {
            "ego":    "0.05 0.85 0.10 1.0",
            "robot1": "1.00 0.05 0.05 1.0",
            "robot2": "0.05 0.25 1.00 1.0",
            "robot3": "1.00 0.50 0.00 1.0"
        }

        rgba = colors[name]

        # Remove original shared materials.

        for material in root.findall("material"):
            root.remove(material)

        # Apply unique materials to robot visuals.

        for index, visual in enumerate(
            root.findall(".//visual")
        ):

            for material in visual.findall("material"):
                visual.remove(material)

            material = ET.SubElement(
                visual,
                "material",
                {"name": f"{frame}_color_{index}"}
            )

            ET.SubElement(
                material,
                "color",
                {"rgba": rgba}
            )


        links = {
            link.attrib["name"]
            for link in root.findall("link")
        }

        if f"{frame}/base_link" not in links:
            raise RuntimeError(
                f"Incorrect URDF frame for {frame}"
            )

        description = ET.tostring(
            root,
            encoding="unicode"
        )

        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name=f"{name}_robot_state_publisher",
                output="screen",
                parameters=[{
                    "robot_description": description,
                    "use_sim_time": False
                }],
                remappings=[
                    (
                        "/robot_description",
                        f"/{name}_robot_description"
                    ),
                    (
                        "/joint_states",
                        f"/{frame}/joint_states"
                    )
                ]
            )
        )

    # RVIZ

    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="multi_agent_rviz",
            output="screen",
            arguments=[
                "-d",
                str(folder / "multi_agent.rviz")
            ],
            parameters=[{
                "use_sim_time": False
            }]
        )
    )

    return LaunchDescription(actions)
