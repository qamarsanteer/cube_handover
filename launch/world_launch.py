import os
import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    pkg_dir = get_package_share_directory('cube_handover')
    world_path = os.path.join(pkg_dir, 'worlds', 'cube_handover_world.wbt')

    webots = WebotsLauncher(world=world_path)

    on_exit = launch.actions.RegisterEventHandler(
        event_handler=launch.event_handlers.OnProcessExit(
            target_action=webots,
            on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
        )
    )

    drivers = []
    for name in ['youBot1', 'youBot2']:
        urdf = os.path.join(pkg_dir, 'resource', name.lower() + '.urdf')
        drivers.append(WebotsController(
            robot_name=name,
            parameters=[{'robot_description': urdf}],
        ))

    return LaunchDescription([webots, on_exit] + drivers)