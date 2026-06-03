from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch

# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("so101_with_cameras", package_name="so101_moveit_config").to_moveit_configs()
    return generate_demo_launch(moveit_config)
