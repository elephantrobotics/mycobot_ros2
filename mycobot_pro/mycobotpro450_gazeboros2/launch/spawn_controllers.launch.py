import os
import sys
from ament_index_python.packages import get_package_prefix
sys.path.insert(0, os.path.join(get_package_prefix("mycobotpro450_gazeboros2"), "lib", "mycobotpro450_gazeboros2"))
from pro450_configuration import build_moveit_config, public_profile
from moveit_configs_utils.launches import generate_spawn_controllers_launch


def generate_launch_description():
    with_gripper, urdf = public_profile()
    moveit_config = build_moveit_config(with_gripper, urdf)
    return generate_spawn_controllers_launch(moveit_config)

