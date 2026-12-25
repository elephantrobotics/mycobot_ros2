"""One installation profile shared by model generation and control processes."""
import copy
import math
import xml.etree.ElementTree as ET

ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
GRIPPER_JOINT = 'gripper_controller'
V1_ARM_LIMITS_DEG = ((-162, 162), (-125, 125), (-154, 154), (-162, 162),
                     (-162, 162), (-165, 165))
ARM_LIMITS_DEG = {'v1': V1_ARM_LIMITS_DEG,
                  'v2': (*V1_ARM_LIMITS_DEG[:4], (-252, 72), V1_ARM_LIMITS_DEG[5])}
# Feedback and the robot model include encoder overshoot at either soft limit.
JOINT_FEEDBACK_MARGIN_DEG = 0.1
DEFAULT_HARDWARE_HOME_DEG = (0.0, -10.0, -123.0, 45.0, 0.0, 0.0)


def require_urdf(value):
    if not isinstance(value, str) or value not in ARM_LIMITS_DEG:
        raise ValueError(f"Invalid Pro450 urdf profile: {value!r}; expected v1 or v2")
    return value


def arm_limits_deg(urdf, *, feedback=False):
    limits = ARM_LIMITS_DEG[require_urdf(urdf)]
    if feedback:
        return tuple((lo - JOINT_FEEDBACK_MARGIN_DEG, hi + JOINT_FEEDBACK_MARGIN_DEG)
                     for lo, hi in limits)
    return limits


def joint_model_offset_deg(index, urdf):
    return 90.0 if require_urdf(urdf) == 'v2' and index == 4 else 0.0


def hardware_to_model_deg(angles, urdf):
    return [value + joint_model_offset_deg(i, urdf) for i, value in enumerate(angles)]


def model_to_hardware_deg(angles, urdf):
    return [value - joint_model_offset_deg(i, urdf) for i, value in enumerate(angles)]


def model_arm_limits_deg(urdf, *, feedback=False):
    limits = arm_limits_deg(urdf, feedback=feedback)
    return [(lo + offset, hi + offset) for (lo, hi), offset in zip(
        limits, hardware_to_model_deg([0.] * len(ARM_JOINTS), urdf))]


def joint_limits_rad(urdf, *, feedback=False):
    return [(math.radians(lo), math.radians(hi))
            for lo, hi in model_arm_limits_deg(urdf, feedback=feedback)] + [(0., 1.)]


def init_pose_deg(urdf):
    """Return-to-zero target in model coordinates."""
    hardware_zero = (0., 0., 0., 0., -90. if require_urdf(urdf) == 'v2' else 0., 0.)
    return tuple(hardware_to_model_deg(hardware_zero, urdf))

def hardware_feedback_to_model_deg(angles, urdf):
    if not isinstance(angles, (list, tuple)) or len(angles) != len(ARM_JOINTS):
        raise ValueError("Incomplete Pro450 arm feedback")
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) for value in angles):
        raise ValueError("Invalid Pro450 arm feedback")

    if any(
        not lower <= value <= upper
        for value, (lower, upper) in zip(angles, arm_limits_deg(urdf, feedback=True))):
        raise ValueError("Pro450 arm feedback violates model joint limits")
    return hardware_to_model_deg(angles, urdf)


def hardware_joint_target(angles, urdf):
    if not isinstance(angles, (list, tuple)) or len(angles) != len(ARM_JOINTS):
        raise ValueError('Expected six Pro450 joint target angles')
    target = []
    for value, (lower, upper) in zip(angles, model_arm_limits_deg(urdf)):
        if (type(value) not in (int, float) or not math.isfinite(value)
                or not lower - 1e-9 <= value <= upper + 1e-9):
            raise ValueError('Pro450 joint target violates model joint limits')
        # Radian-to-degree conversion can put an endpoint one bit outside
        # the table. Always send the endpoint itself in that case.
        target.append(min(upper, max(lower, value)))
    return model_to_hardware_deg(target, urdf)

def require_flag(value):
    if type(value) is not bool:
        raise ValueError('Missing or invalid with_gripper capability; restart the matching public environment')
    return value


def collision_policy(value):
    if type(value) is not bool:
        raise ValueError('Missing or invalid allow_collision capability; restart the matching public environment')
    return value


def joints(with_gripper):
    return ARM_JOINTS + ([GRIPPER_JOINT] if require_flag(with_gripper) else [])


def controllers(with_gripper):
    return ['arm_controller', 'joint_state_broadcaster'] + (
        ['pro_gripper_controller'] if require_flag(with_gripper) else [])

def geometry_xml(path, with_gripper=True):
    """Keep offline geometry tools compatible with the conditional URDF source."""
    root = ET.parse(path).getroot()
    for parent in list(root.iter()):
        for child in list(parent):
            if child.tag == '{http://www.ros.org/wiki/xacro}if' and child.get('value') == '$(arg with_gripper)':
                index = list(parent).index(child)
                parent.remove(child)
                if require_flag(with_gripper):
                    for item in list(child):
                        parent.insert(index, item)
                        index += 1
    return root

def configure_node(node):
    node.declare_parameter('urdf', "v1")
    node.urdf_profile = require_urdf(node.get_parameter("urdf").value)

    node.declare_parameter("with_gripper", True)
    node.with_gripper = require_flag(node.get_parameter("with_gripper").value)
    node.declare_parameter("allow_collision", False)
    node.allow_collision = collision_policy(node.get_parameter("allow_collision").value)

    node.command_joints = joints(node.with_gripper)
    node.joint_limits = joint_limits_rad(node.urdf_profile)[:len(node.command_joints)]
    node.feedback_limits = joint_limits_rad(node.urdf_profile, feedback=True)[:len(node.command_joints)]

def controller_config(source, with_gripper):
    result = copy.deepcopy(source)
    if not require_flag(with_gripper):
        result['controller_manager']['ros__parameters'].pop('pro_gripper_controller', None)
        result.pop('pro_gripper_controller', None)
        result['joint_state_broadcaster']['ros__parameters']['joints'] = list(ARM_JOINTS)
    return result


def project_semantic(text, with_gripper):
    if require_flag(with_gripper):
        return text
    root = ET.fromstring(text)
    links = {'world', 'base', *[f'link{i}' for i in range(1, 7)]}
    names = {'base_joint', *ARM_JOINTS}
    for child in list(root):
        if (child.tag == 'group' and child.get('name') == 'gripper' or
                child.tag == 'group_state' and child.get('group') == 'gripper' or
                child.tag == 'end_effector' or
                child.tag == 'passive_joint' and child.get('name') not in names or
                child.tag == 'disable_collisions' and
                (child.get('link1') not in links or child.get('link2') not in links)):
            root.remove(child)
        elif child.tag == 'group' and child.get('name') == 'arm':
            for item in list(child):
                if item.tag == 'joint' and item.get('name') not in names:
                    child.remove(item)
                elif item.tag == 'chain':
                    item.set('tip_link', 'link6')
    return ET.tostring(root, encoding='unicode')


def project_moveit(config, with_gripper):
    config.robot_description_semantic['robot_description_semantic'] = project_semantic(
        config.robot_description_semantic['robot_description_semantic'], with_gripper)
    if not with_gripper:
        config.joint_limits['robot_description_planning']['joint_limits'].pop(GRIPPER_JOINT, None)
        manager = config.trajectory_execution.get('moveit_simple_controller_manager', {})
        manager['controller_names'] = [n for n in manager.get('controller_names', [])
                                       if n != 'pro_gripper_controller']
        manager.pop('pro_gripper_controller', None)
        config.robot_description_kinematics.get('robot_description_kinematics', {}).pop('gripper', None)
    return config


def build_moveit_config(with_gripper, urdf='v1', *, original_collision=False):
    from moveit_configs_utils import MoveItConfigsBuilder

    urdf = require_urdf(urdf)
    with_gripper = require_flag(with_gripper)
    builder = MoveItConfigsBuilder('firefighter', package_name='mycobotpro450_gazeboros2')
    builder.robot_description(mappings={
        'urdf': urdf,
        'with_gripper': 'true' if with_gripper else 'false',
        'collision_mesh_dir': 'collision_original' if urdf == 'v2' and original_collision
        else 'collision_exact',
    })
    if urdf == 'v2':
        model = 'gripper' if with_gripper else 'arm'
        builder.robot_description_semantic(file_path=f'config/v2/{model}.srdf')
    config = project_moveit(builder.to_moveit_configs(), with_gripper)
    if urdf == 'v2':
        limits = config.joint_limits['robot_description_planning']['joint_limits']
        for name, (lower, upper) in zip(ARM_JOINTS, joint_limits_rad(urdf)):
            limits[name].update(has_position_limits=True, min_position=lower, max_position=upper)
    return config


def public_profile(timeout=2.0):
    """Auxiliary visualizers inherit a live environment; standalone tools default to gripper."""
    import json
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    context = Context()
    rclpy.init(context=context)
    node = Node('pro450_auxiliary_profile', context=context)
    result = []
    def received(msg):
        result.append(json.loads(msg.data))
    node.create_subscription(String, '/pro450/environment_state', received,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        deadline = time.monotonic() + timeout
        while not result and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not result:
            return True, 'v1'
        return require_flag(result[-1].get('with_gripper')), require_urdf(result[-1].get('urdf'))
    finally:
        node.destroy_node()
        context.try_shutdown()
