#!/usr/bin/env python3
"""Compare collision results and startup times in four pure Gazebo simulations."""

import math
import os
import random
import signal
import subprocess
import threading
import time

import rclpy
from moveit_msgs.srv import GetStateValidity

from pro450_configuration import ARM_JOINTS, init_pose_deg, joint_limits_rad


REGRESSION_POSE = (1.5168362069, -1.9664152289, -1.2353321188,
                   -1.9199941809, -2.7488577590, -0.9364640858)


def sample_poses(with_gripper):
    rng = random.Random(450)
    previous = [math.radians(angle) for angle in init_pose_deg('v2')]
    limits = joint_limits_rad('v2')[:len(ARM_JOINTS)]
    yield previous + ([0.0] if with_gripper else [])
    yield list(REGRESSION_POSE) + ([0.25] if with_gripper else [])
    for index in range(160):
        target = [rng.uniform(lower, upper) for lower, upper in limits]
        fractions = (0.25, 0.5, 0.75, 1.0) if index % 2 == 0 else (1.0,)
        for fraction in fractions:
            pose = [start + fraction * (end - start) for start, end in zip(previous, target)]
            yield pose + ([(index % 5) / 4] if with_gripper else [])
        previous = target


def record_startup(process, timestamps, ready):
    for line in process.stdout:
        now = time.monotonic()
        if 'process started with pid' in line and '[move_group-' in line:
            timestamps['move_group'] = now
        if 'You can start planning now!' in line:
            timestamps['planning'] = now
        if 'Installed MoveIt ground safety object' in line:
            timestamps['ready'] = now
            ready.set()
        print(line, end='', flush=True)


def get_collision_results(with_gripper):
    node = rclpy.create_node('pro450_v2_collision_comparison')
    try:
        client = node.create_client(GetStateValidity, '/check_state_validity')
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/check_state_validity unavailable')
        results = []
        for positions in sample_poses(with_gripper):
            request = GetStateValidity.Request()
            request.robot_state.is_diff = True
            request.robot_state.joint_state.name = list(ARM_JOINTS) + (
                ['gripper_controller'] if with_gripper else [])
            request.robot_state.joint_state.position = positions
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            if not future.done() or (reply := future.result()) is None:
                raise RuntimeError(f'Collision service did not respond for {positions}')
            pairs = {tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in reply.contacts}
            results.append((reply.valid, pairs))
        return results
    finally:
        node.destroy_node()


def run(with_gripper, mesh):
    started = time.monotonic()
    timestamps = {}
    ready = threading.Event()
    process = subprocess.Popen(
        ['ros2', 'launch', 'mycobotpro450_gazeboros2', 'slider.launch.py',
         'environment:=simulation', 'urdf:=v2', 'gazebo_gui:=false',
         f'with_gripper:={str(with_gripper).lower()}', f'moveit_collision_mesh:={mesh}'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )
    reader = threading.Thread(target=record_startup, args=(process, timestamps, ready), daemon=True)
    reader.start()
    try:
        while not ready.wait(0.2):
            if process.poll() is not None or time.monotonic() - started > 240:
                raise RuntimeError(f'Gazebo/MoveIt did not become ready ({with_gripper=}, {mesh=})')
        print(f'{with_gripper=}, {mesh=}: launch to floor ready {timestamps["ready"] - started:.3f} s, '
              f'MoveIt initialization {timestamps["planning"] - timestamps["move_group"]:.3f} s')
        return get_collision_results(with_gripper)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        reader.join(timeout=2)


def main():
    rclpy.init()
    different = False
    try:
        for with_gripper in (False, True):
            original = run(with_gripper, 'original')
            simplified = run(with_gripper, 'simplified')
            false_positives = false_negatives = contact_diffs = 0
            for positions, before, after in zip(sample_poses(with_gripper), original, simplified, strict=True):
                valid_before, contacts_before = before
                valid_after, contacts_after = after
                false_positives += valid_before and not valid_after
                false_negatives += not valid_before and valid_after
                contact_diffs += contacts_before != contacts_after
                if before != after:
                    print(f'Difference at {positions}: {before} -> {after}', flush=True)
            print(f'{with_gripper=}: {len(original)} poses, {false_positives} false positives, '
                  f'{false_negatives} false negatives, {contact_diffs} contact-pair differences', flush=True)
            different |= bool(false_positives or false_negatives or contact_diffs)
    finally:
        rclpy.try_shutdown()
    return int(different)


if __name__ == '__main__':
    raise SystemExit(main())
