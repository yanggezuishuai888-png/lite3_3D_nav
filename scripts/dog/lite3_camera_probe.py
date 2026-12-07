#!/usr/bin/env python3
"""Check for D435i process owners or verify live ROS image pairs on the robot."""

import sys
from pathlib import Path
import time


def camera_processes():
    for process in Path('/proc').glob('[0-9]*'):
        try:
            args = (process / 'cmdline').read_bytes().split(b'\0')
            if not args or not args[0]:
                continue
            camera_node = args[0].rsplit(b'/', 1)[-1] == b'realsense2_camera_node'
            camera_launch = any(
                args[index:index + 3] == [b'launch', b'realsense2_camera', b'dr_camera_launch.py']
                for index in range(1, min(4, len(args)))
            )
            if camera_node or camera_launch:
                yield process.name, (process / 'cgroup').read_text()
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue


def check_owners(allow_units):
    units = ('realsense_ros2.service', 'lite3-realsense-stereo.service')
    owners = []
    for pid, cgroup in camera_processes():
        if allow_units and any(path.rsplit('/', 1)[-1] in units for path in cgroup.splitlines()):
            continue
        owners.append(pid)
    if owners:
        print(f'Camera process still owns the device or is starting (PID {", ".join(owners)}). '
              'Stop the manual camera launch before switching.', file=sys.stderr)
    return int(bool(owners))


def probe(mode):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    topics = {
        'stereo-ir': (('/camera/infra1/image_rect_raw', 'mono8'),
                      ('/camera/infra2/image_rect_raw', 'mono8')),
        'rgbd': (('/camera/color/image_raw', 'rgb8'),
                 ('/camera/aligned_depth_to_color/image_raw', '16UC1')),
    }
    rclpy.init()
    node = rclpy.create_node('lite3_camera_mode_probe')
    seen = [set(), set()]
    last_match = 0
    pairs = 0

    def on_image(side, encoding, image):
        nonlocal last_match, pairs
        if image.encoding != encoding or not image.width or not image.height:
            return
        if mode == 'stereo-ir' and (image.width, image.height) != (640, 480):
            return
        stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
        if stamp <= last_match:
            return
        other = seen[1 - side]
        if stamp in other:
            last_match = stamp
            pairs += 1
            for pending in seen:
                pending.difference_update({old for old in pending if old <= stamp})
        else:
            seen[side].add(stamp)
            if len(seen[side]) > 16:
                seen[side].remove(min(seen[side]))

    try:
        for side, (topic, encoding) in enumerate(topics[mode]):
            node.create_subscription(
                Image, topic, lambda message, i=side, e=encoding: on_image(i, e, message),
                qos_profile_sensor_data)
        until = time.monotonic() + 30
        while rclpy.ok() and pairs < 5 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.15)
        print(f'{mode}: {pairs} live image pairs with identical source stamps')
        return 0 if pairs >= 5 else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    action = sys.argv[1]
    if action in ('owners', 'unmanaged'):
        raise SystemExit(check_owners(action == 'unmanaged'))
    if action in ('stereo-ir', 'rgbd'):
        raise SystemExit(probe(action))
    raise SystemExit('Expected owners, unmanaged, stereo-ir or rgbd')
