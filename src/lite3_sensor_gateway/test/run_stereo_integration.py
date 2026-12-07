#!/usr/bin/env python3
"""Verify paired IR delivery through the actual UDP sender and receiver."""

from collections import defaultdict
import os
from pathlib import Path
import random
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage


FRAMES = ['camera_infra1_optical_frame', 'camera_infra2_optical_frame']
STATIC_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def camera_fixture():
    rclpy.init()
    node = rclpy.create_node('stereo_fixture')
    imu = node.create_publisher(Imu, '/imu/data', 20)
    sensors = []
    tf = node.create_publisher(TFMessage, '/tf_static', STATIC_QOS)
    transforms = []
    for side, frame in enumerate(FRAMES):
        prefix = f'/camera/infra{side + 1}'
        image = Image(width=96, height=64, encoding='mono8', step=96)
        image.header.frame_id = FRAMES[0]  # Legacy wrapper labels both eyes this way.
        noise = random.Random(side)
        image.data = bytes(noise.randrange(128) + 128 * side for _ in range(image.width * image.height))
        info = CameraInfo(width=image.width, height=image.height)
        info.header.frame_id = image.header.frame_id
        info.k[0] = info.k[4] = info.p[0] = info.p[5] = 120.0
        info.p[3] = -6.0 * side
        sensors.append((node.create_publisher(Image, prefix + '/image_rect_raw', qos_profile_sensor_data),
                        node.create_publisher(CameraInfo, prefix + '/camera_info', qos_profile_sensor_data),
                        image, info))
        parent = 'camera_link'
        for child in (f'camera_infra{side + 1}_frame', frame):
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            if side == 1 and parent == 'camera_link':
                transform.transform.translation.x = 0.05
            transforms.append(transform)
            parent = child
    tf.publish(TFMessage(transforms=transforms))
    steady = Clock(clock_type=ClockType.STEADY_TIME)
    next_image = time.monotonic()
    try:
        while rclpy.ok():
            imu_msg = Imu()
            imu_msg.header.stamp = steady.now().to_msg()
            imu.publish(imu_msg)
            if time.monotonic() >= next_image:
                stamp = node.get_clock().now().to_msg()
                for image_pub, info_pub, image, info in reversed(sensors):
                    image.header.stamp = info.header.stamp = stamp
                    image_pub.publish(image)
                    info_pub.publish(info)
                next_image += 1 / 15
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass


class ImageProxy:
    def __init__(self, listener, destination):
        self.socket = listener
        self.destination = destination
        self.stop = threading.Event()
        self.sessions = defaultdict(lambda: defaultdict(set))
        self.held = {}
        self.thread = threading.Thread(target=self.forward)

    def forward(self):
        self.socket.settimeout(0.1)
        while not self.stop.is_set():
            try:
                data, _ = self.socket.recvfrom(1201)
            except socket.timeout:
                continue
            side = data[5]
            session, seq, _, stamp = struct.unpack_from('!QQQQ', data, 8)
            index, count, _, data_count = struct.unpack_from('!HHHH', data, 56)
            kind = seq % 11
            if kind == 3 and side == 25:
                self.sessions[session]['missing'].add(stamp)
                continue
            if kind == 5 and side == 24 and index == 1:
                self.sessions[session]['fec'].add(stamp)
                continue
            key = (session, seq)
            if kind == 8 and side == 24:
                self.held.setdefault(key, []).append(data)
                continue
            self.socket.sendto(data, self.destination)
            if kind == 8 and side == 25 and index == count - 1 and index >= data_count:
                for packet in self.held.pop(key, []):
                    self.socket.sendto(packet, self.destination)
                self.sessions[session]['right_first'].add(stamp)


def bind_port():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    return sock


def run(build):
    processes = []
    logs = build / 'integration-logs'
    logs.mkdir(exist_ok=True)

    def start(name, command, domain):
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        with (logs / f'stereo-{name}.log').open('w') as stream:
            process = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    def gateway(name, label, domain, **params):
        command = [str(build / name), '--ros-args']
        for key, value in params.items():
            command += ['-p', f'{key}:={value}']
        return start(label, command, domain)

    with bind_port() as telemetry, bind_port() as receive_images:
        telemetry_port = telemetry.getsockname()[1]
        image_port = receive_images.getsockname()[1]
    listener = bind_port()
    proxy = ImageProxy(listener, ('127.0.0.1', image_port))
    proxy_port = listener.getsockname()[1]
    common = dict(bind_ip='127.0.0.1', telemetry_port=telemetry_port, stereo_ir='true',
                  require_peer_clock_for_publish='false', image_qos_depth=8)
    sender_params = dict(common, pc_ip='127.0.0.1', image_port=proxy_port,
                         enable_depth='false', image_fec_enabled='true', image_max_mbps=40.0)
    os.environ['ROS_DOMAIN_ID'] = '82'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = rclpy.create_node('stereo_integration_check')
    images = [dict(), dict()]
    calibration = [{}, {}]
    frames = set()
    imu_stamps = []

    for side in range(2):
        prefix = f'/lite3/camera/infra{side + 1}'
        node.create_subscription(Image, prefix + '/image_rect_raw',
                                 lambda m, i=side: images[i].update({stamp_ns(m): m}),
                                 qos_profile_sensor_data)
        node.create_subscription(CameraInfo, prefix + '/camera_info',
                                 lambda m, i=side: calibration[i].update({stamp_ns(m): m}), 10)
    node.create_subscription(TFMessage, '/tf_static',
                             lambda m: frames.update(t.child_frame_id for t in m.transforms), STATIC_QOS)
    node.create_subscription(Imu, '/lite3/imu/data', lambda m: imu_stamps.append(stamp_ns(m)), 20)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

    proxy.thread.start()
    try:
        receiver = gateway('receiver', 'receiver', 82, sender_ip='127.0.0.1',
                           image_port=image_port, **common)
        fixture = start('fixture', [sys.executable, __file__, 'fixture'], 81)
        first = gateway('sender', 'sender1', 81, **sender_params)
        spin(4)
        first.send_signal(signal.SIGINT)
        assert first.wait(timeout=5) == 0
        spin(0.35)
        second = gateway('sender', 'sender2', 81, **sender_params)
        spin(4)
        assert receiver.poll() is None and fixture.poll() is None and second.poll() is None
        second.send_signal(signal.SIGINT)
        assert second.wait(timeout=5) == 0
        spin(0.35)
        proxy.stop.set()
        proxy.thread.join()
        assert len(proxy.sessions) == 2
        delivered = images[0].keys() & images[1].keys()
        assert images[0].keys() == images[1].keys() and len(delivered) >= 45
        for events in proxy.sessions.values():
            assert delivered & events['fec'], 'no FEC-recovered pair'
            assert delivered & events['right_first'], 'no pair with right eye first'
            assert not delivered & events['missing'], 'a half pair escaped the receiver'
        for side in range(2):
            assert len(delivered & calibration[side].keys()) >= 10
            for stamp, image in images[side].items():
                assert (image.header.frame_id, image.encoding, image.width, image.height) == (
                    FRAMES[side], 'mono8', 96, 64)
                assert (sum(image.data) / len(image.data) > 128) == (side == 1)
                if stamp in calibration[side]:
                    info = calibration[side][stamp]
                    assert info.header.frame_id == FRAMES[side] and info.p[3] == -6 * side
        assert set(FRAMES) <= frames and len(imu_stamps) >= 100
        print(f'{len(delivered)} complete pairs through two sessions, FEC and reordered eyes')
    finally:
        proxy.stop.set()
        proxy.thread.join()
        listener.close()
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if sys.argv[1] == 'fixture':
        camera_fixture()
    else:
        run(Path(sys.argv[1]).resolve())
