#!/usr/bin/env python3
"""Exercise the isolated transfer, Sender and Receiver using loopback only."""
import csv
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from sensor_msgs.msg import Imu


stage = Path(sys.argv[1]).resolve()
logs = Path(tempfile.mkdtemp(prefix="smoke.", dir=stage))
print(logs, flush=True)
os.environ.update(ROS_DOMAIN_ID="187", ROS_LOCALHOST_ONLY="1",
                  RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
os.environ.pop("CYCLONEDDS_URI", None)
rclpy.init()
node = rclpy.create_node("lite3_imu_clock_loopback")
processes = []
streams = {"raw": {}, "corrected": {}, "wire": {}}
for key, topic in (("raw", "/imu/data"), ("corrected", "/imu/data_corrected"),
                   ("wire", "/imu_clock_test/imu/data")):
    def receive(msg, key=key):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        streams[key][round(msg.angular_velocity.x)] = stamp
    node.create_subscription(Imu, topic, receive, 512)


def launch(name, executable, params, env=None):
    args = [str(executable), "--ros-args"]
    for key, value in params.items():
        args.extend(("-p", f"{key}:={value}"))
    with (logs / (name + ".log")).open("w") as log:
        processes.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                          env=env if env is not None else os.environ))


def pump_until(deadline):
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=max(0.0, min(0.003, deadline - time.monotonic())))


try:
    prefix = stage / "gateway-install/lite3_sensor_gateway/lib/lite3_sensor_gateway"
    launch("transfer", stage / "transfer-build/jetson2motion",
           dict(local_port=43997, target_ip="127.0.0.1", target_port=43993),
           dict(os.environ, LITE3_IMU_BOARD_CLOCK="1",
                LITE3_MOTION_IMU_TRACE=str(logs / "motion.csv")))
    launch("receiver", prefix / "receiver", dict(
        bind_ip="127.0.0.2", sender_ip="127.0.0.1", telemetry_port=45911,
        image_port=45913, output_prefix="/imu_clock_test", require_peer_clock_for_publish="false"),
        dict(os.environ, LITE3_RECEIVER_IMU_TRACE=str(logs / "receiver.csv")))
    launch("sender", prefix / "sender", dict(
        bind_ip="127.0.0.1", pc_ip="127.0.0.2", telemetry_port=45911, image_port=45913,
        imu_topic="/imu/data_corrected", require_peer_clock_for_publish="false"),
        dict(os.environ, LITE3_SENDER_IMU_TRACE=str(logs / "sender.csv")))
    pump_until(time.monotonic() + 2)
    assert all(process.poll() is None for process in processes)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        start = time.monotonic()
        for i in range(1300):
            intended = start + i * 0.005
            if i == 1100:
                intended += 0.0048
            pump_until(intended)
            packet_tick = (i - 1 if i == 1200 else i) * 5
            packet = struct.pack("<iiiI9f", 0x010901, 0, 0, packet_tick,
                                 0, 0, 0, float(i), 0, 0, 0, 0, 9.8)
            udp.sendto(packet, ("127.0.0.1", 43997))
    pump_until(time.monotonic() + 1)
finally:
    for process in reversed(processes):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    for process in reversed(processes):
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    node.destroy_node()
    rclpy.shutdown()

raw, corrected, wire = (streams[k] for k in ("raw", "corrected", "wire"))
assert 1200 in raw and 1200 not in corrected and 1200 not in wire
assert len(corrected) > 400 and set(wire) == set(corrected), tuple(map(len, (raw, corrected, wire)))
delta_raw = raw[1101] - raw[1100]
delta_corrected = corrected[1101] - corrected[1100]
delta_wire = wire[1101] - wire[1100]
assert 0 < delta_raw < 3_000_000, delta_raw
assert 4_700_000 < delta_corrected < 5_300_000, delta_corrected
assert abs(delta_corrected - delta_wire) < 150_000, (delta_corrected, delta_wire)
assert all(wire[j] > wire[i] for i, j in zip(sorted(wire), sorted(wire)[1:]))


def trace_rows(name, lanes):
    with (logs / (name + ".csv")).open() as stream:
        lines = stream.readlines()
    footers = [line for line in lines if line.startswith("#")]
    assert len(footers) == lanes and all(" dropped=0 limited=0" in line for line in footers)
    return list(csv.DictReader(line for line in lines if not line.startswith("#")))


board = trace_rows("motion", 1)
sender = trace_rows("sender", 2)
receiver = trace_rows("receiver", 2)
board_stamps = {row["source_ns"]: row for row in board if row["source_ns"] != "0"}
assert any(row["stage"] == "board_rejected" and row["value"] == str(1199 * 5)
           for row in board)
assert all(board_stamps[str(stamp)]["raw_ns"] == str(raw[i])
           for i, stamp in corrected.items())
by_stage = {}
for row in sender + receiver:
    key = row["session"], row["sequence"]
    by_stage.setdefault(row["stage"], {})[key] = row
stages = ("sender_queued", "udp_sent", "udp_received", "ros_published")
keys = set(by_stage[stages[0]])
assert len(keys) == len(wire) and all(keys == set(by_stage[stage]) for stage in stages)
assert {int(row["value"]) for row in by_stage["ros_published"].values()} == set(wire.values())
for key in keys:
    queued, sent, arrived, published = (by_stage[stage][key] for stage in stages)
    assert queued["raw_ns"] in board_stamps
    assert len({row["source_ns"] for row in (queued, sent, arrived, published)}) == 1
    assert int(queued["mono_ns"]) <= int(sent["mono_ns"])
    assert int(arrived["mono_ns"]) <= int(published["mono_ns"])

result = {
    "raw_samples": len(raw), "corrected_samples": len(corrected), "received_samples": len(wire),
    "loopback_burst_raw_interval_ns": delta_raw, "corrected_interval_ns": delta_corrected,
    "received_interval_ns": delta_wire, "duplicate_withheld": True,
    "traced_end_to_end_samples": len(keys),
}
(logs / "result.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
