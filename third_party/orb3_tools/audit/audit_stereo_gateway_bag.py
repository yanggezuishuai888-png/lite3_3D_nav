#!/usr/bin/env python3
"""Check Lite3 stereo pairing and IMU timing in a recorded MCAP."""

import argparse
from collections import Counter
import json
import statistics

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Image, Imu


LEFT = "/lite3/camera/infra1/image_rect_raw"
RIGHT = "/lite3/camera/infra2/image_rect_raw"
IMU = "/lite3/imu/data"
REQUIRED = (
    LEFT, RIGHT, IMU, "/lite3/camera/infra1/camera_info", "/lite3/camera/infra2/camera_info",
    "/tf_static", "/lite3/leg_odom2", "/lite3/gateway/status",
    "/lite3/gateway/link_valid", "/lite3/gateway/time_valid",
)


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def stats(stamps, limit_ms):
    gaps = [(b - a) / 10**6 for a, b in zip(stamps, stamps[1:])]
    span = (stamps[-1] - stamps[0]) / 10**9 if len(stamps) > 1 else 0
    return {
        "count": len(stamps), "span_seconds": span,
        "hz": (len(stamps) - 1) / span if span > 0 else 0,
        "median_gap_ms": statistics.median(gaps) if gaps else None,
        "max_gap_ms": max(gaps) if gaps else None,
        "over_limit": sum(gap > limit_ms for gap in gaps),
        "non_increasing": sum(gap <= 0 for gap in gaps),
    }


def audit(bag):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id="mcap"), ConverterOptions("", ""))
    counts = Counter()
    images = {LEFT: {}, RIGHT: {}}
    stamps = {LEFT: [], RIGHT: []}
    profiles = {LEFT: set(), RIGHT: set()}
    imu = []
    while reader.has_next():
        topic, data, recorded_ns = reader.read_next()
        counts[topic] += 1
        if topic in images:
            image = deserialize_message(data, Image)
            source = stamp_ns(image)
            stamps[topic].append(source)
            images[topic][source] = recorded_ns
            profiles[topic].add((image.width, image.height, image.encoding, image.header.frame_id))
        elif topic == IMU:
            imu.append(stamp_ns(deserialize_message(data, Imu)))

    pairs = sorted(images[LEFT].keys() & images[RIGHT].keys())
    recorded = [max(images[LEFT][stamp], images[RIGHT][stamp]) for stamp in pairs]
    window_imu = [stamp for stamp in imu if pairs and pairs[0] <= stamp <= pairs[-1]]
    imu_stats, pair_stats, recording_stats = stats(window_imu, 50), stats(pairs, 100), stats(recorded, 100)
    issues = [f"Missing {topic}" for topic in REQUIRED if not counts[topic]]
    unmatched = {}
    for side, (topic, other) in enumerate(((LEFT, RIGHT), (RIGHT, LEFT)), start=1):
        if profiles[topic] != {(640, 480, "mono8", f"camera_infra{side}_optical_frame")}:
            issues.append(f"{topic} has an unexpected image format or optical frame")
        if stats(stamps[topic], 100)["non_increasing"]:
            issues.append(f"{topic} has unordered or duplicate source timestamps")
        # Ignore half pairs at the edges of the recording window.
        unmatched[topic] = sum(pairs[0] <= s <= pairs[-1] and s not in images[other]
                               for s in images[topic]) if pairs else len(stamps[topic])
        if unmatched[topic]:
            issues.append(f"{topic} has unpaired frames inside the paired window")
    if pair_stats["hz"] < 14.8 or pair_stats["over_limit"]:
        issues.append("Stereo source rate or 100 ms source gap target missed")
    if recording_stats["over_limit"] or recording_stats["non_increasing"]:
        issues.append("Recording time has a gap above 100 ms or reordered pairs")
    if (not window_imu or imu_stats["over_limit"] or imu_stats["non_increasing"] or
            max(window_imu[0] - pairs[0], pairs[-1] - window_imu[-1]) > 50_000_000):
        issues.append("IMU source coverage has a gap above 50 ms or unordered samples")
    return {
        "topics": dict(sorted(counts.items())), "unpaired_inside_window": unmatched,
        "profiles": {topic: sorted(formats) for topic, formats in profiles.items()},
        "pair_source": pair_stats, "pair_bag_recording_time": recording_stats,
        "imu_source_during_stereo": imu_stats, "issues": issues,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    args = parser.parse_args()
    result = audit(args.bag)
    print(json.dumps(result, indent=2))
    raise SystemExit(bool(result["issues"]))
