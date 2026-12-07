#!/usr/bin/env python3
"""Export a Lite3 dual-IR MCAP and calibration for ORB-SLAM3 stereo_inertial_euroc."""

import argparse
from bisect import bisect_right
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


IMAGE_TOPICS = tuple(f"/lite3/camera/infra{i}/image_rect_raw" for i in (1, 2))
INFO_TOPICS = tuple(f"/lite3/camera/infra{i}/camera_info" for i in (1, 2))
OPTICAL_FRAMES = tuple(f"camera_infra{i}_optical_frame" for i in (1, 2))
IMU_TOPIC = "/lite3/imu/data"
TF_TOPIC = "/tf_static"
NS_PER_SECOND = 1_000_000_000
MAX_IMU_GAP_NS = 50_000_000


def read_bag(bag, topics):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    missing = set(topics) - {topic.name for topic in reader.get_all_topics_and_types()}
    if missing:
        raise ValueError("Bag is missing topics: " + ", ".join(sorted(missing)))
    reader.set_filter(StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        yield topic, payload


def stamp_ns(message):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS_PER_SECOND:
        raise ValueError(f"Invalid source timestamp for {message.header.frame_id}")
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


def append_stamp(stamps, stamp, topic):
    if stamp <= 0 or (stamps and stamp <= stamps[-1]):
        raise ValueError(f"Zero, duplicate or out-of-order source stamp on {topic}: {stamp}")
    stamps.append(stamp)


def image_profile(image):
    return image.header.frame_id, image.width, image.height, image.encoding


def info_profile(info):
    return (info.header.frame_id, info.width, info.height, info.distortion_model,
            tuple(info.k), tuple(info.d), tuple(info.r), tuple(info.p))


def transform_values(transform):
    t = transform.transform.translation
    q = transform.transform.rotation
    values = np.array([t.x, t.y, t.z, q.x, q.y, q.z, q.w])
    if not np.isfinite(values).all() or not np.isclose(np.linalg.norm(values[3:]), 1.0, atol=1e-5):
        raise ValueError(f"Invalid static TF for {transform.child_frame_id}")
    return values


def transform_matrix(transform):
    values = transform_values(transform)
    x, y, z, w = values[3:]
    matrix = np.eye(4)
    matrix[:3, :3] = (
        (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
        (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
        (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
    )
    matrix[:3, 3] = values[:3]
    return matrix


def scan_bag(bag):
    image_stamps = {topic: [] for topic in IMAGE_TOPICS}
    calibration = {}
    imu_stamps, imu_values = [], []
    imu_frames = set()
    transforms = {}
    for topic, payload in read_bag(bag, (*IMAGE_TOPICS, *INFO_TOPICS, IMU_TOPIC, TF_TOPIC)):
        if topic in image_stamps:
            msg = deserialize_message(payload, Image)
            side = IMAGE_TOPICS.index(topic)
            if image_profile(msg) != (OPTICAL_FRAMES[side], 640, 480, "mono8"):
                raise ValueError(f"Unexpected image profile on {topic}: {image_profile(msg)}")
            append_stamp(image_stamps[topic], stamp_ns(msg), topic)
        elif topic in INFO_TOPICS:
            msg = deserialize_message(payload, CameraInfo)
            previous = calibration.setdefault(topic, msg)
            if info_profile(previous) != info_profile(msg):
                raise ValueError(f"CameraInfo changed on {topic}")
        elif topic == IMU_TOPIC:
            msg = deserialize_message(payload, Imu)
            append_stamp(imu_stamps, stamp_ns(msg), topic)
            imu_frames.add(msg.header.frame_id)
            gyro, accel = msg.angular_velocity, msg.linear_acceleration
            imu_values.append((gyro.x, gyro.y, gyro.z, accel.x, accel.y, accel.z))
        else:
            for transform in deserialize_message(payload, TFMessage).transforms:
                previous = transforms.setdefault(transform.child_frame_id, transform)
                if previous is transform:
                    continue
                a, b = transform_values(previous), transform_values(transform)
                if (previous.header.frame_id != transform.header.frame_id or
                        not np.allclose(a[:3], b[:3], atol=1e-8, rtol=0) or
                        not np.isclose(abs(a[3:] @ b[3:]), 1.0, atol=1e-8, rtol=0)):
                    raise ValueError(f"Conflicting static TF for {transform.child_frame_id}")
    if imu_frames != {"base_link"} or not np.isfinite(imu_values).all():
        raise ValueError(f"Expected finite Lite3 IMU samples in base_link, got {sorted(imu_frames)}")
    return image_stamps, calibration, imu_stamps, imu_values, transforms


def read_calibration(calibration, transforms):
    projections = []
    for topic, frame in zip(INFO_TOPICS, OPTICAL_FRAMES):
        if topic not in calibration:
            raise ValueError(f"No CameraInfo on {topic}")
        info = calibration[topic]
        p = np.array(info.p).reshape(3, 4)
        if ((info.header.frame_id, info.width, info.height) != (frame, 640, 480) or
                not np.isfinite(p).all() or min(p[0, 0], p[1, 1]) <= 0 or
                not np.allclose(info.d, 0.0, atol=1e-8) or
                not np.allclose(np.reshape(info.r, (3, 3)), np.eye(3), atol=1e-8) or
                not np.allclose(p[2], (0, 0, 1, 0), atol=1e-8)):
            raise ValueError(f"Expected rectified CameraInfo for {frame}")
        projections.append(p)
    left, right = projections
    if (not np.allclose(left[:, :3], right[:, :3], atol=1e-4, rtol=0) or
            not np.allclose(left[:, 3], 0, atol=1e-6) or abs(right[1, 3]) > 1e-4):
        raise ValueError("CameraInfo must describe matching horizontal rectified stereo cameras")
    baseline = -right[0, 3] / right[0, 0]
    if baseline <= 0:
        raise ValueError(f"Invalid stereo baseline: {baseline} m")

    buffer = Buffer()
    for transform in transforms.values():
        transform_values(transform)
        buffer.set_transform_static(transform, "bag")
    try:
        t_imu_left = transform_matrix(buffer.lookup_transform("imu_link", OPTICAL_FRAMES[0], Time()))
        t_left_right = transform_matrix(buffer.lookup_transform(*OPTICAL_FRAMES, Time()))
        t_base_imu = transform_matrix(buffer.lookup_transform("base_link", "imu_link", Time()))
    except TransformException as exc:
        raise ValueError(f"Recorded static TF does not connect the IR and external IMU frames: {exc}") from exc
    if not np.allclose(t_base_imu[:3, :3], np.eye(3), atol=1e-5, rtol=0):
        raise ValueError("Lite3 IMU vectors in base_link must have the same axes as imu_link")
    if (not np.allclose(t_left_right[:3, :3], np.eye(3), atol=1e-4, rtol=0) or
            not np.allclose(t_left_right[:3, 3], (baseline, 0, 0), atol=0.0005, rtol=0)):
        raise ValueError("Stereo CameraInfo baseline disagrees with recorded optical TF")
    return left, baseline, t_imu_left


def write_settings(path, projection, baseline, t_imu_left):
    values = {
        "File.version": "1.0", "Camera.type": "Rectified",
        "Camera1.fx": float(projection[0, 0]), "Camera1.fy": float(projection[1, 1]),
        "Camera1.cx": float(projection[0, 2]), "Camera1.cy": float(projection[1, 2]),
        "Camera.width": 640, "Camera.height": 480, "Camera.fps": 15, "Camera.RGB": 0,
        "Stereo.b": float(baseline), "Stereo.ThDepth": 40.0,
        # Same noise parameters as the existing Lite3 external IMU configuration.
        "IMU.NoiseGyro": 5e-4, "IMU.NoiseAcc": 5e-3, "IMU.GyroWalk": 2e-5,
        "IMU.AccWalk": 1e-3, "IMU.Frequency": 200.0, "IMU.InsertKFsWhenLost": 0,
        "ORBextractor.nFeatures": 2000, "ORBextractor.scaleFactor": 1.2,
        "ORBextractor.nLevels": 8, "ORBextractor.iniThFAST": 20, "ORBextractor.minThFAST": 7,
        "Viewer.KeyFrameSize": 0.05, "Viewer.KeyFrameLineWidth": 1.0, "Viewer.GraphLineWidth": 0.9,
        "Viewer.PointSize": 2.0, "Viewer.CameraSize": 0.08, "Viewer.CameraLineWidth": 3.0,
        "Viewer.ViewpointX": 0.0, "Viewer.ViewpointY": -0.7, "Viewer.ViewpointZ": -1.8,
        "Viewer.ViewpointF": 500.0, "System.SaveAtlasToFile": "lite3_stereo_atlas",
    }
    # OpenCV can read ORB-SLAM3's dotted keys but its YAML writer rejects them.
    with path.open("w") as stream:
        stream.write("%YAML:1.0\n---\n")
        for key, value in values.items():
            stream.write(f"{key}: {json.dumps(value)}\n")
        matrix = ", ".join(f"{value:.12f}" for value in t_imu_left.flat)
        stream.write(f"IMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n"
                     f"   dt: f\n   data: [ {matrix} ]\n")


def select_window(pairs, imu_stamps, offset_ns, start_ns, duration_ns):
    start = pairs[0] + start_ns
    stop = start + duration_ns if duration_ns is not None else pairs[-1]
    selected = [stamp for stamp in pairs if start <= stamp <= stop]
    covered = [stamp for stamp in selected if imu_stamps[0] <= stamp + offset_ns < imu_stamps[-1]]
    if len(covered) < 2:
        raise ValueError("Fewer than two selected stereo pairs have IMU coverage")
    first_imu = bisect_right(imu_stamps, covered[0] + offset_ns) - 1
    last_imu = bisect_right(imu_stamps, covered[-1] + offset_ns)
    # The EuRoC reader needs a sample at/before the first image and one after the last.
    window_imu = imu_stamps[first_imu:last_imu + 1]
    gaps = np.diff(window_imu)
    max_gap = int(gaps.max())
    if max_gap > MAX_IMU_GAP_NS:
        i = int(gaps.argmax())
        raise ValueError(f"IMU gap {max_gap / 1e6:.3f} ms exceeds 50 ms at source ns {window_imu[i]}")
    return covered, first_imu, last_imu, len(selected) - len(covered)


def write_images(bag, output, names):
    directories = {}
    for side, topic in enumerate(IMAGE_TOPICS):
        directory = output / "mav0" / f"cam{side}" / "data"
        directory.mkdir(parents=True)
        directories[topic] = directory
    counts = dict.fromkeys(IMAGE_TOPICS, 0)
    for topic, payload in read_bag(bag, IMAGE_TOPICS):
        image = deserialize_message(payload, Image)
        stamp = stamp_ns(image)
        if stamp not in names:
            continue
        if image.step < image.width or len(image.data) != image.step * image.height:
            raise ValueError(f"Invalid image payload on {topic} at {stamp}")
        pixels = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        path = directories[topic] / f"{names[stamp]}.png"
        if not cv2.imwrite(str(path), pixels[:, :image.width], [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError(f"Cannot write {path}")
        counts[topic] += 1
    if any(count != len(names) for count in counts.values()):
        raise ValueError(f"Image counts changed between scan and export: {counts}")


def export(args):
    bag, output = args.bag.resolve(), args.output.resolve()
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    if (not np.isfinite([args.camera_time_offset, args.start]).all() or args.start < 0 or
            (args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0))):
        raise ValueError("Expected a finite camera offset, nonnegative start and positive duration")
    offset_ns = round(args.camera_time_offset * NS_PER_SECOND)
    image_stamps, calibration, imu_stamps, imu_values, transforms = scan_bag(bag)
    projection, baseline, t_imu_left = read_calibration(calibration, transforms)
    pairs = sorted(set(image_stamps[IMAGE_TOPICS[0]]) & set(image_stamps[IMAGE_TOPICS[1]]))
    if len(pairs) < 2 or len(imu_stamps) < 2:
        raise ValueError("Bag does not contain enough stereo pairs or IMU samples")
    covered, first_imu, last_imu, trimmed = select_window(
        pairs, imu_stamps, offset_ns, round(args.start * NS_PER_SECOND),
        None if args.duration is None else round(args.duration * NS_PER_SECOND))
    # Use one integer epoch for images and IMU to preserve nanosecond precision.
    epoch = imu_stamps[first_imu]
    names = {stamp: stamp + offset_ns - epoch for stamp in covered}
    selected_imu = imu_stamps[first_imu:last_imu + 1]
    imu_data = imu_values[first_imu:last_imu + 1]
    gaps = np.diff(covered)
    imu_gaps = np.diff(selected_imu)
    summary = {
        "bag": str(bag), "image_counts": {topic: len(stamps) for topic, stamps in image_stamps.items()},
        "exact_pairs_in_bag": len(pairs),
        "unpaired_images_in_bag": {topic: len(stamps) - len(pairs) for topic, stamps in image_stamps.items()},
        "pairs_exported": len(covered), "pairs_trimmed_for_imu_coverage": trimmed,
        "imu_samples": len(imu_data), "imu_source_frame": "base_link", "imu_measurement_origin": "imu_link",
        "epoch_source_ns": epoch, "camera_time_offset_ns": offset_ns,
        "max_image_gap_ms": float(gaps.max()) / 1e6, "image_gaps_over_100_ms": int((gaps > 100_000_000).sum()),
        "max_imu_gap_ms": float(imu_gaps.max()) / 1e6,
        "gyro_norm_p95_rad_s": float(np.percentile(np.linalg.norm(np.array(imu_data)[:, :3], axis=1), 95)),
        "baseline_m": float(baseline), "T_imu_link_from_left_optical": t_imu_left.tolist(),
    }

    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".stereo-export-", dir=output.parent) as temporary:
        staging = Path(temporary) / "dataset"
        print(f"Exporting {len(covered)} pairs and {len(imu_data)} IMU samples", flush=True)
        write_images(bag, staging, names)
        (staging / "timestamps.txt").write_text("".join(f"{value}\n" for value in names.values()))
        imu_directory = staging / "mav0" / "imu0"
        imu_directory.mkdir()
        with (imu_directory / "data.csv").open("w", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["#timestamp [ns]", "wx [rad/s]", "wy [rad/s]", "wz [rad/s]",
                             "ax [m/s^2]", "ay [m/s^2]", "az [m/s^2]"])
            for stamp, values in zip(selected_imu, imu_data):
                writer.writerow([stamp - epoch, *values])
        write_settings(staging / "lite3_stereo_inertial.yaml", projection, baseline, t_imu_left)
        (staging / "export_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if output.exists():
            raise ValueError(f"Output already exists: {output}")
        staging.rename(output)

    print(f"Output: {output}")
    print(f"Maximum stereo source gap: {summary['max_image_gap_ms']:.3f} ms")
    print(f"Maximum IMU source gap: {summary['max_imu_gap_ms']:.3f} ms")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path, help="New dataset directory")
    parser.add_argument("--camera-time-offset", type=float, default=0.0,
                        help="Seconds added to both image stamps. The IMU timeline is unchanged.")
    parser.add_argument("--start", type=float, default=0.0,
                        help="Seconds from the first complete stereo pair")
    parser.add_argument("--duration", type=float, help="Length of the export window in seconds")
    args = parser.parse_args()
    try:
        export(args)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Export failed: {exc}\n")


if __name__ == "__main__":
    main()
