"""Prepare a rectified Lite3 ORB export for the Jazzy AirSLAM dataset reader."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import yaml


def prepare(source, output, upstream):
    info = json.loads((source / "export_summary.json").read_text())
    settings = cv2.FileStorage(str(source / "lite3_stereo_inertial.yaml"), cv2.FILE_STORAGE_READ)
    if settings.getNode("Camera.type").string() != "Rectified":
        raise ValueError("Expected a rectified stereo export")
    param = lambda name: settings.getNode(name).real()
    baseline = info["baseline_m"]
    epoch = info["epoch_source_ns"]
    T = np.array(info["T_imu_link_from_left_optical"])
    offset = np.eye(4)
    offset[0, 3] = baseline
    intrinsics = [param("Camera1." + k) for k in ("fx", "fy", "cx", "cy")]
    width, height = (int(param("Camera." + k)) for k in ("width", "height"))
    camera = dict(image_height=height, image_width=width, use_imu=1, distortion_type=0,
                  rate_hz=param("IMU.Frequency"), depth_lower_thr=0.1, depth_upper_thr=10.0,
                  max_y_diff=1, g_value=9.81)
    for name, pose in [("cam0", T), ("cam1", T @ offset)]:
        camera[name] = dict(intrinsics=intrinsics, distortion_coeffs=[0.0]*5,
                            T_type=0, T=pose.tolist())
    for name, key in [("gyroscope_noise_density","NoiseGyro"), ("gyroscope_random_walk","GyroWalk"),
                      ("accelerometer_noise_density","NoiseAcc"), ("accelerometer_random_walk","AccWalk")]:
        camera[name] = param("IMU." + key)
    settings.release()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(output)
    with TemporaryDirectory(dir=output.parent) as temp:
        stage = Path(temp) / "dataset"
        stage.mkdir()
        (stage / "camera.yaml").write_text(yaml.safe_dump(camera))
        for name, base in [("vo","visual_odometry/vo_euroc"), ("mr","map_refinement/mr_euroc")]:
            cfg = yaml.safe_load((upstream / "configs" / (base + ".yaml")).read_text())
            cfg["point_matcher"].update(image_width=width, image_height=height)
            (stage / (name + ".yaml")).write_text(yaml.safe_dump(cfg))
        stamps = [int(t) for t in (source / "timestamps.txt").read_text().splitlines()]
        if not stamps or any(a >= b for a,b in zip(stamps,stamps[1:])):
            raise ValueError("Image stamps must increase")
        for cam in ("cam0","cam1"):
            folder = Path(cam) / "data"
            (stage / folder).mkdir(parents=True)
            for t in stamps:
                image = source / "mav0" / folder / f"{t}.png"
                if not image.is_file() or len(str(epoch+t)) != 19:
                    raise ValueError(f"Invalid image or source stamp: {image}")
                (stage / folder / f"{epoch+t}.png").symlink_to(image.resolve())
        (stage / "imu0").mkdir()
        prev = None
        with (source / "mav0/imu0/data.csv").open() as raw, (stage / "imu0/data.csv").open("w") as dest:
            dest.write(next(raw))
            for line in raw:
                stamp, values = line.split(",", 1)
                t = int(stamp)
                if prev is None:
                    first = t
                elif t <= prev:
                    raise ValueError("IMU stamps must increase")
                dest.write(f"{epoch+t},{values}")
                prev = t
        if prev is None or first > stamps[0] or prev < stamps[-1]:
            raise ValueError("IMU does not cover the image interval")
        stage.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source","output","upstream"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    prepare(args.source, args.output, args.upstream)
