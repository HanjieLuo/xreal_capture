#!/usr/bin/env python3
"""将 XREAL Air 2 Ultra 单眼录制导出为 my_slam AutoSync2 的三个输入文件。

    conda activate cv
    python scripts/convert_to_autosync2.py /path/to/session --eye left --output /path/to/new_output

依赖 NumPy、SciPy、OpenCV、带 libx264 的 ffmpeg 以及 ffprobe。
输出为去畸变针孔视频、设备纳秒时间的 sensor_data.csv 和配套 config.json。
编码时临时保存所选眼的针孔 PGM，需要约等于该眼原始 PGM 的可用空间。
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


HEADER = ("type,index,timestamp[ns],acclx[m/s²]/exposure[ns],"
          "accl-y[m/s²]/rolling_shutter_skew[ns],accl.z[m/s²],"
          "gyrox[radian/s],gyro-y[radian/s],gyro.z[radian/s]").split(",")
IMU_COLUMNS = ("ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s")
PHASES = {"start": 0.0, "middle": 0.5, "end": 1.0}
OFFSET_VIDEO_IMU_NS = -1_117_089  # EIS adds this calibrated offset to raw IMU timestamps.


@dataclass
class Frame:
    timestamp_device_ns: int
    exposure_duration_ns: int
    path: Path


def imu_samples(path, skipped=None):
    """按原始精度输出 SI 分量，重复时刻仅保留第一条观测。"""
    previous = -1
    with path.open(newline="") as stream:
        rows = csv.DictReader(stream)
        for row in rows:
            ts = int(row["timestamp_device_ns"])
            values = [row[key] for key in IMU_COLUMNS]
            if ts < 0 or ts < previous or not all(math.isfinite(float(v)) for v in values):
                raise ValueError(f"{path}:{rows.line_num} IMU 时间倒退或读数无效")
            if ts == previous:
                if skipped is not None:
                    skipped["重复时间的 IMU 样本"] += 1
                continue
            yield ts, values
            previous = ts


def read_frames(session, eye, phase, imu_start, imu_end, skipped):
    frames = []
    previous = -1
    previous_mid = -1
    with (session / "frames.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            if int(row["eye"]) != eye:
                continue
            ts = int(row["timestamp_device_ns"])
            if ts < 0 or ts < previous:
                raise ValueError(f"cam{eye} 的设备时间倒退或无效：{ts}")
            previous = ts
            exposure = int(row["exposure_duration_ns"])
            if exposure == -1:
                skipped["缺少曝光读数的图像"] += 1
                continue
            if not 0 < exposure <= 0xffffffff:
                raise ValueError(f"{row['filename']} 的曝光时长无效：{exposure} ns")
            # Match EIS std::llround for odd integer durations.
            half = (exposure + 1) // 2
            mid = ts + {"start": half, "middle": 0, "end": -half}[phase]
            if min(ts, mid) < imu_start or max(ts, mid) > imu_end:
                skipped["超出 IMU 覆盖的图像"] += 1
                continue
            if frames and ts == frames[-1].timestamp_device_ns:
                skipped["同眼时间重复的图像"] += 1
                continue
            if mid <= previous_mid:
                raise ValueError(f"{row['filename']} 按 {phase} 换算后的曝光中点未递增")
            filename = Path(row["filename"])
            if filename.parent != Path(f"cam{eye}"):
                raise ValueError(f"cam{eye} 的图像路径与眼别不符：{filename}")
            frames.append(Frame(ts, exposure, session / filename))
            previous_mid = mid
    if len(frames) < 2:
        raise ValueError(f"cam{eye} 仅有 {len(frames)} 张可用帧；跳过原因 {dict(skipped)}")
    return frames


def vector(camera, key, length):
    values = np.asarray(camera[key], dtype=np.float64)
    if values.shape != (length,) or not np.isfinite(values).all():
        raise ValueError(f"原厂字段 {key} 应含 {length} 个有限数值")
    return values


def pinhole_maps(camera):
    """每个输出针孔像素对应一条射线，用完整 Fisheye624 正向投影回源 PGM。"""
    fx, fy = vector(camera, "fc", 2)
    cx, cy = vector(camera, "cc", 2)
    width, height = camera["resolution"]
    if fx <= 0 or fy <= 0 or width <= 0 or height <= 0:
        raise ValueError("无效的焦距或图像尺寸")
    kc = vector(camera, "kc", 12)
    v, u = np.indices((height, width), dtype=np.float64)
    x, y = (u - cx) / fx, (v - cy) / fy
    r = np.hypot(x, y)
    theta = np.arctan(r)
    radial = np.polynomial.polynomial.polyval(theta**2, [1, *kc[:6]])
    scale = np.divide(theta * radial, r, out=np.ones_like(r), where=r > 0)
    x, y = x * scale, y * scale
    r2 = x*x + y*y
    # FisheyeRadTanThinPrism (Fisheye624): six radial terms in theta,
    # then tangential and thin-prism terms on the radially distorted plane.
    p0, p1, s0, s1, s2, s3 = kc[6:]
    tangential = 1 + 2 * (p0*x + p1*y)
    map_x = fx * (x*tangential + r2*(p0 + s0 + s1*r2)) + cx
    map_y = fy * (y*tangential + r2*(p1 + s2 + s3*r2)) + cy
    return cv2.convertMaps(map_x.astype("float32"), map_y.astype("float32"), cv2.CV_16SC2)


def read_calibration(session, eye):
    factory = json.loads((session / "factory_calibration.json").read_text())
    device = dict(line.split(" = ", 1) for line in (session / "device.txt").read_text().splitlines()
                  if " = " in line)
    if device.get("Product") != "XREAL Air 2 Ultra" or device.get("PGM orientation") != (
            "Upright, factory pixel axes: cam0=device_1, cam1=device_2"):
        raise ValueError("device.txt 中的型号或 PGM 坐标系不符合 Air 2 Ultra 原厂像素约定")
    if factory.get("FSN") and device.get("Glasses ID") != factory["FSN"]:
        raise ValueError("factory_calibration.json 的 FSN 与 device.txt 的 Glasses ID 不一致")
    camera = factory["SLAM_camera"][f"device_{eye + 1}"]
    if camera["camera_model"] != "fisheye624" or camera["rolling_shutter_time"] != 0:
        raise ValueError("本转换支持 fisheye624 和原厂零行间时差的相机")
    return camera, device


def make_config(camera, device, eye, phase, imu_fps, video_fps):
    fx, fy = camera["fc"]
    cx, cy = camera["cc"]
    # imu_q_cam is camera -> factory IMU in JPL. Switching to Hamilton and
    # inverting the direction cancel the two conjugations (still XYZW here).
    camera_from_factory = Rotation.from_quat(vector(camera, "imu_q_cam", 4))
    # Raw HID -> factory IMU, checked against both eyes' visual rotations.
    factory_from_hid = Rotation.from_matrix([[-1, 0, 0], [0, 0, -1], [0, -1, 0]])
    x, y, z, w = (camera_from_factory * factory_from_hid).as_quat()
    return {
        "metadata": {"profile_name": f"XREAL cam{eye} AutoSync2",
                     "target_hardware": device["Product"], "version": "1.0", "schema_version": "1.8",
                     "description": f"cam{eye}, factory device_{eye + 1}, {device.get('Glasses ID', '')}. "
                                    "Fisheye624 remapped to a pinhole with the same optical axes."},
        "K": [fx, 0, cx, 0, fy, cy, 0, 0, 1], "D": [0, 0, 0, 0, 0], "camera_model": "RADIAL",
        "size_input": camera["resolution"], "size_output": camera["resolution"],
        "fps_imu_input": imu_fps, "fps_video_input": video_fps, "fps_video_output": video_fps,
        "offset_video_imu": OFFSET_VIDEO_IMU_NS, "readout_time": 0.0,
        "#timing": "Raw device timestamps in ns. Calibrated frame marker: exposure start. "
                   f"Selected exposure phase: {phase}. All pixels expose together (zero scan skew).",
        "rs_scan_direction": 1, "video_timestamp_scan_position": 0.0,
        "video_timestamp_exposure_phase": PHASES[phase],
        "#quat_cv_imu": "Hamilton WXYZ, raw HID -> factory IMU (-x,-z,-y) -> selected upright camera.",
        "quat_cv_imu": [w, x, y, z], "quat_device_imu": [1, 0, 0, 0],
        "#defaults": "Device basis is a placeholder. EIS tuning uses reference settings.",
        "enable_dim_ratio": True, "dim_ratio": 1.0, "accl_cutoff_freq": 0.00562697697,
        "smoothing_method": "Default", "smoothness": 0.8, "adapt_zoom_window": 0, "zoom_limit": 1.0,
        "zoom_limit_iterative": 20, "zoom_limit_avg_rad_diff_threshold": 0.0001,
        "zoom_damping_kp": 5, "zoom_damping_min_step": 0.75, "zoom_damping_max_step": 1.0,
        "zoom_damping_stubborn_iters": 5, "zoom_damping_deadzone": 0.001,
        "zoom_damping_spread_max": 120, "zoom_damping_spread_min": 30, "zoom_damping_overshoot_full": 0.02,
        "num_edge_points": 9, "num_iterative": 2, "num_interpolate_points": 7, "is_horizon_lock": False,
        "decoder_name": "h264", "encoder_name": "auto", "bitrate_factor": 0.01,
        "color_range": "AVCOL_RANGE_MPEG", "colorspace": "AVCOL_SPC_BT709",
        "color_primaries": "AVCOL_PRI_BT709", "color_trc": "AVCOL_TRC_BT709",
        "enable_post_process": False, "post_process_contrast": 1.05, "post_process_sharpness": 0.3,
        "post_process_denoise_threshold_a": 0.05, "post_process_denoise_threshold_b": 0.08,
        "post_process_denoise_frame_count": 5, "post_process_denoise_sigma": 100,
        "enable_6dof": False, "virtual_depth": 0.65, "debug_mode": False, "debug_fov_scale": 0.5,
    }


def write_sensor_csv(path, frames, imu_path):
    index = 0
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(HEADER)
        for ts, values in imu_samples(imu_path):
            while index < len(frames) and frames[index].timestamp_device_ns <= ts:
                frame = frames[index]
                index += 1
                writer.writerow(("I", index, frame.timestamp_device_ns, frame.exposure_duration_ns, 0, 0, 0, 0, 0))
            writer.writerow(("G", index, ts, *values))
    if index != len(frames):
        raise ValueError("IMU 未覆盖全部相机帧")


def write_video(path, frames, camera, fps, scratch):
    maps = pinhole_maps(camera)
    # ffconcat's duration unit is microseconds. Floor *absolute relative*
    # times before differencing so rounding never accumulates over the session.
    pts_us = [(f.timestamp_device_ns - frames[0].timestamp_device_ns) // 1000 for f in frames]
    manifest = scratch / "frames.ffconcat"
    with manifest.open("w") as stream:
        stream.write("ffconcat version 1.0\n")
        for i, frame in enumerate(frames):
            src = cv2.imread(str(frame.path), cv2.IMREAD_UNCHANGED)
            if src is None or src.dtype != np.uint8 or src.shape != tuple(reversed(camera["resolution"])):
                raise ValueError(f"无法读取与原厂分辨率一致的 8 位单通道 PGM：{frame.path}")
            name = f"{i}.pgm"
            if not cv2.imwrite(str(scratch / name), cv2.remap(src, *maps, cv2.INTER_LINEAR)):
                raise OSError(f"写入临时图像失败：{name}")
            stream.write(f"file {name}\noption framerate 1000000\n")
            if i + 1 < len(frames):
                delta = pts_us[i + 1] - pts_us[i]
                if delta < 1:
                    raise ValueError("相邻图像的设备时间差不足 1 µs")
                stream.write(f"duration {delta}us\n")

    subprocess.run([
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-f", "concat", "-safe", "0", "-i", str(manifest),
        "-c:v", "libx264", "-crf", "12", "-pix_fmt", "yuv420p", "-bf", "0", "-g", "30",
        "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv",
        "-fps_mode", "passthrough", "-enc_time_base", "1:1000000",
        # The µs time base sets PTS precision. Give x264 the actual rate
        # for H.264 level selection, and the final MP4 sample a frame duration.
        "-x264-params", f"fps={round(fps * 1000)}/1000",
        "-bsf:v", f"setts=duration=if(eq(N\\,{len(frames)-1})\\,{round(1e6/fps)}\\,DURATION)",
        "-video_track_timescale", "1000000", str(path),
    ], check=True)
    pts = subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "packet=pts",
        "-of", "csv=p=0", str(path),
    ], text=True)
    if [int(v) for v in pts.splitlines()] != pts_us:
        raise ValueError("MP4 的帧数或 PTS 与相机设备时间不符")


def convert(session, output, eye, phase):
    if output.exists():
        raise ValueError(f"输出目录已存在：{output}；请用 --output 指定新目录")
    camera, device = read_calibration(session, eye)
    imu_path = session / "imu.csv"
    skipped = Counter()
    imu_count = 0
    for imu_count, (imu_end, _) in enumerate(imu_samples(imu_path, skipped), start=1):
        if imu_count == 1:
            imu_start = imu_end
    if imu_count < 3:
        raise ValueError("AutoSync2 至少需要 3 条 IMU 样本")
    frames = read_frames(session, eye, phase, imu_start + OFFSET_VIDEO_IMU_NS,
                         imu_end + OFFSET_VIDEO_IMU_NS, skipped)
    imu_fps = (imu_count - 1) * 1e9 / (imu_end - imu_start)
    video_duration_ns = frames[-1].timestamp_device_ns - frames[0].timestamp_device_ns
    video_fps = (len(frames) - 1) * 1e9 / video_duration_ns
    config = make_config(camera, device, eye, phase, imu_fps, video_fps)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        scratch = Path(temp)
        staged = scratch / "export"
        staged.mkdir()
        write_sensor_csv(staged / "sensor_data.csv", frames, imu_path)
        write_video(staged / "video.mp4", frames, camera, video_fps, scratch)
        (staged / "config.json").write_text(json.dumps(config, indent=2, allow_nan=False) + "\n")
        staged.rename(output)
    print(f"{output}\ncam{eye}: {len(frames)} 帧 ({video_fps:.3f} Hz)，IMU: {imu_count} 条 ({imu_fps:.3f} Hz)")
    print(f"帧标记的曝光相位 {phase}（{PHASES[phase]:g}），IMU 初始偏移 {OFFSET_VIDEO_IMU_NS} ns")
    for reason, count in skipped.items():
        print(f"已跳过{reason}：{count}")
    if video_duration_ns < 9_000_000_000:
        print(f"图像覆盖 {video_duration_ns * 1e-9:.3f} 秒。当前 AutoSync2 默认求解至少需要 3 段互不重叠的 3 秒运动。")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("session", type=Path, help="xreal_capture 会话目录")
    parser.add_argument("--eye", choices=("left", "right"), default="left", help="left=cam0，right=cam1（默认 left）")
    parser.add_argument("--output", "-o", type=Path, help="新的输出目录，默认为 <会话目录>-autosync2/<眼别>")
    parser.add_argument("--exposure-phase", choices=PHASES, default="start",
                        help="设备帧标记的曝光相位，默认按 XREAL 标定取 start（整帧开始曝光）")
    args = parser.parse_args()
    session = args.session.resolve()
    output = args.output or session.parent / (session.name + "-autosync2") / args.eye
    try:
        convert(session, output.resolve(), int(args.eye == "right"), args.exposure_phase)
    except (OSError, ValueError, KeyError, cv2.error, subprocess.CalledProcessError) as error:
        sys.exit(f"转换失败：{error}")


if __name__ == "__main__":
    main()
