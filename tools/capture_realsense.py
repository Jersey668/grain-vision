"""Capture D435i frames to .npz without ROS (Windows or Ubuntu).

    pip install pyrealsense2
    python tools/capture_realsense.py --out captures/2026-11-28 --name pile

Each capture: median of several filtered depth frames (official librealsense
spatial + temporal filters), the colour image, intrinsics and the mean
accelerometer reading (gives "up" for tripod shots), plus a preview PNG.
Press Enter to capture, type q + Enter to quit.
"""
from __future__ import annotations

import argparse
import sys
from collections import deque
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from grain_vision.core.geometry import median_depth  # noqa: E402
from grain_vision.core.io import save_frame  # noqa: E402

try:
    import pyrealsense2 as rs
except ImportError:  # pragma: no cover
    raise SystemExit('需要 pyrealsense2：pip install pyrealsense2')

PRESETS = {'high_accuracy': 'high_accuracy', 'default': 'default', 'high_density': 'high_density'}


def start(imu: bool):
    pipeline, config = rs.pipeline(), rs.config()
    config.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    if imu:
        config.enable_stream(rs.stream.accel)
    return pipeline, pipeline.start(config)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='captures', help='output folder')
    ap.add_argument('--name', default='scene', help='file name prefix')
    ap.add_argument('--frames', type=int, default=8, help='filtered frames per capture (median of the last half)')
    ap.add_argument('--warmup', type=int, default=30, help='frames to discard for auto-exposure')
    ap.add_argument('--preset', choices=[*PRESETS, 'none'], default='high_accuracy')
    ap.add_argument('--no-imu', action='store_true', help='do not stream the accelerometer')
    ap.add_argument('--note', default='', help='free text stored in the file (scene description)')
    args = ap.parse_args()

    imu = not args.no_imu
    try:
        pipeline, profile = start(imu)
    except RuntimeError as exc:
        if not imu:
            raise
        print(f'带 IMU 启动失败（{exc}），改为不带 IMU')
        imu = False
        pipeline, profile = start(False)

    device = profile.get_device()
    sensor = device.first_depth_sensor()
    scale = sensor.get_depth_scale()
    if args.preset != 'none' and sensor.supports(rs.option.visual_preset):
        sensor.set_option(rs.option.visual_preset, int(getattr(rs.rs400_visual_preset, PRESETS[args.preset])))
    depth_intr = profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
    color_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    info = {'serial': device.get_info(rs.camera_info.serial_number),
            'firmware': device.get_info(rs.camera_info.firmware_version),
            'usb': device.get_info(rs.camera_info.usb_type_descriptor)
            if device.supports(rs.camera_info.usb_type_descriptor) else '',
            'preset': args.preset, 'depth_scale': scale}
    print(f"D435i {info['serial']} 固件 {info['firmware']} USB {info['usb']}")
    if info['usb'] and not info['usb'].startswith('3'):
        print('警告：不是 USB 3 连接，深度质量和帧率会受限')

    accel = deque(maxlen=300)

    def grab():
        frames = pipeline.wait_for_frames()
        motion = frames.first_or_default(rs.stream.accel) if imu else None
        if motion:
            m = motion.as_motion_frame().get_motion_data()
            accel.append((m.x, m.y, m.z))
        return frames.get_depth_frame(), frames.get_color_frame()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    try:
        for _ in range(args.warmup):
            grab()
        index = len(list(out.glob(f'{args.name}_*.npz')))
        while True:
            if input(f'[{args.name}_{index:03d}] 回车拍摄，q 退出：').strip().lower() == 'q':
                break
            spatial, temporal = rs.spatial_filter(), rs.temporal_filter()
            depths, color = [], None
            for _ in range(max(1, args.frames)):
                depth_frame, color_frame = grab()
                if not depth_frame:
                    continue
                filtered = temporal.process(spatial.process(depth_frame))
                depths.append(np.asanyarray(filtered.get_data()).astype(np.float32) * scale)
                if color_frame:
                    color = np.asanyarray(color_frame.get_data()).copy()
            if not depths:
                print('没有拿到深度帧')
                continue
            depth = np.nan_to_num(median_depth(depths[len(depths) // 2:]), nan=0.0)
            mean_accel = np.mean(accel, axis=0) if accel else None
            path = save_frame(
                out / f'{args.name}_{index:03d}.npz', depth,
                (depth_intr.fx, depth_intr.fy, depth_intr.ppx, depth_intr.ppy), accel=mean_accel,
                color=color, color_intrinsics=(color_intr.fx, color_intr.fy, color_intr.ppx, color_intr.ppy),
                meta={**info, 'note': args.note})
            vis = cv2.applyColorMap(cv2.convertScaleAbs(depth, alpha=255 / 3.0), cv2.COLORMAP_JET)
            if color is not None:
                vis = np.hstack([cv2.resize(color, (vis.shape[1], vis.shape[0])), vis])
            cv2.imwrite(str(path.with_suffix('.png')), vis)
            valid = float(np.mean(depth > 0))
            print(f'已保存 {path}（有效深度 {valid:.0%}，加速度计 {"有" if mean_accel is not None else "无"}）')
            index += 1
    finally:
        pipeline.stop()


if __name__ == '__main__':
    main()
