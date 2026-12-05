#!/usr/bin/env python3
"""Headless MuJoCo synthetic photogrammetry capture pipeline for Motion-Core.

Generates N Fibonacci sphere poses (optionally validating each axis.move through
the C++ high_detail_3d_scanner --rpc-stdio planner), steps MuJoCo physics,
renders virtual RGB images from scanner_cam, and exports matching COLMAP,
MeshLab (.ply), RealityCapture, JSON, and a 4x4 montage preview.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image

_THIS_DIR = pathlib.Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[1]
sys.path.insert(0, str(_THIS_DIR))
sys.path.insert(0, str(_REPO_ROOT / 'host-sdk' / 'python'))

import scanner_model
from motion_client.pose_exporter import PoseExporter
from motion_client.scanner import generate_fibonacci_sphere_poses


def _rotmat_to_quat_wxyz(r: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(r[0, 0] + r[1, 1] + r[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return (
            0.25 * s,
            float(r[2, 1] - r[1, 2]) / s,
            float(r[0, 2] - r[2, 0]) / s,
            float(r[1, 0] - r[0, 1]) / s,
        )
    if r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + float(r[0, 0] - r[1, 1] - r[2, 2]))
        return (
            float(r[2, 1] - r[1, 2]) / s,
            0.25 * s,
            float(r[0, 1] + r[1, 0]) / s,
            float(r[0, 2] + r[2, 0]) / s,
        )
    if r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + float(r[1, 1] - r[0, 0] - r[2, 2]))
        return (
            float(r[0, 2] - r[2, 0]) / s,
            float(r[0, 1] + r[1, 0]) / s,
            0.25 * s,
            float(r[1, 2] + r[2, 1]) / s,
        )
    s = 2.0 * math.sqrt(1.0 + float(r[2, 2] - r[0, 0] - r[1, 1]))
    return (
        float(r[1, 0] - r[0, 1]) / s,
        float(r[0, 2] + r[2, 0]) / s,
        float(r[1, 2] + r[2, 1]) / s,
        0.25 * s,
    )


class CppPlannerVerifier:
    """Optional bridge to validate moves against high_detail_3d_scanner.exe --rpc-stdio."""

    def __init__(self, exe_path: pathlib.Path):
        self.proc = subprocess.Popen(
            [str(exe_path), '--rpc-stdio'],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.req_id = 0

    def move(self, az: float, el: float, fz: float) -> dict:
        self.req_id += 1
        req = {
            'jsonrpc': '2.0',
            'id': self.req_id,
            'method': 'axis.move',
            'params': {'axes': {'A': az, 'B': el, 'Z': fz}, 'profile': 'scurve'},
        }
        assert self.proc.stdin is not None and self.proc.stdout is not None
        self.proc.stdin.write(json.dumps(req) + '\n')
        self.proc.stdin.flush()
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError('C++ RPC process exited unexpectedly')
            msg = json.loads(line)
            if msg.get('id') == self.req_id:
                if 'error' in msg:
                    raise RuntimeError(f"C++ MotionPlanner rejected pose: {msg['error']}")
                return msg.get('result', {})

    def close(self) -> None:
        if self.proc.stdin:
            self.proc.stdin.close()
        self.proc.wait(timeout=5)


def run_synthetic_scan(
    n_poses: int,
    width: int,
    height: int,
    out_dir: pathlib.Path,
    use_cpp_rpc: bool = False,
) -> dict:
    params = scanner_model.ScannerSimParams(
        scan_radius_m=0.15,
        fovy_deg=45.0,
        loose_object=False,
        offwidth=max(1280, width),
        offheight=max(720, height),
    )
    spec = scanner_model.build_scanner_spec(params)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cpp_verifier = None
    if use_cpp_rpc:
        exe_path = _REPO_ROOT / 'build' / 'apps' / 'high-detail-3d-scanner' / 'high_detail_3d_scanner.exe'
        if not exe_path.exists():
            raise FileNotFoundError(f'Missing C++ binary at {exe_path}; build with CMake first.')
        cpp_verifier = CppPlannerVerifier(exe_path)

    poses = generate_fibonacci_sphere_poses(
        n_poses=n_poses,
        elevation_min_deg=10.0,
        elevation_max_deg=80.0,
        focus_z_mm=0.0,
    )

    images_dir = out_dir / 'images'
    colmap_dir = out_dir / 'colmap'
    images_dir.mkdir(parents=True, exist_ok=True)
    colmap_dir.mkdir(parents=True, exist_ok=True)

    act_a = model.actuator('act_azimuth').id
    act_b = model.actuator('act_elevation').id
    act_z = model.actuator('act_focus_z').id
    cam_id = model.camera('scanner_cam').id
    obj_body_id = model.body('target_object').id
    dt = float(model.opt.timestep)

    exporter = PoseExporter(default_radius_m=params.scan_radius_m)
    colmap_records = []
    preview_thumbs = []
    preview_stride = max(1, len(poses) // 16)

    pixel_means = []
    try:
        with mujoco.Renderer(model, height=height, width=width) as renderer:
            for idx, pose in enumerate(poses):
                az = float(pose['azimuth_deg'])
                el = float(pose['elevation_deg'])
                fz = float(pose['focus_z_mm'])

                if cpp_verifier is not None:
                    cpp_verifier.move(az, el, fz)

                data.ctrl[act_a] = -math.radians(az)
                data.ctrl[act_b] = math.radians(el)
                data.ctrl[act_z] = fz / 1000.0

                # Step physics until settled (up to 2.0 s) + 100 ms damping
                for _ in range(1000):
                    mujoco.mj_step(model, data)
                    cur_az, cur_el, cur_fz = scanner_model.get_scanner_pose_deg(model, data)
                    if abs(cur_az - az) < 0.25 and abs(cur_el - el) < 0.25 and abs(cur_fz - fz) < 0.1:
                        break
                for _ in range(int(0.10 / dt)):
                    mujoco.mj_step(model, data)

                renderer.update_scene(data, camera='scanner_cam')
                rgb = renderer.render().copy()
                pixel_means.append(float(rgb.mean()))

                frame_id = idx + 1
                image_name = f'frame_{frame_id:04d}.jpg'
                Image.fromarray(rgb).save(images_dir / image_name, quality=92)

                if idx % preview_stride == 0 and len(preview_thumbs) < 16:
                    preview_thumbs.append(Image.fromarray(rgb).resize((width // 2, height // 2)))

                # Extract exact ground-truth extrinsics in target object frame
                c_w = data.cam_xpos[cam_id].copy()
                r_cam_gl_w = data.cam_xmat[cam_id].reshape(3, 3).copy()
                p_obj_w = data.xpos[obj_body_id].copy()
                r_obj_w = data.xmat[obj_body_id].reshape(3, 3).copy()
                obj_center_w = p_obj_w + r_obj_w @ np.array([0.0, 0.0, scanner_model.TARGET_CENTER_Z - scanner_model.PLATTER_TOP_Z])

                c_obj = r_obj_w.T @ (c_w - obj_center_w)
                # Convert OpenGL camera (+X right, +Y up, -Z forward) -> COLMAP (+X right, +Y down, +Z forward)
                r_cam_colmap_w = np.column_stack([r_cam_gl_w[:, 0], -r_cam_gl_w[:, 1], -r_cam_gl_w[:, 2]])
                r_cw = (r_obj_w.T @ r_cam_colmap_w).T
                t_cw = -r_cw @ c_obj
                qw, qx, qy, qz = _rotmat_to_quat_wxyz(r_cw)
                colmap_records.append((frame_id, qw, qx, qy, qz, float(t_cw[0]), float(t_cw[1]), float(t_cw[2]), image_name))

                exporter.add_pose({
                    'frame_id': frame_id,
                    'image_file': image_name,
                    'pose': {'azimuth_deg': az, 'elevation_deg': el, 'focus_z_mm': fz},
                    'motor_steps_abs': {
                        'A': int(round(az * (200.0 * 16.0 * 4.0 / 360.0))),
                        'B': int(round(el * (200.0 * 16.0 * 4.0 / 360.0))),
                        'Z': int(round(fz * (200.0 * 16.0 / 8.0))),
                    },
                    'motor_pos_calibrated': {'A_deg': az, 'B_deg': el, 'Z_mm': fz},
                })
    finally:
        if cpp_verifier is not None:
            cpp_verifier.close()

    # Export PoseExporter formats + exact rendered camera intrinsics/extrinsics for COLMAP
    exporter.export_json(str(out_dir / 'poses.json'))
    exporter.export_meshlab_ply(str(out_dir / 'camera_frustums.ply'))
    exporter.export_reality_capture(str(out_dir / 'rc_poses.csv'))

    focal_px = (height * 0.5) / math.tan(math.radians(params.fovy_deg) * 0.5)
    with open(colmap_dir / 'cameras.txt', 'w', encoding='utf-8') as f:
        f.write('# Camera list with one line of data per camera:\n')
        f.write('#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n')
        f.write(f'1 PINHOLE {width} {height} {focal_px:.4f} {focal_px:.4f} {width * 0.5:.4f} {height * 0.5:.4f}\n')

    with open(colmap_dir / 'images.txt', 'w', encoding='utf-8') as f:
        f.write('# Image list with two lines of data per image:\n')
        f.write('#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n')
        f.write('#   POINTS2D[] as (X, Y, POINT3D_ID)\n')
        for fid, qw, qx, qy, qz, tx, ty, tz, img_name in colmap_records:
            f.write(f'{fid} {qw:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {tx:.6f} {ty:.6f} {tz:.6f} 1 {img_name}\n\n')

    # Save 4x4 montage preview
    if preview_thumbs:
        tw, th = preview_thumbs[0].size
        grid = Image.new('RGB', (tw * 4, th * 4), (15, 20, 30))
        for i, im in enumerate(preview_thumbs[:16]):
            grid.paste(im, ((i % 4) * tw, (i // 4) * th))
        grid.save(out_dir / 'preview_grid.jpg', quality=90)

    return {
        'poses': len(poses),
        'images_dir': str(images_dir),
        'out_dir': str(out_dir),
        'mean_brightness': float(np.mean(pixel_means)) if pixel_means else 0.0,
        'cpp_rpc_verified': use_cpp_rpc,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Run headless MuJoCo 3D scanner photogrammetry simulation.')
    parser.add_argument('--poses', type=int, default=56, help='Number of Fibonacci sphere viewpoints (default: 56)')
    parser.add_argument('--width', type=int, default=640, help='Image width in px (default: 640)')
    parser.add_argument('--height', type=int, default=480, help='Image height in px (default: 480)')
    parser.add_argument('--out-dir', default='build/mujoco_scan_demo', help='Output directory')
    parser.add_argument('--use-cpp-rpc', action='store_true', help='Verify poses via high_detail_3d_scanner.exe --rpc-stdio')
    args = parser.parse_args()

    out_path = pathlib.Path(args.out_dir)
    if not out_path.is_absolute():
        out_path = _REPO_ROOT / out_path

    summary = run_synthetic_scan(
        n_poses=args.poses,
        width=args.width,
        height=args.height,
        out_dir=out_path,
        use_cpp_rpc=args.use_cpp_rpc,
    )
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
