#!/usr/bin/env python3
"""Headless MuJoCo synthetic photogrammetry capture pipeline for Motion-Core.

Generates N Fibonacci sphere poses (optionally validating each axis.move through
the C++ high_detail_3d_scanner --rpc-stdio planner), steps MuJoCo physics,
renders virtual RGB images from scanner_cam, and exports matching COLMAP,
MeshLab (.ply), RealityCapture, JSON, and a 4x4 montage preview.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
import pathlib
import queue
import subprocess
import sys
import threading
import time
from typing import TYPE_CHECKING, Sequence

if TYPE_CHECKING:
    import numpy as np

_THIS_DIR = pathlib.Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[1]
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))
if str(_REPO_ROOT / 'host-sdk' / 'python') not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / 'host-sdk' / 'python'))

from kinematics_utils import shortest_angle_diff_deg
from motion_client.pose_exporter import PoseExporter
from motion_client.scanner import DEFAULT_SCANNER_KINEMATICS, generate_fibonacci_sphere_poses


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


def resolve_scanner_binary(
    explicit_path: str | pathlib.Path | None = None,
    platform: str | None = None,
    repo_root: pathlib.Path | None = None,
) -> pathlib.Path:
    """Resolve the C++ scanner binary path across Windows, Linux, and macOS."""
    if explicit_path is not None and str(explicit_path).strip():
        return pathlib.Path(explicit_path)

    env_path = os.environ.get('MOTION_CORE_SCANNER_BIN', '').strip()
    if env_path:
        return pathlib.Path(env_path)

    root = repo_root if repo_root is not None else _REPO_ROOT
    plat = platform if platform is not None else sys.platform
    exe_name = 'high_detail_3d_scanner.exe' if plat == 'win32' else 'high_detail_3d_scanner'
    base_dir = root / 'build' / 'apps' / 'high-detail-3d-scanner'

    candidates = [
        base_dir / exe_name,
        base_dir / 'Release' / exe_name,
        base_dir / 'Debug' / exe_name,
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return candidates[0]


class CppPlannerVerifier:
    """Hardened JSON-RPC stdio bridge to validate moves against the C++ MotionPlanner."""

    def __init__(
        self,
        exe_path: pathlib.Path | str | Sequence[str],
        timeout_s: float = 5.0,
    ):
        if isinstance(exe_path, (str, pathlib.Path)):
            cmd = [str(exe_path), '--rpc-stdio']
        else:
            cmd = [str(part) for part in exe_path]

        self.timeout_s = float(timeout_s)
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.req_id = 0
        self._closed = False
        self._stdout_queue: queue.Queue[str | None] = queue.Queue()
        self._stderr_tail: deque[str] = deque(maxlen=64)

        self._stdout_thread = threading.Thread(
            target=self._read_stdout, daemon=True, name='CppPlanner-Stdout'
        )
        self._stderr_thread = threading.Thread(
            target=self._drain_stderr, daemon=True, name='CppPlanner-Stderr'
        )
        self._stdout_thread.start()
        self._stderr_thread.start()

    def __enter__(self) -> 'CppPlannerVerifier':
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def _read_stdout(self) -> None:
        assert self.proc.stdout is not None
        try:
            for line in self.proc.stdout:
                self._stdout_queue.put(line)
        except Exception:
            pass
        finally:
            self._stdout_queue.put(None)

    def _drain_stderr(self) -> None:
        assert self.proc.stderr is not None
        try:
            for line in self.proc.stderr:
                stripped = line.rstrip()
                if stripped:
                    self._stderr_tail.append(stripped)
        except Exception:
            pass

    def _format_stderr_tail(self) -> str:
        if not self._stderr_tail:
            return ''
        return ' | stderr: ' + ' ; '.join(self._stderr_tail)

    def call(
        self,
        method: str,
        params: dict | None = None,
        timeout_s: float | None = None,
    ) -> dict:
        if self._closed:
            raise RuntimeError('CppPlannerVerifier is already closed')
        assert self.proc.stdin is not None

        self.req_id += 1
        req = {
            'jsonrpc': '2.0',
            'id': self.req_id,
            'method': method,
            'params': params or {},
        }
        self.proc.stdin.write(json.dumps(req) + '\n')
        self.proc.stdin.flush()

        deadline = time.monotonic() + (self.timeout_s if timeout_s is None else float(timeout_s))
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(
                    f"Timed out waiting for JSON-RPC response id={self.req_id} ({method})"
                    f"{self._format_stderr_tail()}"
                )
            try:
                line = self._stdout_queue.get(timeout=remaining)
            except queue.Empty as exc:
                raise TimeoutError(
                    f"Timed out waiting for JSON-RPC response id={self.req_id} ({method})"
                    f"{self._format_stderr_tail()}"
                ) from exc

            if line is None:
                rc = self.proc.poll()
                raise RuntimeError(
                    f"C++ RPC process exited unexpectedly (returncode={rc}){self._format_stderr_tail()}"
                )

            msg = json.loads(line)
            if msg.get('id') == self.req_id:
                if 'error' in msg:
                    raise RuntimeError(f"C++ MotionPlanner rejected request: {msg['error']}")
                return msg.get('result', {})

    def move(self, az: float, el: float, fz: float, timeout_s: float | None = None) -> dict:
        return self.call(
            'axis.move',
            {'axes': {'A': az, 'B': el, 'Z': fz}, 'profile': 'scurve'},
            timeout_s=timeout_s,
        )

    def close(self, timeout_s: float = 2.0) -> None:
        if self._closed:
            return
        self._closed = True

        if self.proc.stdin:
            try:
                self.proc.stdin.close()
            except Exception:
                pass

        if self.proc.poll() is None:
            try:
                self.proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=1.0)

        for pipe in (self.proc.stdout, self.proc.stderr):
            if pipe:
                try:
                    pipe.close()
                except Exception:
                    pass

        self._stdout_thread.join(timeout=0.5)
        self._stderr_thread.join(timeout=0.5)


def run_synthetic_scan(
    n_poses: int,
    width: int,
    height: int,
    out_dir: pathlib.Path,
    use_cpp_rpc: bool = False,
    cpp_binary: str | pathlib.Path | None = None,
    rpc_timeout_s: float = 5.0,
) -> dict:
    import mujoco
    import numpy as np
    from PIL import Image
    import scanner_model

    kin = DEFAULT_SCANNER_KINEMATICS
    params = scanner_model.ScannerSimParams(
        scan_radius_m=kin.default_scan_radius_mm / 1000.0,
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
        exe_path = resolve_scanner_binary(explicit_path=cpp_binary)
        if not exe_path.exists():
            raise FileNotFoundError(f'Missing C++ binary at {exe_path}; build with CMake first.')
        cpp_verifier = CppPlannerVerifier(exe_path, timeout_s=rpc_timeout_s)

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
                    if (
                        abs(shortest_angle_diff_deg(az, cur_az)) < 0.25
                        and abs(cur_el - el) < 0.25
                        and abs(cur_fz - fz) < 0.1
                    ):
                        break
                for _ in range(int(0.10 / dt)):
                    mujoco.mj_step(model, data)

                renderer.update_scene(data, camera='scanner_cam')
                rgb = renderer.render().copy()
                pixel_means.append(float(rgb.mean()))

                frame_id = idx + 1
                image_name = f'frame_{frame_id:04d}.jpg'
                pil_img = Image.fromarray(rgb)
                pil_img.save(images_dir / image_name, quality=92)

                if idx % preview_stride == 0 and len(preview_thumbs) < 16:
                    preview_thumbs.append(pil_img.resize((width // 2, height // 2)))

                # Extract exact ground-truth extrinsics in target object frame
                c_w = data.cam_xpos[cam_id].copy()
                r_cam_gl_w = data.cam_xmat[cam_id].reshape(3, 3).copy()
                p_obj_w = data.xpos[obj_body_id].copy()
                r_obj_w = data.xmat[obj_body_id].reshape(3, 3).copy()
                obj_center_w = p_obj_w + r_obj_w @ np.array(
                    [0.0, 0.0, scanner_model.TARGET_CENTER_Z - scanner_model.PLATTER_TOP_Z]
                )

                c_obj = r_obj_w.T @ (c_w - obj_center_w)
                # Convert OpenGL camera (+X right, +Y up, -Z forward) -> COLMAP (+X right, +Y down, +Z forward)
                r_cam_colmap_w = np.column_stack([r_cam_gl_w[:, 0], -r_cam_gl_w[:, 1], -r_cam_gl_w[:, 2]])
                r_cw = (r_obj_w.T @ r_cam_colmap_w).T
                t_cw = -r_cw @ c_obj
                qw, qx, qy, qz = _rotmat_to_quat_wxyz(r_cw)
                colmap_records.append(
                    (frame_id, qw, qx, qy, qz, float(t_cw[0]), float(t_cw[1]), float(t_cw[2]), image_name)
                )

                exporter.add_pose({
                    'frame_id': frame_id,
                    'image_file': image_name,
                    'pose': {'azimuth_deg': az, 'elevation_deg': el, 'focus_z_mm': fz},
                    'motor_steps_abs': {
                        'A': int(round(az * kin.azimuth_steps_per_deg)),
                        'B': int(round(el * kin.elevation_steps_per_deg)),
                        'Z': int(round(fz * kin.focus_steps_per_mm)),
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
    parser.add_argument('--use-cpp-rpc', action='store_true', help='Verify poses via C++ scanner --rpc-stdio')
    parser.add_argument('--cpp-binary', default=None, help='Optional path override for high_detail_3d_scanner binary')
    parser.add_argument('--rpc-timeout', type=float, default=5.0, help='JSON-RPC timeout in seconds (default: 5.0)')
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
        cpp_binary=args.cpp_binary,
        rpc_timeout_s=args.rpc_timeout,
    )
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
