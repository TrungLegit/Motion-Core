"""Simulation-thread MuJoCo Studio plugin for Motion-Core 3-Axis 3D Scanner."""

from __future__ import annotations

import math
import os
import pathlib
import sys

from kinematics_utils import shortest_angle_diff_deg, step_trapezoidal_axis
import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import scanner_model

# Import Motion-Core's Fibonacci pose generator when available
_REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
_PY_SDK_DIR = str(_REPO_ROOT / 'host-sdk' / 'python')
if _PY_SDK_DIR not in sys.path:
    sys.path.insert(0, _PY_SDK_DIR)

try:
    from motion_client.scanner import generate_fibonacci_sphere_poses
except ImportError:
    def generate_fibonacci_sphere_poses(
        n_poses: int = 56,
        elevation_min_deg: float = 10.0,
        elevation_max_deg: float = 80.0,
        focus_z_mm: float = 0.0,
    ):
        poses = []
        golden_ratio = (1.0 + math.sqrt(5.0)) / 2.0
        golden_angle = 2.0 * math.pi * (1.0 - 1.0 / golden_ratio)
        y_min = math.sin(math.radians(elevation_min_deg))
        y_max = math.sin(math.radians(elevation_max_deg))
        for i in range(n_poses):
            frac = (i + 0.5) / float(n_poses)
            el = math.degrees(math.asin(y_min + frac * (y_max - y_min)))
            az = math.degrees((i * golden_angle) % (2.0 * math.pi))
            poses.append({'azimuth_deg': round(az, 2), 'elevation_deg': round(el, 2), 'focus_z_mm': focus_z_mm})
        return poses

SCENE_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'scene.xml')


class ScannerSimPlugin(plugin.SimPlugin):
    """Drives the 3-axis spherical 3D scanner rig in MuJoCo Studio."""

    scan_radius_m: float = 0.15
    loose_object: bool = False
    n_poses: int = 56
    settle_time_s: float = 0.15

    target_azimuth_deg: float = 0.0
    target_elevation_deg: float = 30.0
    target_focus_z_mm: float = 0.0

    cmd_azimuth_deg: float = 0.0
    cmd_elevation_deg: float = 30.0
    cmd_focus_z_mm: float = 0.0

    vel_azimuth_deg_s: float = 0.0
    vel_elevation_deg_s: float = 0.0
    vel_focus_z_mm_s: float = 0.0

    max_vel_a_deg_s: float = 60.0
    max_accel_a_deg_s2: float = 300.0
    max_vel_b_deg_s: float = 45.0
    max_accel_b_deg_s2: float = 200.0
    max_vel_z_mm_s: float = 20.0
    max_accel_z_mm_s2: float = 250.0

    scanning: bool = False
    pose_index: int = 0
    scan_poses: list = []
    settle_timer_s: float = 0.0
    spec: mujoco.MjSpec | None = None

    def _build_current_spec(self) -> mujoco.MjSpec:
        params = scanner_model.ScannerSimParams(
            scan_radius_m=self.scan_radius_m,
            loose_object=self.loose_object,
        )
        return scanner_model.build_scanner_spec(params)

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        self.spec = self._build_current_spec()
        self.handle.set_model(self.spec)
        return True

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        if float(event.data.time) == 0.0:
            self.vel_azimuth_deg_s = 0.0
            self.vel_elevation_deg_s = 0.0
            self.vel_focus_z_mm_s = 0.0

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @messages.handler
    def on_params(self, snapshot: user_messages.ScannerParamsSnapshot) -> None:
        rebuild = (
            abs(snapshot.scan_radius_m - self.scan_radius_m) > 1e-5
            or snapshot.loose_object != self.loose_object
        )
        self.scan_radius_m = snapshot.scan_radius_m
        self.loose_object = snapshot.loose_object
        self.n_poses = max(4, min(300, snapshot.n_poses))
        self.settle_time_s = max(0.01, snapshot.settle_time_s)
        if rebuild:
            self.handle.reload()

    @messages.handler
    def on_target_pose(self, snapshot: user_messages.TargetPoseSnapshot) -> None:
        if self.scanning:
            return
        self.target_azimuth_deg = float(snapshot.azimuth_deg)
        self.target_elevation_deg = max(0.0, min(90.0, float(snapshot.elevation_deg)))
        self.target_focus_z_mm = max(-25.0, min(25.0, float(snapshot.focus_z_mm)))

    @messages.handler
    def on_scan_command(self, event: user_messages.ScanCommandEvent) -> None:
        if event.action == 'start':
            self.scan_poses = generate_fibonacci_sphere_poses(
                n_poses=self.n_poses,
                elevation_min_deg=10.0,
                elevation_max_deg=80.0,
                focus_z_mm=0.0,
            )
            self.pose_index = 0
            self.settle_timer_s = 0.0
            self.scanning = len(self.scan_poses) > 0
            if self.scanning:
                p = self.scan_poses[0]
                self.target_azimuth_deg = p['azimuth_deg']
                self.target_elevation_deg = p['elevation_deg']
                self.target_focus_z_mm = p['focus_z_mm']
        elif event.action == 'stop':
            self.scanning = False
        elif event.action == 'home':
            self.scanning = False
            self.target_azimuth_deg = 0.0
            self.target_elevation_deg = 0.0
            self.target_focus_z_mm = 0.0
        elif event.action == 'bake':
            if self.spec is not None:
                with open(SCENE_XML, 'w', encoding='utf-8') as f:
                    f.write(self.spec.to_xml())
                self.handle.dispatch(messages.LoadModelEvent(path=SCENE_XML))

    @messages.handler
    def on_pre_step(self, event: messages.PreStepEvent) -> None:
        model, data = event.model, event.data
        dt = float(model.opt.timestep)

        # Acceleration-limited trapezoidal ramps matching C++ MotionPlanner limits
        self.cmd_azimuth_deg, self.vel_azimuth_deg_s = step_trapezoidal_axis(
            self.cmd_azimuth_deg,
            self.vel_azimuth_deg_s,
            self.target_azimuth_deg,
            self.max_vel_a_deg_s,
            self.max_accel_a_deg_s2,
            dt,
        )
        self.cmd_elevation_deg, self.vel_elevation_deg_s = step_trapezoidal_axis(
            self.cmd_elevation_deg,
            self.vel_elevation_deg_s,
            self.target_elevation_deg,
            self.max_vel_b_deg_s,
            self.max_accel_b_deg_s2,
            dt,
        )
        self.cmd_focus_z_mm, self.vel_focus_z_mm_s = step_trapezoidal_axis(
            self.cmd_focus_z_mm,
            self.vel_focus_z_mm_s,
            self.target_focus_z_mm,
            self.max_vel_z_mm_s,
            self.max_accel_z_mm_s2,
            dt,
        )

        act_a = model.actuator('act_azimuth').id
        act_b = model.actuator('act_elevation').id
        act_z = model.actuator('act_focus_z').id

        data.ctrl[act_a] = -math.radians(self.cmd_azimuth_deg)
        data.ctrl[act_b] = math.radians(self.cmd_elevation_deg)
        data.ctrl[act_z] = self.cmd_focus_z_mm / 1000.0

    @messages.handler
    def on_post_step(self, event: messages.PostStepEvent) -> None:
        model, data = event.model, event.data
        dt = float(model.opt.timestep)
        az, el, fz = scanner_model.get_scanner_pose_deg(model, data)

        err_a = abs(shortest_angle_diff_deg(self.target_azimuth_deg, az))
        err_b = abs(self.target_elevation_deg - el)
        err_z = abs(self.target_focus_z_mm - fz)
        vel_settled = (
            abs(self.vel_azimuth_deg_s) < 1.0
            and abs(self.vel_elevation_deg_s) < 1.0
            and abs(self.vel_focus_z_mm_s) < 0.5
        )
        settled = (err_a < 0.6) and (err_b < 0.6) and (err_z < 0.25) and vel_settled

        if self.scanning and self.scan_poses:
            if settled:
                self.settle_timer_s += dt
                if self.settle_timer_s >= self.settle_time_s:
                    self.settle_timer_s = 0.0
                    self.pose_index += 1
                    if self.pose_index >= len(self.scan_poses):
                        self.scanning = False
                        self.pose_index = len(self.scan_poses)
                    else:
                        p = self.scan_poses[self.pose_index]
                        self.target_azimuth_deg = p['azimuth_deg']
                        self.target_elevation_deg = p['elevation_deg']
                        self.target_focus_z_mm = p['focus_z_mm']
            else:
                self.settle_timer_s = 0.0

        slip_mm = 0.0
        if self.loose_object:
            obj_id = model.body('target_object').id
            pos = data.xpos[obj_id]
            slip_mm = float(math.hypot(pos[0], pos[1]) * 1000.0)

        self.handle.send_to_viewer(
            user_messages.ScannerTelemetrySnapshot(
                sim_time=float(data.time),
                azimuth_deg=az,
                elevation_deg=el,
                focus_z_mm=fz,
                scanning=self.scanning,
                pose_index=self.pose_index,
                total_poses=len(self.scan_poses) if self.scan_poses else self.n_poses,
                settled=settled,
                object_slip_mm=slip_mm,
            )
        )
