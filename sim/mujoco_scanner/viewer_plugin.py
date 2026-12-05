"""Viewer-thread Dear ImGui Studio plugin for Motion-Core 3-Axis 3D Scanner."""

from __future__ import annotations

import os
import pathlib

import messages as user_messages
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui
WORKSPACE_DIR = pathlib.Path(os.path.abspath(__file__)).parent


class ScannerViewerPlugin(plugin.ViewerPlugin):
    """Interactive control panel for the MuJoCo 3D Scanner Digital Twin."""

    azimuth_deg: float = 0.0
    elevation_deg: float = 30.0
    focus_z_mm: float = 0.0

    scan_radius_m: float = 0.15
    loose_object: bool = False
    n_poses: int = 56
    settle_time_s: float = 0.15

    telemetry: user_messages.ScannerTelemetrySnapshot = user_messages.ScannerTelemetrySnapshot()
    window_open: bool = True

    @messages.handler
    def on_telemetry(self, snapshot: user_messages.ScannerTelemetrySnapshot) -> None:
        self.telemetry = snapshot

    def _send_params(self) -> None:
        self.viewer.send_to_sim(
            user_messages.ScannerParamsSnapshot(
                scan_radius_m=self.scan_radius_m,
                loose_object=self.loose_object,
                n_poses=self.n_poses,
                settle_time_s=self.settle_time_s,
            )
        )

    def _send_target(self) -> None:
        self.viewer.send_to_sim(
            user_messages.TargetPoseSnapshot(
                azimuth_deg=self.azimuth_deg,
                elevation_deg=self.elevation_deg,
                focus_z_mm=self.focus_z_mm,
            )
        )

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            'Motion-Core 3D Scanner###MotionCoreScannerWindow',
            self.window_open,
        )
        try:
            if not expanded:
                return
            t = self.telemetry
            imgui.TextUnformatted(f'Workspace: {WORKSPACE_DIR.name}')
            imgui.TextUnformatted(
                f'Sim t={t.sim_time:.2f}s | Status: {"SETTLED" if t.settled else "MOVING"}'
            )
            imgui.TextUnformatted(
                f'A={t.azimuth_deg:6.1f} deg | B={t.elevation_deg:5.1f} deg | Z={t.focus_z_mm:+5.1f} mm'
            )
            if self.loose_object:
                imgui.TextUnformatted(f'Object Slip on Turntable: {t.object_slip_mm:.2f} mm')

            imgui.Separator()
            imgui.TextUnformatted('Manual Axis Control')
            az_changed, self.azimuth_deg = imgui.SliderFloat('Azimuth A (deg)', self.azimuth_deg, 0.0, 360.0)
            el_changed, self.elevation_deg = imgui.SliderFloat('Elevation B (deg)', self.elevation_deg, 0.0, 90.0)
            fz_changed, self.focus_z_mm = imgui.SliderFloat('Focus Z (mm)', self.focus_z_mm, -25.0, 25.0)
            if az_changed or el_changed or fz_changed:
                self._send_target()

            if imgui.Button('Home All'):
                self.azimuth_deg = 0.0
                self.elevation_deg = 0.0
                self.focus_z_mm = 0.0
                self.viewer.send_to_sim(user_messages.ScanCommandEvent(action='home'))

            imgui.Separator()
            imgui.TextUnformatted('Automated Fibonacci Scan')
            p_changed, n_poses = imgui.InputInt('Poses', self.n_poses)
            if p_changed:
                self.n_poses = max(4, min(300, n_poses))
                self._send_params()
            s_changed, self.settle_time_s = imgui.SliderFloat('Settle (s)', self.settle_time_s, 0.02, 0.50)
            if s_changed:
                self._send_params()

            if imgui.Button('Start Fibonacci Scan'):
                self._send_params()
                self.viewer.send_to_sim(user_messages.ScanCommandEvent(action='start'))
            imgui.SameLine()
            if imgui.Button('Stop Scan'):
                self.viewer.send_to_sim(user_messages.ScanCommandEvent(action='stop'))

            if t.scanning:
                imgui.TextUnformatted(f'Scanning: Pose {t.pose_index + 1} / {t.total_poses}')
            else:
                imgui.TextUnformatted('Scan Idle')

            imgui.Separator()
            imgui.TextUnformatted('Rig & Physics Settings')
            r_changed, self.scan_radius_m = imgui.SliderFloat('Scan Radius (m)', self.scan_radius_m, 0.10, 0.25)
            l_changed, self.loose_object = imgui.Checkbox('Loose Object Physics (test slip)', self.loose_object)
            if r_changed or l_changed:
                self._send_params()

            if imgui.Button('Bake to scene.xml'):
                self.viewer.send_to_sim(user_messages.ScanCommandEvent(action='bake'))
            imgui.SetItemTooltip(
                'Write the current MjSpec scene to sim/mujoco_scanner/scene.xml and load it directly.'
            )
        finally:
            imgui.End()
