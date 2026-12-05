"""Shared Snapshot and Event messages for Motion-Core MuJoCo Studio plugins."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class ScannerParamsSnapshot(messages.Snapshot):
    """UI -> sim: physical/rig configuration parameters."""

    scan_radius_m: float = 0.15
    loose_object: bool = False
    n_poses: int = 56
    settle_time_s: float = 0.15


@dataclasses.dataclass(frozen=True)
class TargetPoseSnapshot(messages.Snapshot):
    """UI -> sim: manual axis target coordinates (degrees / mm)."""

    azimuth_deg: float = 0.0
    elevation_deg: float = 30.0
    focus_z_mm: float = 0.0


@dataclasses.dataclass(frozen=True)
class ScanCommandEvent(messages.Event):
    """UI -> sim: discrete scan or scene actions ('start', 'stop', 'home', 'bake')."""

    action: str = ''


@dataclasses.dataclass(frozen=True)
class ScannerTelemetrySnapshot(messages.Snapshot):
    """sim -> UI: live scanner coordinates, scan state, and object slip telemetry."""

    sim_time: float = 0.0
    azimuth_deg: float = 0.0
    elevation_deg: float = 30.0
    focus_z_mm: float = 0.0
    scanning: bool = False
    pose_index: int = 0
    total_poses: int = 56
    settled: bool = True
    object_slip_mm: float = 0.0
