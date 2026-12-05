"""Procedural MuJoCo MjSpec model for the Motion-Core 3-Axis 3D Scanner Rig."""

from __future__ import annotations

import dataclasses
import math
import mujoco
import numpy as np

PLATTER_TOP_Z = 0.080
TARGET_CENTER_Z = 0.125


@dataclasses.dataclass
class ScannerSimParams:
    """Configurable physical and camera parameters for the 3D scanner rig."""

    scan_radius_m: float = 0.15
    fovy_deg: float = 45.0
    loose_object: bool = False
    offwidth: int = 1280
    offheight: int = 720


def _add_calibration_artifact(parent_body, base_z_offset: float) -> None:
    """Attach a colorful asymmetric calibration object for photogrammetry testing."""
    # Octagonal/stepped dark slate base
    parent_body.add_geom(
        name='obj_base',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, 0.0, base_z_offset + 0.010],
        size=[0.034, 0.010],
        rgba=[0.18, 0.22, 0.28, 1.0],
        condim=6,
        friction=[0.7, 0.005, 0.002],
    )
    # Main central stepped core
    parent_body.add_geom(
        name='obj_core_low',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, base_z_offset + 0.036],
        size=[0.020, 0.020, 0.016],
        rgba=[0.88, 0.85, 0.78, 1.0],
    )
    parent_body.add_geom(
        name='obj_core_top',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, 0.0, base_z_offset + 0.066],
        size=[0.013, 0.014],
        rgba=[0.20, 0.65, 0.85, 1.0],
    )
    # Asymmetric colored calibration features around the core (helps SfM feature matching)
    parent_body.add_geom(
        name='obj_fin_red',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.023, 0.006, base_z_offset + 0.038],
        euler=[0.0, 0.25, 0.3],
        size=[0.008, 0.012, 0.018],
        rgba=[0.90, 0.24, 0.22, 1.0],
    )
    parent_body.add_geom(
        name='obj_fin_green',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[-0.022, -0.008, base_z_offset + 0.042],
        euler=[0.2, -0.15, -0.4],
        size=[0.009, 0.010, 0.016],
        rgba=[0.18, 0.76, 0.45, 1.0],
    )
    parent_body.add_geom(
        name='obj_sphere_amber',
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[0.004, 0.024, base_z_offset + 0.045],
        size=[0.011],
        rgba=[0.96, 0.72, 0.14, 1.0],
    )
    parent_body.add_geom(
        name='obj_cone_purple',
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        pos=[-0.006, -0.023, base_z_offset + 0.046],
        euler=[0.35, 0.2, 0.0],
        size=[0.007, 0.013],
        rgba=[0.66, 0.35, 0.88, 1.0],
    )
    parent_body.add_geom(
        name='obj_crown_marker',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.005, -0.003, base_z_offset + 0.084],
        euler=[0.2, 0.3, 0.5],
        size=[0.009, 0.006, 0.006],
        rgba=[0.98, 0.42, 0.15, 1.0],
    )


def build_scanner_spec(params: ScannerSimParams | None = None) -> mujoco.MjSpec:
    """Build the 3-axis spherical 3D scanner rig in MuJoCo MjSpec."""
    if params is None:
        params = ScannerSimParams()

    spec = mujoco.MjSpec()
    spec.modelname = 'motion_core_3d_scanner'
    spec.compiler.degree = False
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC

    spec.visual.global_.offwidth = params.offwidth
    spec.visual.global_.offheight = params.offheight
    spec.visual.global_.azimuth = 135
    spec.visual.global_.elevation = -22
    spec.visual.headlight.diffuse = [0.55, 0.55, 0.55]
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.specular = [0.15, 0.15, 0.15]

    spec.add_texture(
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.18, 0.25, 0.35],
        rgb2=[0.04, 0.06, 0.10],
        width=512,
        height=3072,
    )
    spec.add_texture(
        name='floor_checker',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.16, 0.20, 0.26],
        rgb2=[0.11, 0.14, 0.19],
        markrgb=[0.35, 0.45, 0.55],
        width=300,
        height=300,
    )
    floor_mat = spec.add_material(
        name='floor_mat', texrepeat=[6, 6], texuniform=True, reflectance=0.15
    )
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'floor_checker'

    spec.default.geom.friction = [0.6, 0.005, 0.002]
    spec.default.geom.condim = 6
    spec.default.geom.density = 800.0
    spec.default.geom.solref = [0.005, 1.0]

    world = spec.worldbody

    # Balanced 3-point studio lighting for clean photogrammetry captures
    world.add_light(
        name='key_light',
        pos=[0.4, 0.4, 0.8],
        dir=[-0.4, -0.4, -0.7],
        diffuse=[0.85, 0.85, 0.82],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )
    world.add_light(
        name='fill_light',
        pos=[-0.5, 0.3, 0.6],
        dir=[0.5, -0.3, -0.5],
        diffuse=[0.45, 0.50, 0.58],
        castshadow=False,
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )

    world.add_geom(
        name='floor',
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[0, 0, 0.05],
        material='floor_mat',
    )

    # Static scanner base & side gantry pillar (offset at y = -0.14 m, out of camera FOV)
    base_body = world.add_body(name='scanner_base', pos=[0.0, 0.0, 0.0])
    base_body.add_geom(
        name='pedestal_foot',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, 0.0, 0.035],
        size=[0.055, 0.035],
        rgba=[0.10, 0.12, 0.16, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.0,
    )
    base_body.add_geom(
        name='gantry_rail_y',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, -0.095, 0.012],
        size=[0.020, 0.065, 0.012],
        rgba=[0.12, 0.15, 0.20, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.0,
    )
    base_body.add_geom(
        name='gantry_pillar',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, -0.145, 0.072],
        size=[0.018, 0.018, 0.065],
        rgba=[0.15, 0.18, 0.24, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.0,
    )

    # Axis 0: Azimuth Turntable (center top at z = PLATTER_TOP_Z = 0.080 m)
    turntable = world.add_body(name='turntable', pos=[0.0, 0.0, 0.075])
    turntable.add_joint(
        name='axis_a_azimuth',
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0, 0, 1],
        range=[-2.0 * math.pi, 2.0 * math.pi],
        damping=0.08,
        armature=0.005,
    )
    turntable.add_geom(
        name='turntable_platter',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, 0.0, 0.0],
        size=[0.075, 0.005],
        rgba=[0.14, 0.20, 0.28, 1.0],
        condim=6,
        friction=[0.7, 0.005, 0.002],
    )
    # Visual index strip so turntable rotation is easy to see
    turntable.add_geom(
        name='turntable_index_strip',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.045, 0.0, 0.0051],
        size=[0.025, 0.003, 0.0004],
        rgba=[0.06, 0.72, 0.85, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.0,
    )

    # Target object: rigidly mounted on turntable OR free-standing for slip testing
    if params.loose_object:
        target_body = world.add_body(name='target_object', pos=[0.0, 0.0, PLATTER_TOP_Z + 0.0005])
        target_body.add_freejoint(name='target_free')
        _add_calibration_artifact(target_body, base_z_offset=0.0)
    else:
        target_body = turntable.add_body(name='target_object', pos=[0.0, 0.0, 0.005])
        _add_calibration_artifact(target_body, base_z_offset=0.0)

    # Reference site at object center (0, 0, TARGET_CENTER_Z in world)
    target_body.add_site(name='target_center', pos=[0.0, 0.0, TARGET_CENTER_Z - PLATTER_TOP_Z], size=[0.004])

    # Axis 1: Elevation Gimbal pivoting around TARGET_CENTER_Z along -Y
    gimbal = world.add_body(name='elevation_gimbal', pos=[0.0, 0.0, TARGET_CENTER_Z])
    gimbal.add_joint(
        name='axis_b_elevation',
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0, -1, 0],
        range=[0.0, 0.5 * math.pi],
        damping=0.15,
        armature=0.01,
    )
    # Side-offset C-arm at y = -0.145 m so it never blocks camera sightline
    arm_reach = params.scan_radius_m + 0.030
    gimbal.add_geom(
        name='gimbal_pivot_hub',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, -0.145, 0.0],
        euler=[0.5 * math.pi, 0.0, 0.0],
        size=[0.016, 0.012],
        rgba=[0.22, 0.45, 0.82, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.05,
    )
    gimbal.add_geom(
        name='gimbal_side_arm',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[arm_reach * 0.5, -0.145, 0.0],
        size=[arm_reach * 0.5, 0.010, 0.010],
        rgba=[0.20, 0.25, 0.34, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.15,
    )
    gimbal.add_geom(
        name='gimbal_cross_bracket',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[arm_reach, -0.0725, 0.0],
        size=[0.010, 0.0725, 0.010],
        rgba=[0.20, 0.25, 0.34, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.08,
    )

    # Axis 2: Focus Z Linear Stage + Camera Body + Virtual Camera
    focus_stage = gimbal.add_body(name='focus_stage', pos=[params.scan_radius_m, 0.0, 0.0])
    focus_stage.add_joint(
        name='axis_z_focus',
        type=mujoco.mjtJoint.mjJNT_SLIDE,
        axis=[1, 0, 0],
        range=[-0.025, 0.025],
        damping=0.4,
        armature=0.005,
    )
    focus_stage.add_geom(
        name='camera_body',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.018, 0.0, 0.0],
        size=[0.015, 0.020, 0.014],
        rgba=[0.85, 0.22, 0.22, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.1,
    )
    focus_stage.add_geom(
        name='camera_lens',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.001, 0.0, 0.0],
        euler=[0.0, 0.5 * math.pi, 0.0],
        size=[0.009, 0.008],
        rgba=[0.08, 0.09, 0.11, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.02,
    )
    focus_stage.add_site(name='camera_optical_center', pos=[0.0, 0.0, 0.0], size=[0.003])

    # Virtual camera looking along -X toward target center (with +Y_cam = +Z up)
    focus_stage.add_camera(
        name='scanner_cam',
        pos=[0.0, 0.0, 0.0],
        xyaxes=[0, 1, 0, 0, 0, 1],
        fovy=params.fovy_deg,
    )

    # Stiff position servos matching stepper closed-loop positioning
    act_a = spec.add_actuator(
        name='act_azimuth',
        target='axis_a_azimuth',
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
    )
    act_a.set_to_position(kp=40.0, dampratio=1.0)
    act_a.ctrllimited = True
    act_a.ctrlrange = [-2.0 * math.pi, 2.0 * math.pi]

    act_b = spec.add_actuator(
        name='act_elevation',
        target='axis_b_elevation',
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
    )
    act_b.set_to_position(kp=60.0, dampratio=1.0)
    act_b.ctrllimited = True
    act_b.ctrlrange = [0.0, 0.5 * math.pi]

    act_z = spec.add_actuator(
        name='act_focus_z',
        target='axis_z_focus',
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
    )
    act_z.set_to_position(kp=120.0, dampratio=1.0)
    act_z.ctrllimited = True
    act_z.ctrlrange = [-0.025, 0.025]

    return spec


def get_scanner_pose_deg(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[float, float, float]:
    """Read current (azimuth_deg, elevation_deg, focus_z_mm) from MuJoCo state."""
    j_a = model.joint('axis_a_azimuth').qposadr[0]
    j_b = model.joint('axis_b_elevation').qposadr[0]
    j_z = model.joint('axis_z_focus').qposadr[0]

    azimuth_deg = -math.degrees(float(data.qpos[j_a]))
    elevation_deg = math.degrees(float(data.qpos[j_b]))
    focus_z_mm = float(data.qpos[j_z]) * 1000.0
    return azimuth_deg, elevation_deg, focus_z_mm
