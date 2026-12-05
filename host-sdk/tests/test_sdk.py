"""
Unit tests for host-sdk motion_client Python package.
"""

import math
import os
import pathlib
import sys
import tempfile
import unittest

_TESTS_DIR = pathlib.Path(__file__).resolve().parent
_REPO_ROOT = _TESTS_DIR.parents[1]
sys.path.insert(0, str(_REPO_ROOT / "host-sdk" / "python"))
sys.path.insert(0, str(_REPO_ROOT / "sim" / "mujoco_scanner"))

from motion_client import (
    DEFAULT_SCANNER_KINEMATICS,
    CameraExtrinsics,
    JsonRpcError,
    MockTransport,
    MotionConnection,
    PoseExporter,
    ScannerController,
    generate_fibonacci_sphere_poses,
    generate_uniform_grid_poses,
    solve_spherical_extrinsics,
)
from kinematics_utils import shortest_angle_diff_deg, step_trapezoidal_axis
from capture_synthetic_scan import CppPlannerVerifier, resolve_scanner_binary


class TestConnection(unittest.TestCase):
    def setUp(self):
        self.transport = MockTransport()
        self.conn = MotionConnection(self.transport)
        self.conn.connect()

    def tearDown(self):
        self.conn.disconnect()

    def test_basic_rpc(self):
        info = self.conn.call("system.info")
        self.assertEqual(info.get("firmware"), "stepper-motion-core")
        self.assertEqual(info.get("version"), "0.2.0")

    def test_motion_and_telemetry(self):
        received_events = []
        self.conn.add_event_listener("motion.status", lambda d: received_events.append(d))

        res = self.conn.call("axis.move", {"axes": {"A": 45.0, "B": 30.0}})
        self.assertTrue(res.get("queued"))

        # Check telemetry event was captured
        st = self.conn.call("axis.get_status")
        pos = st.get("pos", {})
        self.assertEqual(pos.get("A"), 45.0)
        self.assertEqual(pos.get("B"), 30.0)

    def test_estop_preemption_and_reset(self):
        # 1. Trigger E-STOP
        estop_res = self.conn.emergency_stop("Safety test")
        self.assertTrue(estop_res.get("estop"))

        # 2. Motion calls must fail with JsonRpcError
        with self.assertRaises(JsonRpcError) as ctx:
            self.conn.call("axis.move", {"axes": {"A": 10.0}})
        self.assertEqual(ctx.exception.code, -32001)

        # 3. Reset clears E-STOP
        reset_res = self.conn.call("system.reset")
        self.assertTrue(reset_res.get("reset"))

        # 4. Motion calls work again
        move_res = self.conn.call("axis.move", {"axes": {"A": 0.0}})
        self.assertTrue(move_res.get("queued"))


class TestFibonacciSphere(unittest.TestCase):
    def test_pose_generation_bounds(self):
        poses = generate_fibonacci_sphere_poses(n_poses=48, elevation_min_deg=10.0, elevation_max_deg=80.0)
        self.assertEqual(len(poses), 48)

        for p in poses:
            az = p["azimuth_deg"]
            el = p["elevation_deg"]
            self.assertGreaterEqual(az, 0.0)
            self.assertLessEqual(az, 360.0)
            self.assertGreaterEqual(el, 9.9)
            self.assertLessEqual(el, 80.1)

    def test_uniform_grid_poses(self):
        poses = generate_uniform_grid_poses(azimuth_steps=12, elevation_angles=[20.0, 45.0, 70.0])
        self.assertEqual(len(poses), 36)


class TestPoseExporter(unittest.TestCase):
    def test_extrinsics_math(self):
        # Point on equator (azimuth 0, elevation 0)
        ext = solve_spherical_extrinsics(azimuth_deg=0.0, elevation_deg=0.0, radius_m=0.20)
        self.assertAlmostEqual(ext.camera_center_m.x, 0.20, places=4)
        self.assertAlmostEqual(ext.camera_center_m.y, 0.0, places=4)
        self.assertAlmostEqual(ext.camera_center_m.z, 0.0, places=4)

        # Quaternion norm must be 1.0
        q = ext.quaternion_wxyz
        q_norm = math.sqrt(q.w**2 + q.x**2 + q.y**2 + q.z**2)
        self.assertAlmostEqual(q_norm, 1.0, places=5)

    def test_file_exports(self):
        exporter = PoseExporter(default_radius_m=0.20)
        for i in range(5):
            exporter.add_pose({
                "frame_id": i + 1,
                "image_file": f"frame_{i+1:04d}.jpg",
                "pose": {"azimuth_deg": i * 45.0, "elevation_deg": 30.0, "focus_z_mm": 0.0}
            })

        with tempfile.TemporaryDirectory() as tmpdir:
            exported = exporter.export_all(tmpdir)
            for key, filepath in exported.items():
                self.assertTrue(os.path.exists(filepath), f"File {filepath} was not created")
                self.assertGreater(os.path.getsize(filepath), 0, f"File {filepath} is empty")

            # Check PLY content
            with open(exported["meshlab_ply"], "r") as f:
                content = f.read()
                self.assertTrue(content.startswith("ply\nformat ascii 1.0\n"))
                self.assertIn("element vertex 5\n", content)
                self.assertIn("end_header\n", content)


class TestScannerController(unittest.TestCase):
    def test_automated_scan_mock(self):
        scanner = ScannerController()
        self.assertAlmostEqual(scanner.exporter.default_radius_m, 0.15, places=4)
        scanner.connect(mock=True)
        try:
            poses = scanner.run_scan(n_poses=8, settle_ms=10)
            self.assertEqual(len(poses), 8)
            self.assertEqual(len(scanner.exporter.poses), 8)
        finally:
            scanner.disconnect()

    def test_custom_kinematics_scaling(self):
        scanner = ScannerController(scan_radius_mm=200.0, steps_per_deg_a=50.0, steps_per_deg_b=40.0, steps_per_mm_z=800.0)
        self.assertAlmostEqual(scanner.exporter.default_radius_m, 0.20, places=4)
        scanner.connect(mock=True)
        try:
            poses = scanner.run_scan(
                poses=[{"azimuth_deg": 10.0, "elevation_deg": 20.0, "focus_z_mm": 1.5}],
                settle_ms=1,
            )
            self.assertEqual(poses[0].motor_steps_abs["A"], 500)
            self.assertEqual(poses[0].motor_steps_abs["B"], 800)
            self.assertEqual(poses[0].motor_steps_abs["Z"], 1200)
        finally:
            scanner.disconnect()


class TestKinematicsAndUtils(unittest.TestCase):
    def test_shortest_angle_diff_wraparound(self):
        self.assertAlmostEqual(shortest_angle_diff_deg(0.1, 359.9), 0.2, places=6)
        self.assertAlmostEqual(shortest_angle_diff_deg(359.9, 0.1), -0.2, places=6)
        self.assertAlmostEqual(shortest_angle_diff_deg(360.0, 0.0), 0.0, places=6)
        self.assertAlmostEqual(shortest_angle_diff_deg(-10.0, 350.0), 0.0, places=6)
        self.assertAlmostEqual(shortest_angle_diff_deg(180.0, 0.0), -180.0, places=6)

    def test_acceleration_limited_ramp(self):
        pos, vel = 0.0, 0.0
        target = 45.0
        max_vel = 60.0
        max_accel = 300.0
        dt = 0.002
        for _ in range(1000):
            prev_vel = vel
            pos, vel = step_trapezoidal_axis(pos, vel, target, max_vel, max_accel, dt)
            self.assertLessEqual(abs(vel), max_vel + 1e-6)
            self.assertLessEqual(abs(vel - prev_vel) / dt, max_accel + 1e-4)
            if pos == target and vel == 0.0:
                break
        self.assertAlmostEqual(pos, target, places=4)
        self.assertAlmostEqual(vel, 0.0, places=4)

    def test_centralized_kinematics_defaults(self):
        scanner = ScannerController()
        self.assertAlmostEqual(scanner._steps_per_deg_a, DEFAULT_SCANNER_KINEMATICS.azimuth_steps_per_deg, places=6)
        self.assertAlmostEqual(scanner._steps_per_deg_b, DEFAULT_SCANNER_KINEMATICS.elevation_steps_per_deg, places=6)
        self.assertAlmostEqual(scanner._steps_per_mm_z, DEFAULT_SCANNER_KINEMATICS.focus_steps_per_mm, places=6)


class TestCppPlannerVerifier(unittest.TestCase):
    def test_resolve_scanner_binary_cross_platform(self):
        win_path = resolve_scanner_binary(platform="win32", repo_root=pathlib.Path("/tmp/repo"))
        self.assertTrue(str(win_path).endswith("high_detail_3d_scanner.exe"))

        linux_path = resolve_scanner_binary(platform="linux", repo_root=pathlib.Path("/tmp/repo"))
        self.assertTrue(str(linux_path).endswith("high_detail_3d_scanner"))
        self.assertFalse(str(linux_path).endswith(".exe"))

        explicit = resolve_scanner_binary(explicit_path="/custom/bin/scanner")
        self.assertEqual(explicit, pathlib.Path("/custom/bin/scanner"))

        prev_env = os.environ.get("MOTION_CORE_SCANNER_BIN")
        try:
            os.environ["MOTION_CORE_SCANNER_BIN"] = "/env/bin/scanner"
            self.assertEqual(resolve_scanner_binary(), pathlib.Path("/env/bin/scanner"))
        finally:
            if prev_env is None:
                os.environ.pop("MOTION_CORE_SCANNER_BIN", None)
            else:
                os.environ["MOTION_CORE_SCANNER_BIN"] = prev_env

    def test_noisy_stderr_no_deadlock_and_clean_exit(self):
        script = (
            "import sys, json\n"
            "sys.stderr.write(('WARN ' * 2000) + '\\n'); sys.stderr.flush()\n"
            "for line in sys.stdin:\n"
            "    req = json.loads(line)\n"
            "    sys.stderr.write('diag ' + str(req['id']) + '\\n'); sys.stderr.flush()\n"
            "    sys.stdout.write(json.dumps({'jsonrpc':'2.0','id':req['id'],'result':{'queued':True}}) + '\\n')\n"
            "    sys.stdout.flush()\n"
        )
        with CppPlannerVerifier([sys.executable, "-c", script], timeout_s=2.0) as verifier:
            res = verifier.move(45.0, 30.0, 0.0)
            self.assertTrue(res.get("queued"))
        self.assertIsNotNone(verifier.proc.poll())

    def test_timeout_and_forced_shutdown(self):
        script = "import time\nwhile True:\n    time.sleep(0.5)\n"
        verifier = CppPlannerVerifier([sys.executable, "-c", script], timeout_s=0.2)
        try:
            with self.assertRaises(TimeoutError):
                verifier.move(10.0, 20.0, 0.0, timeout_s=0.2)
        finally:
            verifier.close(timeout_s=0.2)
        self.assertIsNotNone(verifier.proc.poll())


if __name__ == "__main__":
    unittest.main()
