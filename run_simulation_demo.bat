@echo off
REM ========================================================
REM   Run 3D Scanner Simulation Demo (56 Fibonacci Poses)
REM ========================================================

echo ========================================================
echo   Running Automated 56-Pose 3D Scanner Simulation Demo
echo ========================================================
python host-sdk\python\cli\mc_cli.py --mock scan --poses 56 --settle-ms 50 --out-dir scan_demo_output

echo.
echo ========================================================
echo   Scan Finished!
echo   Generated files in folder: scan_demo_output\
echo     - camera_frustums.ply   (Open directly in MeshLab)
echo     - cameras.txt           (COLMAP intrinsics)
echo     - images.txt            (COLMAP extrinsics)
echo     - rc_poses.csv          (RealityCapture)
echo     - poses.json            (Raw metadata)
echo ========================================================
pause
