@echo off
REM ========================================================
REM   Launch Stepper-Motion-Core 3D Web Dashboard
REM ========================================================

echo Starting local web dashboard server on http://localhost:8000 ...
start "" http://localhost:8000/host-sdk/web-dashboard/index.html
python -m http.server 8000
