@echo off
REM ========================================================
REM   Start WebSocket <-> USB-Serial Bridge (Port 81)
REM   Connect Web Dashboard to ws://127.0.0.1:81
REM ========================================================

set /p COM_PORT="Enter ESP32-S3 COM port (e.g. COM3, or leave blank for Mock): "
if "%COM_PORT%"=="" (
    python host-sdk\python\cli\ws_serial_bridge.py --mock
) else (
    python host-sdk\python\cli\ws_serial_bridge.py --port %COM_PORT%
)
pause
