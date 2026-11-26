# Stepper-Motion-Core & High-Detail 3D Scanner

A production-grade, dual-layer open-source mechatronics framework:
1. **`packages/motion-core`**: A modular, hardware-agnostic C++17 Stepper Motor Motion SDK featuring non-blocking 7-phase S-curve velocity profiling, micro-vibration suppression, backlash compensation, and flexible homing (Microswitch / Hall Effect Sensor / StallGuard4).
2. **`apps/high-detail-3d-scanner`**: A flagship reference application implementing an automated 3-axis spherical 3D photogrammetry scanner with direct export to **MeshLab** (`.ply` camera frustums & point clouds), **COLMAP**, and **RealityCapture**.

---

## 🌟 Key Features

* **Deterministic Step Generation**: Zero division (`/`), zero square root (`sqrt`), and zero dynamic memory allocation (`malloc/new`) inside the high-frequency Timer ISR.
* **Jerk-Limited 7-Phase S-Curve Profile**: Eliminates high-frequency mechanical resonance and motor buzz, preventing blur during macro camera capture.
* **ESP32-S3 Target & MockHAL PC Simulator**: First-class hardware support for ESP32-S3 (with `esp_timer` 64-bit microsecond timing and single-wire TMC2209 UART) plus an included PC `MockHAL` simulator allowing 100% unit-test execution without physical hardware.
* **Modular Limit Switch Support**: Seamless transition from mechanical microswitches (with configurable software debounce filtering) to Hall effect magnetic sensors (A3144, active LOW/HIGH).
* **MeshLab & COLMAP Photogrammetry Ready**: Automatic spherical Fibonacci pose generation producing shadow-free viewpoints and generating native `.ply`, `cameras.txt`, and `images.txt` metadata.
* **Dual Driver Architecture**: Full support for smart **TMC2209** (StealthChop2, CoolStep, UART) and legacy **A4988 / DRV8825** (pure STEP/DIR/EN mode).
* **Host Control Suite**: Python SDK, Command-Line CLI (`mc_cli.py`), and a modern Web Dashboard featuring a Three.js interactive 3D viewpoint preview.

---

## 📁 Repository Structure

```
.
├── packages/
│   └── motion-core/             # Reusable C++17 Motion Planning SDK
│       ├── include/             # Pure virtual HAL, Planner, Protocol headers
│       ├── src/                 # S-curve math, step generation, JSON-RPC
│       ├── hal_impl/            # ESP32-S3 hardware HAL & PC MockHAL simulator
│       └── tests/               # 6 unit test suites (100% CTest pass)
├── apps/
│   ├── high-detail-3d-scanner/  # Reference 3D Scanner Application (Firmware & Tests)
│   └── minimal-template/        # 15-minute cloner template for custom rigs
├── host-sdk/
│   ├── python/                  # Python SDK & CLI tool (`mc_cli.py`)
│   └── web-dashboard/           # Web UI with Three.js 3D viewpoint visualizer
├── docs/                        # Architecture, BOM, Cloner Guide, Workflow
├── launch_dashboard.bat         # 1-Click launcher for Web Dashboard (Port 8000)
└── run_simulation_demo.bat      # 1-Click 56-pose 3D scan simulator demo
```

---

## 🎮 Hướng Dẫn Sử Dụng & Chạy Mô Phỏng (User & Simulation Guide)

Hệ thống cho phép bạn điều khiển thiết bị thực tế (qua ESP32-S3) hoặc **mô phỏng 100% trên máy tính (PC Simulation)** mà không cần kết nối phần cứng.

### Cách 1: Sử Dụng Web Dashboard 3D (Trực quan trên trình duyệt)

1. **Khởi động**:
   * Nhấp đúp vào file [`launch_dashboard.bat`](launch_dashboard.bat) (hoặc mở trực tiếp [`host-sdk/web-dashboard/index.html`](host-sdk/web-dashboard/index.html) trên trình duyệt).
   * Tự động mở giao diện tại `http://localhost:8000/host-sdk/web-dashboard/index.html`.
   * *Khi kết nối phần cứng ESP32-S3 qua USB*: chạy thêm [`launch_bridge.bat`](launch_bridge.bat) (nhập cổng COM như `COM3`) rồi kết nối Dashboard tới `ws://127.0.0.1:81`.
2. **Mô phỏng (Simulation Mode)**:
   * Nhập `mock` vào ô địa chỉ kết nối và bấm **Connect** $\rightarrow$ Trạng thái chuyển sang `Connected in Mock/Simulation Mode`.
   * **3D Visualizer**: Dùng chuột xoay, zoom mô hình 3D bàn xoay và các điểm góc chụp Fibonacci.
   * **Manual Jog**: Bấm các nút để xoay bàn xoay (A), gimbal (B), hoặc trục cữ nét (Z).
   * **Start Scan**: Nhập số góc chụp (ví dụ `56` hoặc `120`), thời gian chờ chống rung `Settle ms` (ví dụ `150`), sau đó bấm **Start Scan** để quan sát chu trình quét tự động.
   * **Export PLY**: Bấm nút **Export PLY** để tải về file `poses.ply` mở trực tiếp trong MeshLab.
   * **E-STOP**: Nút đỏ dừng khẩn cấp tức thời $(<10\,\mu\text{s})$.

---

### Cách 2: Chạy Demo Mô Phỏng Quét 56 Góc Chụp 1-Click

Nhấp đúp chuột vào file [`run_simulation_demo.bat`](run_simulation_demo.bat) (hoặc chạy qua dòng lệnh):
```powershell
.\run_simulation_demo.bat
```
Lệnh này sẽ mô phỏng quét 56 điểm Fibonacci Sphere và xuất ngay các file photogrammetry vào thư mục `scan_demo_output/`:
* `camera_frustums.ply`: Mở trực tiếp trong **MeshLab**.
* `cameras.txt` & `images.txt`: Dữ liệu góc chụp Quaternion cho **COLMAP**.
* `rc_poses.csv`: Dữ liệu cho **RealityCapture**.
* `poses.json`: Metadata chi tiết.

---

### Cách 3: Điều Khiển Bằng Dòng Lệnh Python CLI (`mc_cli.py`)

Công cụ dòng lệnh cho phép điều khiển linh hoạt qua script hoặc terminal:

```powershell
# 1. Kiểm tra trạng thái máy (Mô phỏng)
python host-sdk/python/cli/mc_cli.py --mock status

# 2. Về gốc tọa độ (Homing)
python host-sdk/python/cli/mc_cli.py --mock home

# 3. Nhích thử motor (Jog trục)
python host-sdk/python/cli/mc_cli.py --mock jog --axis A --dist 45.0
python host-sdk/python/cli/mc_cli.py --mock jog --axis B --dist 30.0

# 4. Chạy chu trình quét 3D tự động và xuất file
python host-sdk/python/cli/mc_cli.py --mock scan --poses 56 --settle-ms 150 --out-dir build/scan_output
```

*Khi kết nối với phần cứng ESP32-S3 thực tế*: Chỉ cần thay cờ `--mock` bằng cổng COM tương ứng (ví dụ `--port COM3`).

---

### Cách 4: Chạy Mô Phỏng Firmware C++ Lõi (`high_detail_3d_scanner.exe`)

Bản thực thi C++ chạy trên PC kiểm thử chính xác 100% logic ngắt ISR, bộ sinh xung S-Curve và FSM chụp ảnh:
```powershell
.\build\apps\high-detail-3d-scanner\high_detail_3d_scanner.exe
```

---

## 🔍 Cách Mở Kết Quả Trong MeshLab & COLMAP

### 1. Xem vị trí camera trong MeshLab:
* Mở **MeshLab** $\rightarrow$ `File` $\rightarrow$ `Import Mesh...`.
* Chọn file `camera_frustums.ply` (nằm trong `build/demo_56_scan/` hoặc `scan_demo_output/`).
* MeshLab sẽ hiển thị toàn bộ 56 camera 3D hình chóp nón hướng chuẩn xác vào tâm vật thể.

### 2. Dựng hình với COLMAP:
* Đặt ảnh chụp vào thư mục `images/`.
* Nạp `cameras.txt` và `images.txt` vào COLMAP để cố định góc chụp $\rightarrow$ Chạy `colmap dense_stereo` và `dense_fuser` để ra đám mây điểm `fused.ply`.
* Trong MeshLab: Mở `fused.ply` $\rightarrow$ Chọn `Filters` $\rightarrow$ `Remeshing` $\rightarrow$ `Surface Reconstruction: Screened Poisson` để xuất ra file 3D mesh hoàn chỉnh (`.obj`).

---

## 🛠️ Build & Test Toàn Diện (Developer Verification)

```bash
# 1. Build C++ Framework & Applications
cmake -B build -G "Ninja" -DCMAKE_BUILD_TYPE=Release
cmake --build build

# 2. Chạy toàn bộ 7 CTest Suites (100% Pass)
ctest --test-dir build --output-on-failure

# 3. Chạy kiểm thử Python SDK (100% Pass)
python host-sdk/tests/test_sdk.py
```

### Nạp Firmware Lên ESP32-S3 (Phần Cứng Thật)

```bash
# Cách 1: PlatformIO (TMC2209 UART hoặc A4988 STEP/DIR)
pio run -e esp32s3_scanner -t upload
# Hoặc cho driver A4988 / DRV8825:
pio run -e esp32s3_scanner_a4988 -t upload

# Cách 2: ESP-IDF v5.x
cd firmware/esp32s3
idf.py set-target esp32s3
idf.py -p COM3 flash monitor
```

---

## 📚 Documentation

* [Architecture & Blueprint](docs/ARCHITECTURE.md)
* [How to Fork & Build Your Own Rig in 15 Minutes](docs/CLONER_GUIDE.md)
* [Hardware BOM & Wiring Guide](docs/HARDWARE_BOM.md)
* [JSON-RPC 2.0 Command & Telemetry Specification](docs/PROTOCOL_SPEC.md)
* [3D Scanning to MeshLab & COLMAP Pipeline](docs/SCANNING_WORKFLOW.md)

---

## 📄 License
MIT License. Free for open-source and commercial mechatronic projects.
