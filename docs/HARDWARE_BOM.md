# HARDWARE_BOM.md — Bill of Materials & Wiring Guide

Reference hardware configuration for the **High-Detail 3D Scanner** powered by `ESP32-S3` and `TMC2209` (or `A4988`).

---

## 1. Bill of Materials (BOM)

| Category | Component | Specification | Qty | Approx Cost | Notes |
|---|---|---|:---:|---|---|
| **MCU** | ESP32-S3-DevKitC-1 | ESP32-S3-WROOM-1 (N16R8: 16MB Flash, 8MB PSRAM) | 1 | ~220,000 VND | Dual-Core 240MHz, USB-CDC + Wi-Fi |
| **Motors** | NEMA 17 Stepper Motors | 1.8° step angle, 40-59 N·cm holding torque | 3 | ~120,000 VND / ea | Axis 0 (Turntable), Axis 1 (Gimbal), Axis 2 (Z) |
| **Drivers** | BigTreeTech TMC2209 V1.2 (or A4988) | StealthChop2, UART single-wire, 2.0A RMS | 3 | ~85,000 VND / ea | Silent microstepping, CoolStep thermal control |
| **Power Supply**| 24V / 5A DC Regulated PSU | 120W switching power supply | 1 | ~180,000 VND | Stepper motor drive power rail |
| **Logic Step-down**| MP1584EN or LM2596 Buck | 24V to 5V / 3A step-down converter | 1 | ~25,000 VND | Powers ESP32-S3 and logic rail |
| **Sensors** | A3144 Hall Effect Sensors (or microswitches) | Unipolar Hall magnetic switch, Open-Drain output | 3 | ~8,000 VND / ea | Position homing (South pole magnetic trigger) |
| **Magnets** | Neodymium Disc Magnets | 4mm x 2mm or 5mm x 2mm N35/N52 | 6 | ~15,000 VND | Glued to turntable plate & gimbal arm |
| **Bearings** | 608ZZ Ball Bearings | 8mm ID x 22mm OD x 7mm Width | 4 | ~10,000 VND / ea | Smooth turntable & elevation pivot |
| **Optocoupler** | PC817 Phototransistor Module | 4-channel or 1-channel optoisolator | 1 | ~15,000 VND | Shutter trigger galvanic isolation |
| **Jack** | 2.5mm / 3.5mm Stereo Audio Jack | TRS / TRRS camera shutter remote connector | 1 | ~10,000 VND | Connects to DSLR / Mirrorless remote port |
| **Decoupling Caps** | Electrolytic Capacitor 100µF / 35V+ | Low-ESR radial capacitor across `VMOT–GND` | 3 | ~5,000 VND / ea | Placed right at each TMC2209/A4988 driver |
| **Protection** | 5A Fuse + Main Rocker Switch | Inline blade fuse + 24V power switch | 1 | ~20,000 VND | Prevents short-circuit & back-EMF damage |

---

## 2. Complete ESP32-S3 Pinout Mapping

```
                               ESP32-S3 Pinout
                       ┌─────────────────────────┐
                       │          [USB]          │
         E-STOP Button │ GPIO 1           GPIO 4 │ Motor 0 (Azimuth) STEP
   Motor 0 (Azim) DIR  │ GPIO 5           GPIO 6 │ Motor 0 (Azim) ENABLE
  Motor 0 Endstop/Hall │ GPIO 7           GPIO 8 │ Motor 1 (Elevation) STEP
   Motor 1 (Elev) DIR  │ GPIO 9          GPIO 10 │ Motor 1 (Elev) ENABLE
  Motor 1 Endstop/Hall │ GPIO 11         GPIO 12 │ Motor 2 (Focus Z) STEP
   Motor 2 (Z) DIR     │ GPIO 13         GPIO 14 │ Motor 2 (Z) ENABLE
  TMC2209 UART1 TX     │ GPIO 15         GPIO 16 │ TMC2209 UART1 RX (1k resistor)
  Motor 2 Endstop/Hall │ GPIO 17         GPIO 18 │ Camera Shutter (Optocoupler)
  Camera Pre-Focus     │ GPIO 19         GPIO 21 │ Camera Flash Sync / ACK
  Status LED           │ GPIO 38             GND │ Ground
                       └─────────────────────────┘
```

---

## 3. Wiring Guidelines

### A. Stepper Driver Wiring
* **VMOT Protection Capacitor (Critical)**: Solder or mount a **100µF / 35V+ electrolytic capacitor** directly across `VMOT` and `GND` at each stepper driver socket (observe polarity!). Never disconnect motor wires while 24V power is on.
* **TMC2209 Single-Wire UART Bus**: Connect GPIO 15 (TX) and GPIO 16 (RX) with a $1\text{k}\Omega$ series resistor between TX and RX. Connect RX directly to the `PDN_UART` pin of all 3 TMC2209 drivers. Set MS1/MS2 jumpers for slave addresses:
  * Motor 0 (Azimuth): Address `0` (MS1=GND, MS2=GND)
  * Motor 1 (Elevation): Address `1` (MS1=VIO, MS2=GND)
  * Motor 2 (Focus Z): Address `2` (MS1=GND, MS2=VIO)
* **A4988 Generic Mode**: If using A4988, build with `pio run -e esp32s3_scanner_a4988` (sets `-DSCANNER_USE_TMC_UART=0`), connect STEP, DIR, and ENABLE pins directly, and leave UART pins unconnected.

### B. Endstop & Hall Effect Sensor Wiring
* **A3144 Hall Sensors**:
  * Pin 1 (VCC): Connect to **5V** (A3144 datasheet requires **4.5V–24V**; 3.3V is below spec and may fail). *Alternative*: Use 3.3V-rated Hall sensors such as **AH3362** or **SS41F** on 3.3V.
  * Pin 2 (GND): Connect to GND.
  * Pin 3 (OUT): Open-collector output — safe for ESP32-S3 3.3V GPIO as long as pull-up goes to **3.3V** (internal `INPUT_PULLUP` or external $10\text{k}\Omega$ to **3.3V**, never to 5V!).
  * *Trigger logic*: Active LOW when a magnet's South pole approaches within 2–5mm.
* **Mechanical Microswitches**:
  * Wire Common (C) to GND, Normally Closed (NC) to the GPIO pin.

### C. Camera Shutter Optocoupler (PC817)
* Anode: Connect to GPIO 18 via a $330\Omega$ current-limiting resistor.
* Cathode: Connect to ESP32 GND.
* Collector & Emitter: Connect to Camera Shutter Pin and Camera GND on the 2.5mm remote cable. Galvanic isolation guarantees zero risk to your camera circuitry.

---

## 4. Hardware Bring-Up & Flashing Checklist

1. **Flash Firmware to ESP32-S3**:
   * **PlatformIO**:
     * TMC2209 mode: `pio run -e esp32s3_scanner -t upload`
     * A4988 mode: `pio run -e esp32s3_scanner_a4988 -t upload`
   * **ESP-IDF (v5.x)**:
     ```bash
     cd firmware/esp32s3
     idf.py set-target esp32s3
     idf.py -p COM3 flash monitor
     ```
2. **USB-Only Smoke Test (Before Turning On 24V)**:
   * Plug ESP32-S3 into PC via USB (24V PSU **OFF**).
   * Check RPC communication: `python host-sdk/python/cli/mc_cli.py --port COM3 status`
   * Or start the WebSocket bridge (`launch_bridge.bat`, enter `COM3`) and connect the Web Dashboard to `ws://127.0.0.1:81`.
3. **24V Power-On & Motion Test**:
   * Verify `100µF` capacitors and `5A` fuse are installed, then power on 24V.
   * Test small low-speed jogs (`--deg 5`) and verify endstops trigger via `status` before running `home`.
   * *Note on E-STOP (GPIO 1)*: If an NC E-STOP button is wired between GPIO 1 and GND at boot, hardware E-STOP monitoring arms automatically and halts immediately if opened. If left unconnected during initial bare-board testing, it auto-arms as soon as GPIO 1 is pulled LOW.
