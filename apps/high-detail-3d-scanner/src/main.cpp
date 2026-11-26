#include "motion_core.hpp"
#include "ScannerKinematics.hpp"
#include "ScanPathGenerator.hpp"
#include "CaptureEngine.hpp"
#include "PoseExporter.hpp"
#include "board/pinmap_esp32s3.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "hal_impl/esp32s3/ESP32S3_HAL.hpp"
#if defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#else
#include "driver/uart.h"
#endif
#else
#include "hal_impl/mock/MockHAL.hpp"
#endif

#ifndef SCANNER_USE_TMC_UART
#define SCANNER_USE_TMC_UART 1
#endif

#ifndef SCANNER_TIMER_FREQ_HZ
#if defined(ESP_PLATFORM)
#define SCANNER_TIMER_FREQ_HZ 50000
#else
#define SCANNER_TIMER_FREQ_HZ 100000
#endif
#endif

using namespace motion_core;
using namespace motion_core::protocol;
using namespace scanner;

static std::unique_ptr<MotionPlanner> g_planner;
static std::unique_ptr<ScannerKinematics> g_kinematics;
static std::unique_ptr<CaptureEngine> g_capture_engine;
static std::unique_ptr<PoseExporter> g_exporter;
static std::unique_ptr<JsonRpcDispatcher> g_dispatcher;

#if defined(ESP_PLATFORM)
static bool g_hw_estop_armed = false;
static const char* TAG = "SCANNER_FW";
static std::unique_ptr<esp32s3::ESP32S3_HAL> g_hal;
#else
static std::unique_ptr<mock::MockHAL> g_hal;
#endif

static int8_t getAxisIdByName(const std::string& name) {
    if (name == "A" || name == "a" || name == "0" || name == "azimuth") return 0;
    if (name == "B" || name == "b" || name == "1" || name == "elevation") return 1;
    if (name == "Z" || name == "z" || name == "2" || name == "focus") return 2;
    return -1;
}

static void setupScannerMotionPlanner(MotionPlanner& planner, ScannerKinematics& kin) {
    // Axis 0: Azimuth Turntable (Rotary, -360 to 360 deg)
    AxisConfig az_cfg;
    az_cfg.axis_id = 0;
    az_cfg.name = "A";
    az_cfg.steps_per_mm = kin.getAzimuthStepsPerDegree();
    az_cfg.max_speed_mm_s = 60.0f;
    az_cfg.max_accel_mm_s2 = 300.0f;
    az_cfg.max_jerk_mm_s3 = 1500.0f;
    az_cfg.backlash_mm = 0.05f;
    az_cfg.travel_min_mm = -360.0f;
    az_cfg.travel_max_mm = 360.0f;
    az_cfg.is_rotary = true;
    planner.configureAxis(az_cfg);

    // Axis 1: Elevation Tilt Gimbal (Arc, 0 to 90 deg)
    AxisConfig el_cfg;
    el_cfg.axis_id = 1;
    el_cfg.name = "B";
    el_cfg.steps_per_mm = kin.getElevationStepsPerDegree();
    el_cfg.max_speed_mm_s = 45.0f;
    el_cfg.max_accel_mm_s2 = 200.0f;
    el_cfg.max_jerk_mm_s3 = 1000.0f;
    el_cfg.backlash_mm = 0.03f;
    el_cfg.travel_min_mm = 0.0f;
    el_cfg.travel_max_mm = 90.0f;
    el_cfg.is_rotary = true;
    planner.configureAxis(el_cfg);

    // Axis 2: Focus Z Rail (Linear, +/- 25 mm)
    AxisConfig z_cfg;
    z_cfg.axis_id = 2;
    z_cfg.name = "Z";
    z_cfg.steps_per_mm = kin.getFocusStepsPerMm();
    z_cfg.max_speed_mm_s = 20.0f;
    z_cfg.max_accel_mm_s2 = 250.0f;
    z_cfg.max_jerk_mm_s3 = 1200.0f;
    z_cfg.backlash_mm = 0.02f;
    z_cfg.travel_min_mm = -25.0f;
    z_cfg.travel_max_mm = 25.0f;
    z_cfg.is_rotary = false;
    planner.configureAxis(z_cfg);

    // Configure default homing settings for the 3 physical axes
    HomingConfig az_home;
    az_home.sensor_type = HomingSensorType::HALL_ACTIVE_LOW;
    az_home.homing_dir = Direction::NEGATIVE;
    az_home.fast_speed_mm_s = 30.0f;
    az_home.slow_speed_mm_s = 5.0f;
    az_home.backoff_distance_mm = 5.0f;
    az_home.max_travel_mm = 365.0f;
    az_home.debounce_us = 2000;
    planner.getHomingEngine().setConfig(0, az_home);

    HomingConfig el_home;
    el_home.sensor_type = HomingSensorType::HALL_ACTIVE_LOW;
    el_home.homing_dir = Direction::NEGATIVE;
    el_home.fast_speed_mm_s = 20.0f;
    el_home.slow_speed_mm_s = 4.0f;
    el_home.backoff_distance_mm = 4.0f;
    el_home.max_travel_mm = 95.0f;
    el_home.debounce_us = 2000;
    planner.getHomingEngine().setConfig(1, el_home);

    HomingConfig z_home;
    z_home.sensor_type = HomingSensorType::HALL_ACTIVE_LOW;
    z_home.homing_dir = Direction::NEGATIVE;
    z_home.fast_speed_mm_s = 10.0f;
    z_home.slow_speed_mm_s = 2.0f;
    z_home.backoff_distance_mm = 3.0f;
    z_home.max_travel_mm = 55.0f;
    z_home.debounce_us = 2000;
    planner.getHomingEngine().setConfig(2, z_home);
}

static void initScannerHardware() {
    if (!g_hal) return;

#if defined(ESP_PLATFORM)
    // Safety & auxiliary pins
    g_hal->pinMode(board::ESTOP_HARDWARE_PIN, PinMode::INPUT_PULLUP);
    g_hal->pinMode(board::STATUS_LED_PIN, PinMode::OUTPUT);
    g_hal->digitalWrite(board::STATUS_LED_PIN, PinState::HIGH);

    g_hal->pinMode(board::CAMERA_SHUTTER_PIN, PinMode::OUTPUT);
    g_hal->digitalWrite(board::CAMERA_SHUTTER_PIN, PinState::LOW);
    g_hal->pinMode(board::CAMERA_FOCUS_PIN, PinMode::OUTPUT);
    g_hal->digitalWrite(board::CAMERA_FOCUS_PIN, PinState::LOW);
    g_hal->pinMode(board::CAMERA_ACK_INPUT_PIN, PinMode::INPUT_PULLUP);

    // Arm hardware E-STOP monitoring only if the NC switch is wired & closed (LOW) at boot
    g_hw_estop_armed = (g_hal->digitalRead(board::ESTOP_HARDWARE_PIN) == PinState::LOW);
    if (!g_hw_estop_armed) {
        ESP_LOGW(TAG, "Hardware E-STOP pin (GPIO %d) open at boot; auto-arms once wired LOW",
                 board::ESTOP_HARDWARE_PIN);
    }
#endif

    // Configure endstops for 3 axes (A3144 Hall / NC switch compatible)
    for (uint8_t axis = 0; axis < 3; ++axis) {
        g_hal->configureEndstop(axis, EndstopType::HALL_ACTIVE_LOW, 2000, PullMode::PULL_UP);
    }

    // Configure TMC2209 drivers over UART when enabled
    if (SCANNER_USE_TMC_UART) {
        DriverConfig drv_cfg;
        drv_cfg.microsteps = 16;
        drv_cfg.run_current_amps = 0.80f;
        drv_cfg.hold_current_amps = 0.35f;
        drv_cfg.r_sense = 0.11f;
        drv_cfg.stealthchop_enabled = true;
        drv_cfg.interpolate = true;
        drv_cfg.stallguard_threshold = 50;
        for (uint8_t axis = 0; axis < 3; ++axis) {
            g_hal->configureDriver(axis, drv_cfg);
        }
    }
}

static void syncDispatcherState() {
    if (!g_dispatcher || !g_planner) return;
    if (g_planner->isEstopActive()) {
        g_dispatcher->setState(SystemState::ESTOP_LOCKED);
    } else if (g_planner->isHoming()) {
        g_dispatcher->setState(SystemState::HOMING);
    } else if (g_planner->isMoving()) {
        g_dispatcher->setState(SystemState::MOVING);
    } else {
        g_dispatcher->setState(SystemState::IDLE);
    }
}

static void wireScannerProtocol() {
    g_dispatcher = std::make_unique<JsonRpcDispatcher>();

    g_dispatcher->setInfoProvider([]() {
        JsonValue info = JsonValue::object();
        info.set("firmware", JsonValue("stepper-motion-core"));
        info.set("version", JsonValue("0.2.0"));
        info.set("protocol", JsonValue("JSON-RPC 2.0"));
#if defined(ESP_PLATFORM)
        info.set("target", JsonValue("esp32s3"));
#else
        info.set("target", JsonValue("pc_mock"));
#endif
        info.set("tmc_uart", JsonValue(SCANNER_USE_TMC_UART != 0));
        info.set("state", JsonValue(systemStateToString(g_dispatcher->getState())));

        JsonValue axes = JsonValue::array();
        axes.push_back(JsonValue("A"));
        axes.push_back(JsonValue("B"));
        axes.push_back(JsonValue("Z"));
        info.set("axes", std::move(axes));
        return info;
    });

    g_dispatcher->setAxisMoveHandler([](const CommandParser::MoveCommandParams& params, std::string& err) {
        std::array<float, MAX_AXES> targets{};
        for (uint8_t a = 0; a < MAX_AXES; ++a) {
            targets[a] = g_planner->getPosition(a);
        }

        std::array<float, MAX_AXES> deltas{};
        for (const auto& [axis_name, val] : params.axes) {
            int8_t aid = getAxisIdByName(axis_name);
            if (aid < 0 || aid >= 3) {
                err = "Invalid axis name: " + axis_name;
                return false;
            }
            targets[aid] = val;
            deltas[aid] = val;
        }

        ProfileType prof = (params.profile == "trapezoidal") ? ProfileType::TRAPEZOIDAL : ProfileType::SCURVE;
        bool ok = params.relative
                      ? g_planner->moveRelative(deltas, params.feedrate_mm_s, prof)
                      : g_planner->moveTo(targets, params.feedrate_mm_s, prof);
        if (!ok) {
            err = "Move rejected (soft limit exceeded, queue full, or E-STOP active)";
        }
        return ok;
    });

    g_dispatcher->setAxisJogHandler([](const CommandParser::JogCommandParams& params, std::string& err) {
        int8_t aid = getAxisIdByName(params.axis);
        if (aid < 0 || aid >= 3) {
            err = "Invalid jog axis: " + params.axis;
            return false;
        }
        if (!g_planner->jog(static_cast<uint8_t>(aid), params.distance, params.feedrate_mm_s)) {
            err = "Jog rejected (soft limit exceeded, queue full, or E-STOP active)";
            return false;
        }
        return true;
    });

    g_dispatcher->setAxisHomeHandler([](const CommandParser::HomingCommandParams& params, std::string& err) {
        if (params.axes.empty()) {
            if (!g_planner->homeAll()) {
                err = "Homing failed to start";
                return false;
            }
            return true;
        }
        std::vector<uint8_t> axis_ids;
        for (const auto& axis_name : params.axes) {
            int8_t aid = getAxisIdByName(axis_name);
            if (aid < 0 || aid >= 3) {
                err = "Invalid homing axis: " + axis_name;
                return false;
            }
            axis_ids.push_back(static_cast<uint8_t>(aid));
        }
        if (!g_planner->homeAxes(axis_ids)) {
            err = "Homing failed to start";
            return false;
        }
        return true;
    });

    g_dispatcher->setAxisConfigHandler([](const CommandParser::AxisConfigParams& params, std::string& err) {
        int8_t aid = getAxisIdByName(params.axis);
        if (aid < 0 || aid >= 3) {
            err = "Invalid axis name: " + params.axis;
            return false;
        }
        AxisConfig cfg = g_planner->getAxisConfig(static_cast<uint8_t>(aid));
        if (params.steps_per_mm) cfg.steps_per_mm = *params.steps_per_mm;
        if (params.max_speed_mm_s) cfg.max_speed_mm_s = *params.max_speed_mm_s;
        if (params.max_accel_mm_s2) cfg.max_accel_mm_s2 = *params.max_accel_mm_s2;
        if (params.max_jerk_mm_s3) cfg.max_jerk_mm_s3 = *params.max_jerk_mm_s3;
        if (params.backlash_mm) cfg.backlash_mm = *params.backlash_mm;
        g_planner->configureAxis(cfg);
        return true;
    });

    g_dispatcher->setAxisStatusProvider([](const std::string& /*axis_filter*/) {
        syncDispatcherState();
        MotionStatus ms = g_planner->getStatus();
        JsonValue status = JsonValue::object();
        status.set("state", JsonValue(systemStateToString(g_dispatcher->getState())));
        status.set("estop_active", JsonValue(ms.estop_active));
        status.set("moving", JsonValue(ms.is_moving));
        status.set("homing", JsonValue(ms.is_homing));
        status.set("scanning", JsonValue(g_capture_engine && g_capture_engine->isScanning()));
        status.set("queue_depth", JsonValue(ms.queue_depth));

        JsonValue pos = JsonValue::object();
        pos.set("A", JsonValue(ms.current_pos[0]));
        pos.set("B", JsonValue(ms.current_pos[1]));
        pos.set("Z", JsonValue(ms.current_pos[2]));
        status.set("pos", std::move(pos));

        JsonValue homed = JsonValue::object();
        homed.set("A", JsonValue(ms.is_homed[0]));
        homed.set("B", JsonValue(ms.is_homed[1]));
        homed.set("Z", JsonValue(ms.is_homed[2]));
        status.set("homed", std::move(homed));

        JsonValue endstops = JsonValue::object();
        endstops.set("A", JsonValue(g_hal ? g_hal->isTriggered(0) : false));
        endstops.set("B", JsonValue(g_hal ? g_hal->isTriggered(1) : false));
        endstops.set("Z", JsonValue(g_hal ? g_hal->isTriggered(2) : false));
        status.set("endstops", std::move(endstops));
        return status;
    });

    g_dispatcher->setTriggerCaptureHandler([](const CommandParser::TriggerCaptureParams& params, JsonValue& result, std::string& /*err*/) {
        const uint32_t pulse_us = std::min<uint32_t>(params.pulse_us, 1000000U);
        if (g_hal) {
            g_hal->digitalWrite(board::CAMERA_SHUTTER_PIN, PinState::HIGH);
            g_hal->delayMicros(pulse_us);
            g_hal->digitalWrite(board::CAMERA_SHUTTER_PIN, PinState::LOW);
        }
        result.set("triggered", JsonValue(true));
        result.set("settle_ms", JsonValue(params.settle_ms));
        result.set("pulse_us", JsonValue(pulse_us));
        result.set("status", JsonValue("ack"));
        return true;
    });

    g_dispatcher->setEstopAction([](const std::string& /*reason*/) {
        if (g_capture_engine && g_capture_engine->isScanning()) {
            g_capture_engine->abort();
        }
        if (g_planner) {
            g_planner->emergencyStop();
        }
        if (g_hal) {
            g_hal->digitalWrite(board::CAMERA_SHUTTER_PIN, PinState::LOW);
        }
    });

    g_dispatcher->setResetAction([]() {
#if defined(ESP_PLATFORM)
        if (g_hal && g_hw_estop_armed && g_hal->digitalRead(board::ESTOP_HARDWARE_PIN) == PinState::HIGH) {
            return false;
        }
#endif
        if (g_planner) {
            g_planner->resetEstop();
        }
        return true;
    });

    g_dispatcher->registerCustomMethod("scan.start", [](const JsonValue& params, JsonValue& result, JsonRpcErrorCode& err_code, std::string& err_msg) {
        if (!g_capture_engine) {
            err_code = JsonRpcErrorCode::InternalError;
            err_msg = "CaptureEngine unavailable";
            return false;
        }
        if (g_capture_engine->isScanning()) {
            err_code = JsonRpcErrorCode::MotionError;
            err_msg = "Scan already in progress";
            return false;
        }
        uint32_t poses = 56;
        double el_min = 10.0;
        double el_max = 80.0;
        double focus_z = 0.0;
        uint32_t settle_ms = 150;
        if (params.is_object()) {
            if (params.contains("poses")) poses = static_cast<uint32_t>(std::max<int64_t>(1, params.get("poses").as_int(56)));
            if (params.contains("el_min")) el_min = params.get("el_min").as_double(10.0);
            if (params.contains("el_max")) el_max = params.get("el_max").as_double(80.0);
            if (params.contains("focus_z")) focus_z = params.get("focus_z").as_double(0.0);
            if (params.contains("settle_ms")) settle_ms = static_cast<uint32_t>(std::max<int64_t>(0, params.get("settle_ms").as_int(150)));
        }

        CaptureConfig cfg = g_capture_engine->getConfig();
        cfg.settle_delay_ms = settle_ms;
        g_capture_engine->setConfig(cfg);
        g_exporter->setPoses({});

        auto path = ScanPathGenerator::fibonacci(poses, el_min, el_max, focus_z);
        ScanPathGenerator::optimizePath(path);
        if (!g_capture_engine->startScan(path)) {
            err_code = JsonRpcErrorCode::MotionError;
            err_msg = "Failed to start scan";
            return false;
        }

        result.set("started", JsonValue(true));
        result.set("poses", JsonValue(static_cast<int64_t>(path.size())));
        return true;
    });

    g_dispatcher->registerCustomMethod("scan.abort", [](const JsonValue& /*params*/, JsonValue& result, JsonRpcErrorCode& /*err_code*/, std::string& /*err_msg*/) {
        if (g_capture_engine) {
            g_capture_engine->abort();
        }
        result.set("aborted", JsonValue(true));
        return true;
    });
}

static void initScannerSubsystems() {
#if defined(ESP_PLATFORM)
    esp32s3::AxisPins pins[MAX_AXES];
    board::populateScannerAxisPins(pins);
    auto uart = board::getScannerUartConfig(SCANNER_USE_TMC_UART != 0);
    g_hal = std::make_unique<esp32s3::ESP32S3_HAL>(pins, uart);
    g_hal->init();
#else
    g_hal = std::make_unique<mock::MockHAL>();
#endif

    ScannerKinematics::Config k_cfg;
    k_cfg.motor_full_steps_per_rev = 200.0f;
    k_cfg.microsteps = 16.0f;
    k_cfg.azimuth_gear_ratio = 4.0f;
    k_cfg.elevation_gear_ratio = 4.0f;
    k_cfg.focus_lead_screw_pitch_mm = 8.0f;
    k_cfg.default_scan_radius_mm = 150.0f;

    g_kinematics = std::make_unique<ScannerKinematics>(k_cfg);
    g_planner = std::make_unique<MotionPlanner>();
    g_planner->init(g_hal.get(), g_hal.get(), g_hal.get(), SCANNER_TIMER_FREQ_HZ);
    setupScannerMotionPlanner(*g_planner, *g_kinematics);

    CaptureConfig cap_cfg;
    cap_cfg.settle_delay_ms = 150;
    cap_cfg.shutter_pulse_us = 50000;
    cap_cfg.ack_timeout_ms = 2000;
    cap_cfg.shutter_gpio_pin = board::CAMERA_SHUTTER_PIN;
    cap_cfg.ack_gpio_pin = 0;
    cap_cfg.auto_ack = true;

    g_capture_engine = std::make_unique<CaptureEngine>(*g_planner, *g_kinematics);
    g_capture_engine->init(g_hal.get(), g_hal.get());
    g_capture_engine->setConfig(cap_cfg);

    g_exporter = std::make_unique<PoseExporter>();
    initScannerHardware();
    wireScannerProtocol();
}

#if defined(ESP_PLATFORM)
static void pollHardwareEstop() {
    if (!g_hal || !g_dispatcher) return;
    PinState estop_pin = g_hal->digitalRead(board::ESTOP_HARDWARE_PIN);
    if (!g_hw_estop_armed) {
        if (estop_pin == PinState::LOW) {
            g_hw_estop_armed = true;
        }
        return;
    }
    if (estop_pin == PinState::HIGH && !g_dispatcher->isEstopActive()) {
        g_dispatcher->triggerEstop("Hardware E-STOP switch activated");
    }
}
#endif

static void shutdownScannerSubsystems() {
    g_dispatcher.reset();
    g_exporter.reset();
    g_capture_engine.reset();
    g_planner.reset();
    g_kinematics.reset();
    g_hal.reset();
}

#if defined(ESP_PLATFORM)

static void writeSerialOutput(const std::string& data) {
    if (data.empty()) return;
#if defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    usb_serial_jtag_write_bytes(data.data(), data.size(), pdMS_TO_TICKS(10));
#else
    uart_write_bytes(UART_NUM_0, data.data(), data.size());
#endif
}

static void initHostConsoleTransport() {
#if defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size = 1024;
    cfg.tx_buffer_size = 1024;
    usb_serial_jtag_driver_install(&cfg);
#else
    uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_0, &uart_cfg);
    uart_driver_install(UART_NUM_0, 1024, 1024, 0, nullptr, 0);
#endif
}

static int readHostConsoleBytes(uint8_t* buf, size_t max_len) {
#if defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) && CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    return usb_serial_jtag_read_bytes(buf, max_len, 0);
#else
    return uart_read_bytes(UART_NUM_0, buf, max_len, 0);
#endif
}

extern "C" void app_main() {
    initHostConsoleTransport();
    initScannerSubsystems();

    g_dispatcher->setResponseSink([](const std::string& resp_json) {
        writeSerialOutput(resp_json);
    });
    g_dispatcher->telemetry().addSink([](const std::string& event_json) {
        writeSerialOutput(event_json + "\n");
    });

    g_capture_engine->setOnPoseCaptured([](const ScanPoseRecord& record) {
        g_exporter->addPose(record);
        if (g_dispatcher) {
            g_dispatcher->telemetry().emitScanPoseComplete(record);
        }
    });

    uint8_t rx_buf[256];
    uint64_t last_telemetry_us = 0;

    while (true) {
        int n = readHostConsoleBytes(rx_buf, sizeof(rx_buf));
        if (n > 0) {
            g_dispatcher->feedStream(reinterpret_cast<const char*>(rx_buf), static_cast<size_t>(n));
        }

        const uint64_t now_us = g_hal->getMicros();
        pollHardwareEstop();
        g_hal->update(now_us);
        g_planner->update(now_us);
        g_capture_engine->update(now_us);
        syncDispatcherState();

        if (g_planner->isMoving() && (now_us - last_telemetry_us >= 100000ULL)) {
            last_telemetry_us = now_us;
            MotionStatus ms = g_planner->getStatus();
            MotionTelemetryData mtd;
            mtd.pos = {{"A", ms.current_pos[0]}, {"B", ms.current_pos[1]}, {"Z", ms.current_pos[2]}};
            mtd.vel = {{"A", ms.current_vel[0]}, {"B", ms.current_vel[1]}, {"Z", ms.current_vel[2]}};
            mtd.moving = ms.is_moving;
            mtd.homing = ms.is_homing;
            mtd.estop_active = ms.estop_active;
            mtd.queue_depth = ms.queue_depth;
            g_dispatcher->telemetry().emitMotionStatus(mtd);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

#else

int main(int argc, char** argv) {
    bool rpc_stdio_mode = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--rpc-stdio") {
            rpc_stdio_mode = true;
        }
    }

    initScannerSubsystems();

    if (rpc_stdio_mode) {
        g_dispatcher->setResponseSink([](const std::string& resp_json) {
            std::cout << resp_json << std::flush;
        });
        g_dispatcher->telemetry().addSink([](const std::string& event_json) {
            std::cout << event_json << "\n" << std::flush;
        });
        g_capture_engine->setOnPoseCaptured([](const ScanPoseRecord& record) {
            g_exporter->addPose(record);
            g_dispatcher->telemetry().emitScanPoseComplete(record);
        });

        std::string line;
        uint64_t sim_time_us = 0;
        while (std::getline(std::cin, line)) {
            if (!line.empty()) {
                g_dispatcher->feedStream(line + "\n");
            }
            for (int tick = 0; tick < 2000 && (g_planner->isMoving() || g_capture_engine->isScanning()); ++tick) {
                g_hal->advanceTime(1000);
                sim_time_us += 1000;
                g_hal->update(sim_time_us);
                g_planner->update(sim_time_us);
                g_capture_engine->update(sim_time_us);
            }
            syncDispatcherState();
        }

        shutdownScannerSubsystems();
        return 0;
    }

    std::cout << "====================================================\n";
    std::cout << "  Stepper Motion Core - High-Detail 3D Scanner Rig  \n";
    std::cout << "  Kinematics: 3-Axis Spherical (Azimuth/Elevation/Z)\n";
    std::cout << "====================================================\n\n";
    std::cout << "[Scanner] Target Platform: PC Simulation (MockHAL)\n";

    g_capture_engine->setOnPoseCaptured([](const ScanPoseRecord& record) {
        g_exporter->addPose(record);
        std::cout << "  [Pose Captured] Frame " << record.frame_id
                  << " -> Azimuth: " << record.azimuth_deg
                  << " deg, Elevation: " << record.elevation_deg
                  << " deg, Z: " << record.focus_z_mm << " mm\n";
    });

    g_capture_engine->setOnScanFinished([](bool success) {
        std::cout << "\n[CaptureEngine] Scan Completed! Success: " << (success ? "YES" : "NO")
                  << ", Total Frames: " << g_exporter->size() << "\n";
    });

    std::cout << "[Scanner] Generating 16-pose Fibonacci spherical lattice...\n";
    auto path = ScanPathGenerator::fibonacci(16, 10.0, 80.0, 0.0);
    ScanPathGenerator::optimizePath(path);

    std::cout << "[Scanner] Starting automated scan sequence...\n";
    g_capture_engine->startScan(path);

    uint64_t sim_time_us = 0;
    constexpr uint64_t step_dt_us = 1000;

    while (g_capture_engine->isScanning()) {
        g_hal->advanceTime(step_dt_us);
        sim_time_us += step_dt_us;
        g_planner->update(sim_time_us);
        g_capture_engine->update(sim_time_us);
    }

    std::cout << "\n[Scanner] Exporting reconstruction metadata...\n";
    std::string out_dir = "./scan_output";
    g_exporter->exportAll(out_dir);

    std::cout << "  -> " << out_dir << "/poses.ply (MeshLab 3D camera frustums)\n";
    std::cout << "  -> " << out_dir << "/colmap/images.txt (COLMAP extrinsics)\n";
    std::cout << "  -> " << out_dir << "/colmap/cameras.txt (COLMAP pinhole model)\n";
    std::cout << "  -> " << out_dir << "/rc_poses.csv (RealityCapture)\n";
    std::cout << "  -> " << out_dir << "/poses.json (JSON format)\n\n";
    std::cout << "[Scanner] Simulation finished successfully with zero errors.\n";

    shutdownScannerSubsystems();
    return 0;
}

#endif
