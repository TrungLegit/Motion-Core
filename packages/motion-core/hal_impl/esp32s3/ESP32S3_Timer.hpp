#pragma once

#include "hal/ITimerHAL.hpp"

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "rom/ets_sys.h"
#if __has_include("driver/gptimer.h")
#include "driver/gptimer.h"
#define MOTION_CORE_HAS_GPTIMER 1
#else
#define MOTION_CORE_HAS_GPTIMER 0
#endif
#include <unordered_map>
#include <mutex>
#include <memory>

namespace motion_core {
namespace esp32s3 {

struct EspTimerEntry {
    TimerHandle handle{INVALID_TIMER_HANDLE};
    esp_timer_handle_t esp_timer{nullptr};
#if MOTION_CORE_HAS_GPTIMER
    gptimer_handle_t gptimer{nullptr};
#endif
    TimerCallback callback;
    bool is_periodic{false};
    bool is_gptimer{false};
    bool active{false};
    uint32_t period_us{0};
};

/**
 * @brief High-resolution timer HAL for ESP32-S3 (Xtensa Dual-Core 240MHz).
 * Uses ESP-IDF v5 hardware GPTimer (1 MHz / 1 us resolution) for periodic step ISR
 * generation when available, and esp_timer for one-shot timers / fallback.
 */
class ESP32S3_Timer : public ITimerHAL {
public:
    ESP32S3_Timer() = default;
    virtual ~ESP32S3_Timer() {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& [h, entry] : timers_) {
            (void)h;
            destroyEntry(*entry);
        }
        timers_.clear();
    }

    uint64_t getMicros() const override {
        return static_cast<uint64_t>(esp_timer_get_time());
    }

    uint32_t getMillis() const override {
        return static_cast<uint32_t>(esp_timer_get_time() / 1000);
    }

    TimerHandle createPeriodicTimer(uint32_t period_us, TimerCallback cb) override {
        if (period_us == 0 || !cb) return INVALID_TIMER_HANDLE;
        return allocateTimer(period_us, cb, true);
    }

    TimerHandle createOneShotTimer(uint32_t delay_us, TimerCallback cb) override {
        if (!cb) return INVALID_TIMER_HANDLE;
        return allocateTimer(delay_us, cb, false);
    }

    bool cancelTimer(TimerHandle handle) override {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = timers_.find(handle);
        if (it != timers_.end()) {
            destroyEntry(*it->second);
            timers_.erase(it);
            return true;
        }
        return false;
    }

    bool setTimerPeriod(TimerHandle handle, uint32_t period_us) override {
        if (period_us == 0) return false;
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = timers_.find(handle);
        if (it == timers_.end() || !it->second->is_periodic) {
            return false;
        }

        auto& entry = *it->second;
#if MOTION_CORE_HAS_GPTIMER
        if (entry.is_gptimer && entry.gptimer) {
            if (entry.active) {
                gptimer_stop(entry.gptimer);
                entry.active = false;
            }
            gptimer_set_raw_count(entry.gptimer, 0);
            gptimer_alarm_config_t alarm_cfg = {};
            alarm_cfg.reload_count = 0;
            alarm_cfg.alarm_count = period_us;
            alarm_cfg.flags.auto_reload_on_alarm = true;
            if (gptimer_set_alarm_action(entry.gptimer, &alarm_cfg) != ESP_OK) {
                return false;
            }
            if (gptimer_start(entry.gptimer) != ESP_OK) {
                return false;
            }
            entry.period_us = period_us;
            entry.active = true;
            return true;
        }
#endif
        if (entry.esp_timer) {
            esp_timer_stop(entry.esp_timer);
            esp_err_t err = esp_timer_start_periodic(entry.esp_timer, period_us);
            if (err == ESP_OK) {
                entry.period_us = period_us;
                entry.active = true;
                return true;
            }
        }
        return false;
    }

    bool isTimerActive(TimerHandle handle) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = timers_.find(handle);
        if (it == timers_.end()) {
            return false;
        }
        const auto& entry = *it->second;
#if MOTION_CORE_HAS_GPTIMER
        if (entry.is_gptimer) {
            return entry.active;
        }
#endif
        if (entry.esp_timer) {
            return esp_timer_is_active(entry.esp_timer);
        }
        return false;
    }

    void delayMicros(uint32_t us) override {
        esp_rom_delay_us(us);
    }

private:
    static void espTimerCallbackThunk(void* arg) {
        auto* entry = static_cast<EspTimerEntry*>(arg);
        if (entry && entry->callback) {
            entry->callback();
        }
    }

#if MOTION_CORE_HAS_GPTIMER
    static bool gptimerAlarmThunk(gptimer_handle_t /*timer*/,
                                  const gptimer_alarm_event_data_t* /*edata*/,
                                  void* user_ctx) {
        auto* entry = static_cast<EspTimerEntry*>(user_ctx);
        if (entry && entry->callback) {
            entry->callback();
        }
        return false;
    }
#endif

    static void destroyEntry(EspTimerEntry& entry) {
#if MOTION_CORE_HAS_GPTIMER
        if (entry.is_gptimer && entry.gptimer) {
            if (entry.active) {
                gptimer_stop(entry.gptimer);
                entry.active = false;
            }
            gptimer_disable(entry.gptimer);
            gptimer_del_timer(entry.gptimer);
            entry.gptimer = nullptr;
        }
#endif
        if (entry.esp_timer) {
            esp_timer_stop(entry.esp_timer);
            esp_timer_delete(entry.esp_timer);
            entry.esp_timer = nullptr;
            entry.active = false;
        }
    }

    TimerHandle allocateTimer(uint32_t time_us, TimerCallback cb, bool periodic) {
        std::lock_guard<std::mutex> lock(mutex_);
        TimerHandle handle = next_handle_++;

        auto entry = std::make_unique<EspTimerEntry>();
        entry->handle = handle;
        entry->callback = std::move(cb);
        entry->is_periodic = periodic;
        entry->period_us = time_us;

#if MOTION_CORE_HAS_GPTIMER
        if (periodic) {
            gptimer_config_t timer_cfg = {};
            timer_cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
            timer_cfg.direction = GPTIMER_COUNT_UP;
            timer_cfg.resolution_hz = 1000000; // 1 MHz = 1 us per tick

            if (gptimer_new_timer(&timer_cfg, &entry->gptimer) == ESP_OK) {
                gptimer_event_callbacks_t cbs = {};
                cbs.on_alarm = &ESP32S3_Timer::gptimerAlarmThunk;

                if (gptimer_register_event_callbacks(entry->gptimer, &cbs, entry.get()) == ESP_OK &&
                    gptimer_enable(entry->gptimer) == ESP_OK) {
                    gptimer_alarm_config_t alarm_cfg = {};
                    alarm_cfg.reload_count = 0;
                    alarm_cfg.alarm_count = time_us;
                    alarm_cfg.flags.auto_reload_on_alarm = true;

                    if (gptimer_set_alarm_action(entry->gptimer, &alarm_cfg) == ESP_OK &&
                        gptimer_start(entry->gptimer) == ESP_OK) {
                        entry->is_gptimer = true;
                        entry->active = true;
                        timers_[handle] = std::move(entry);
                        return handle;
                    }
                    gptimer_disable(entry->gptimer);
                }
                gptimer_del_timer(entry->gptimer);
                entry->gptimer = nullptr;
            }
        }
#endif

        esp_timer_create_args_t args = {};
        args.callback = &ESP32S3_Timer::espTimerCallbackThunk;
        args.arg = entry.get();
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "motion_timer";

        esp_err_t err = esp_timer_create(&args, &entry->esp_timer);
        if (err != ESP_OK) {
            return INVALID_TIMER_HANDLE;
        }

        if (periodic) {
            err = esp_timer_start_periodic(entry->esp_timer, time_us);
        } else {
            err = esp_timer_start_once(entry->esp_timer, time_us);
        }

        if (err != ESP_OK) {
            esp_timer_delete(entry->esp_timer);
            return INVALID_TIMER_HANDLE;
        }

        entry->active = true;
        timers_[handle] = std::move(entry);
        return handle;
    }

    mutable std::mutex mutex_;
    TimerHandle next_handle_ = 1;
    std::unordered_map<TimerHandle, std::unique_ptr<EspTimerEntry>> timers_;
};

} // namespace esp32s3
} // namespace motion_core

#else

// Host/Stub fallback for PC compilation when ESP-IDF is not present
#include <chrono>
#include <thread>

namespace motion_core {
namespace esp32s3 {

class ESP32S3_Timer : public ITimerHAL {
public:
    ESP32S3_Timer() : start_time_(std::chrono::steady_clock::now()) {}
    virtual ~ESP32S3_Timer() = default;

    uint64_t getMicros() const override {
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(now - start_time_).count();
    }

    uint32_t getMillis() const override {
        return static_cast<uint32_t>(getMicros() / 1000);
    }

    TimerHandle createPeriodicTimer(uint32_t /*period_us*/, TimerCallback /*cb*/) override {
        return 1;
    }

    TimerHandle createOneShotTimer(uint32_t /*delay_us*/, TimerCallback /*cb*/) override {
        return 2;
    }

    bool cancelTimer(TimerHandle /*handle*/) override {
        return true;
    }

    bool setTimerPeriod(TimerHandle /*handle*/, uint32_t /*period_us*/) override {
        return true;
    }

    bool isTimerActive(TimerHandle /*handle*/) const override {
        return false;
    }

    void delayMicros(uint32_t us) override {
        std::this_thread::sleep_for(std::chrono::microseconds(us));
    }

private:
    std::chrono::steady_clock::time_point start_time_;
};

} // namespace esp32s3
} // namespace motion_core

#endif
