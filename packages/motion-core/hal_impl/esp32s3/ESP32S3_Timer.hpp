#pragma once

#include "hal/ITimerHAL.hpp"

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#if __has_include("driver/gptimer.h")
#include "driver/gptimer.h"
#define MOTION_CORE_HAS_GPTIMER 1
#else
#define MOTION_CORE_HAS_GPTIMER 0
#endif
#include <atomic>
#include <utility>

namespace motion_core {
namespace esp32s3 {

struct EspTimerEntry {
    bool in_use{false};
    TimerHandle handle{INVALID_TIMER_HANDLE};
    esp_timer_handle_t esp_timer{nullptr};
#if MOTION_CORE_HAS_GPTIMER
    gptimer_handle_t gptimer{nullptr};
#endif
    TimerCallback callback;
    bool is_periodic{false};
    bool is_gptimer{false};
    std::atomic<bool> active{false};
    std::atomic<uint32_t> period_us{0};
};

/**
 * @brief High-resolution, ISR-safe timer HAL for ESP32-S3 (Xtensa Dual-Core 240MHz).
 * Uses ESP-IDF v5 hardware GPTimer (1 MHz / 1 us resolution) for periodic step ISR
 * generation when available, and esp_timer for one-shot timers / fallback.
 *
 * Slot storage is fixed-size and heap-free on the hot path so setTimerPeriod() and
 * isTimerActive() can execute safely from both task and hardware timer ISR contexts
 * without std::mutex, std::unordered_map, malloc/new, division, or sqrt.
 */
class ESP32S3_Timer : public ITimerHAL {
public:
    static constexpr size_t MAX_TIMERS = 8;

    ESP32S3_Timer() = default;
    virtual ~ESP32S3_Timer() {
        for (size_t i = 0; i < MAX_TIMERS; ++i) {
            EspTimerEntry snapshot;
            bool should_destroy = false;
            portENTER_CRITICAL_SAFE(&spinlock_);
            if (slots_[i].in_use) {
                snapshot.esp_timer = slots_[i].esp_timer;
#if MOTION_CORE_HAS_GPTIMER
                snapshot.gptimer = slots_[i].gptimer;
#endif
                snapshot.is_gptimer = slots_[i].is_gptimer;
                snapshot.active.store(slots_[i].active.load(std::memory_order_relaxed), std::memory_order_relaxed);
                slots_[i].in_use = false;
                slots_[i].handle = INVALID_TIMER_HANDLE;
                slots_[i].esp_timer = nullptr;
#if MOTION_CORE_HAS_GPTIMER
                slots_[i].gptimer = nullptr;
#endif
                slots_[i].is_gptimer = false;
                slots_[i].active.store(false, std::memory_order_relaxed);
                slots_[i].callback = nullptr;
                should_destroy = true;
            }
            portEXIT_CRITICAL_SAFE(&spinlock_);

            if (should_destroy) {
                destroyHandles(snapshot);
            }
        }
    }

    uint64_t getMicros() const override {
        return static_cast<uint64_t>(esp_timer_get_time());
    }

    uint32_t getMillis() const override {
        return static_cast<uint32_t>(esp_timer_get_time() / 1000);
    }

    TimerHandle createPeriodicTimer(uint32_t period_us, TimerCallback cb) override {
        if (period_us == 0 || !cb) return INVALID_TIMER_HANDLE;
        return allocateTimer(period_us, std::move(cb), true);
    }

    TimerHandle createOneShotTimer(uint32_t delay_us, TimerCallback cb) override {
        if (!cb) return INVALID_TIMER_HANDLE;
        return allocateTimer(delay_us, std::move(cb), false);
    }

    bool cancelTimer(TimerHandle handle) override {
        if (handle < 1 || handle > MAX_TIMERS) {
            return false;
        }
        const size_t idx = static_cast<size_t>(handle - 1);
        EspTimerEntry snapshot;
        bool found = false;

        portENTER_CRITICAL_SAFE(&spinlock_);
        EspTimerEntry& slot = slots_[idx];
        if (slot.in_use && slot.handle == handle) {
            snapshot.esp_timer = slot.esp_timer;
#if MOTION_CORE_HAS_GPTIMER
            snapshot.gptimer = slot.gptimer;
#endif
            snapshot.is_gptimer = slot.is_gptimer;
            snapshot.active.store(slot.active.load(std::memory_order_relaxed), std::memory_order_relaxed);
            slot.in_use = false;
            slot.handle = INVALID_TIMER_HANDLE;
            slot.esp_timer = nullptr;
#if MOTION_CORE_HAS_GPTIMER
            slot.gptimer = nullptr;
#endif
            slot.is_gptimer = false;
            slot.active.store(false, std::memory_order_relaxed);
            slot.callback = nullptr;
            found = true;
        }
        portEXIT_CRITICAL_SAFE(&spinlock_);

        if (found) {
            destroyHandles(snapshot);
        }
        return found;
    }

    bool IRAM_ATTR setTimerPeriod(TimerHandle handle, uint32_t period_us) override {
        if (period_us == 0 || handle < 1 || handle > MAX_TIMERS) {
            return false;
        }
        const size_t idx = static_cast<size_t>(handle - 1);

        bool valid = false;
        bool is_gpt = false;
#if MOTION_CORE_HAS_GPTIMER
        gptimer_handle_t gpt = nullptr;
#endif
        esp_timer_handle_t espt = nullptr;

        portENTER_CRITICAL_SAFE(&spinlock_);
        const EspTimerEntry& slot = slots_[idx];
        if (slot.in_use && slot.handle == handle && slot.is_periodic) {
            valid = true;
            is_gpt = slot.is_gptimer;
#if MOTION_CORE_HAS_GPTIMER
            gpt = slot.gptimer;
#endif
            espt = slot.esp_timer;
        }
        portEXIT_CRITICAL_SAFE(&spinlock_);

        if (!valid) {
            return false;
        }

#if MOTION_CORE_HAS_GPTIMER
        if (is_gpt && gpt != nullptr) {
            // Update running GPTimer compare alarm in-place (ISR-safe in ESP-IDF v5)
            // without stopping/restarting the timer or acquiring std::mutex.
            gptimer_alarm_config_t alarm_cfg = {};
            alarm_cfg.reload_count = 0;
            alarm_cfg.alarm_count = period_us;
            alarm_cfg.flags.auto_reload_on_alarm = true;
            if (gptimer_set_alarm_action(gpt, &alarm_cfg) != ESP_OK) {
                return false;
            }
            slots_[idx].period_us.store(period_us, std::memory_order_relaxed);
            return true;
        }
#endif

        // esp_timer stop/start APIs are task-context only
        if (xPortInIsrContext()) {
            return false;
        }
        if (espt != nullptr) {
            esp_timer_stop(espt);
            if (esp_timer_start_periodic(espt, period_us) == ESP_OK) {
                slots_[idx].period_us.store(period_us, std::memory_order_relaxed);
                slots_[idx].active.store(true, std::memory_order_relaxed);
                return true;
            }
        }
        return false;
    }

    bool IRAM_ATTR isTimerActive(TimerHandle handle) const override {
        if (handle < 1 || handle > MAX_TIMERS) {
            return false;
        }
        const size_t idx = static_cast<size_t>(handle - 1);

        bool valid = false;
        bool is_gpt = false;
        bool cached_active = false;
        esp_timer_handle_t espt = nullptr;

        portENTER_CRITICAL_SAFE(&spinlock_);
        const EspTimerEntry& slot = slots_[idx];
        if (slot.in_use && slot.handle == handle) {
            valid = true;
            is_gpt = slot.is_gptimer;
            cached_active = slot.active.load(std::memory_order_relaxed);
            espt = slot.esp_timer;
        }
        portEXIT_CRITICAL_SAFE(&spinlock_);

        if (!valid) {
            return false;
        }
        if (is_gpt || xPortInIsrContext()) {
            return cached_active;
        }
        if (espt != nullptr) {
            return esp_timer_is_active(espt);
        }
        return false;
    }

    void delayMicros(uint32_t us) override {
        esp_rom_delay_us(us);
    }

private:
    static void espTimerCallbackThunk(void* arg) {
        auto* entry = static_cast<EspTimerEntry*>(arg);
        if (entry && entry->in_use && entry->callback) {
            entry->callback();
        }
    }

#if MOTION_CORE_HAS_GPTIMER
    static bool IRAM_ATTR gptimerAlarmThunk(gptimer_handle_t /*timer*/,
                                            const gptimer_alarm_event_data_t* /*edata*/,
                                            void* user_ctx) {
        auto* entry = static_cast<EspTimerEntry*>(user_ctx);
        if (entry && entry->in_use && entry->callback) {
            entry->callback();
        }
        return false;
    }
#endif

    static void destroyHandles(EspTimerEntry& entry) {
#if MOTION_CORE_HAS_GPTIMER
        if (entry.is_gptimer && entry.gptimer) {
            if (entry.active.load(std::memory_order_relaxed)) {
                gptimer_stop(entry.gptimer);
                entry.active.store(false, std::memory_order_relaxed);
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
            entry.active.store(false, std::memory_order_relaxed);
        }
    }

    TimerHandle allocateTimer(uint32_t time_us, TimerCallback cb, bool periodic) {
        size_t slot_idx = MAX_TIMERS;
        TimerHandle handle = INVALID_TIMER_HANDLE;

        portENTER_CRITICAL_SAFE(&spinlock_);
        for (size_t i = 0; i < MAX_TIMERS; ++i) {
            if (!slots_[i].in_use) {
                slots_[i].in_use = true;
                handle = static_cast<TimerHandle>(i + 1);
                slots_[i].handle = handle;
                slots_[i].is_periodic = periodic;
                slots_[i].is_gptimer = false;
                slots_[i].esp_timer = nullptr;
#if MOTION_CORE_HAS_GPTIMER
                slots_[i].gptimer = nullptr;
#endif
                slots_[i].active.store(false, std::memory_order_relaxed);
                slots_[i].period_us.store(time_us, std::memory_order_relaxed);
                slots_[i].callback = std::move(cb);
                slot_idx = i;
                break;
            }
        }
        portEXIT_CRITICAL_SAFE(&spinlock_);

        if (slot_idx >= MAX_TIMERS) {
            return INVALID_TIMER_HANDLE;
        }

        EspTimerEntry* entry = &slots_[slot_idx];

#if MOTION_CORE_HAS_GPTIMER
        if (periodic) {
            gptimer_config_t timer_cfg = {};
            timer_cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
            timer_cfg.direction = GPTIMER_COUNT_UP;
            timer_cfg.resolution_hz = 1000000; // 1 MHz = 1 us per tick

            gptimer_handle_t gpt = nullptr;
            if (gptimer_new_timer(&timer_cfg, &gpt) == ESP_OK) {
                gptimer_event_callbacks_t cbs = {};
                cbs.on_alarm = &ESP32S3_Timer::gptimerAlarmThunk;

                if (gptimer_register_event_callbacks(gpt, &cbs, entry) == ESP_OK &&
                    gptimer_enable(gpt) == ESP_OK) {
                    gptimer_alarm_config_t alarm_cfg = {};
                    alarm_cfg.reload_count = 0;
                    alarm_cfg.alarm_count = time_us;
                    alarm_cfg.flags.auto_reload_on_alarm = true;

                    if (gptimer_set_alarm_action(gpt, &alarm_cfg) == ESP_OK &&
                        gptimer_start(gpt) == ESP_OK) {
                        portENTER_CRITICAL_SAFE(&spinlock_);
                        entry->gptimer = gpt;
                        entry->is_gptimer = true;
                        entry->active.store(true, std::memory_order_relaxed);
                        portEXIT_CRITICAL_SAFE(&spinlock_);
                        return handle;
                    }
                    gptimer_disable(gpt);
                }
                gptimer_del_timer(gpt);
            }
        }
#endif

        esp_timer_create_args_t args = {};
        args.callback = &ESP32S3_Timer::espTimerCallbackThunk;
        args.arg = entry;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "motion_timer";

        esp_timer_handle_t espt = nullptr;
        esp_err_t err = esp_timer_create(&args, &espt);
        if (err == ESP_OK) {
            err = periodic ? esp_timer_start_periodic(espt, time_us)
                           : esp_timer_start_once(espt, time_us);
            if (err == ESP_OK) {
                portENTER_CRITICAL_SAFE(&spinlock_);
                entry->esp_timer = espt;
                entry->is_gptimer = false;
                entry->active.store(true, std::memory_order_relaxed);
                portEXIT_CRITICAL_SAFE(&spinlock_);
                return handle;
            }
            esp_timer_delete(espt);
        }

        portENTER_CRITICAL_SAFE(&spinlock_);
        entry->in_use = false;
        entry->handle = INVALID_TIMER_HANDLE;
        entry->callback = nullptr;
        portEXIT_CRITICAL_SAFE(&spinlock_);
        return INVALID_TIMER_HANDLE;
    }

    mutable portMUX_TYPE spinlock_ = portMUX_INITIALIZER_UNLOCKED;
    EspTimerEntry slots_[MAX_TIMERS];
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
