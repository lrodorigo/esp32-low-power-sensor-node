#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

namespace adaptive_sampler {

struct Decision {
    bool should_tx{true};
    std::string_view reason{"timer"}; // "temp", "hum", "heartbeat", "cold", or "silent"
    uint32_t next_sleep_sec{30};
    float temp_std{0.0f};
    float hum_std{0.0f};
    float temp_th{0.20f};
    float hum_th{1.50f};
    uint32_t silent_wakes{0};
};

// Update EWMA innovation variance for T/RH in RTC_DATA_ATTR and decide whether to wake Wi-Fi.
// Call commit_tx() afterwards only if the Wi-Fi + MQTT cycle actually succeeded.
Decision evaluate(const std::optional<float> &temp_c,
                  const std::optional<float> &hum_pct,
                  uint32_t base_sleep_sec,
                  uint32_t max_interval_sec,
                  bool force_tx);

// Record that a telemetry transmission succeeded with these T/RH readings.
void commit_tx(const std::optional<float> &temp_c,
               const std::optional<float> &hum_pct);

// Return the currently scheduled RTC sampling interval (or fallback_sec if uninitialized).
uint32_t current_sleep_sec(uint32_t fallback_sec);

// Reset RTC adaptive state (e.g. on cold boot or config change).
void reset();

} // namespace adaptive_sampler
