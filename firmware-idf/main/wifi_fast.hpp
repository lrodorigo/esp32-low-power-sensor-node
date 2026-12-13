#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include "esp_err.h"

namespace wifi_fast {

enum class FailReason : uint8_t {
    None = 0,
    WifiTimeout,
    WifiLowRssi,
    MqttError,
    OtaError,
};

struct Stats {
    bool is_warm_boot{false};
    bool used_cached_ip{false};
    bool used_cached_arp{false};
    uint32_t boot_count{0};
    int64_t connect_ms{0};
    int64_t lease_rem_s{0};
    int8_t rssi{0};
    uint8_t channel{0};
    FailReason fail_reason{FailReason::None};
};

// Increment and return the boot counter persisted in RTC_DATA_ATTR.
uint32_t next_boot_count();

// Connect Wi-Fi using RTC cache (BSSID, channel, pre-computed PMK, DHCP lease IP, static ARP).
// Rejects APs weaker than kMinRssiDbm (-85 dBm) to protect battery life.
esp_err_t connect(std::string_view ssid, std::string_view password,
                  std::string_view target_ip, Stats &stats);

// Save resolved ARP entries (gateway + target_ip) into RTC memory after network traffic.
void cache_arp(std::string_view target_ip);

// Invalidate cached IP/ARP so next wake renews via DHCP.
void invalidate_ip_cache();

// Clear entire RTC Wi-Fi/network/discovery cache (e.g. after provisioning save).
void reset_all_cache();

// Home Assistant MQTT discovery state persisted in RTC memory.
bool is_discovery_sent();
void mark_discovery_sent();
void clear_discovery_sent();

// Outage backoff state (covers both Wi-Fi and MQTT broker failures).
void reset_backoff();
bool has_pending_backoff();
uint32_t record_cycle_result(bool ok, bool used_cached_ip, FailReason reason, uint32_t attempt_ms);
std::string format_last_fail();
void clear_last_fail();
uint32_t compute_backoff_sleep_sec(uint32_t base_sec, uint32_t consecutive_fails);

// Cleanly disconnect and stop Wi-Fi before deep sleep.
void stop();

} // namespace wifi_fast
