#pragma once

#include <cstdint>
#include <string_view>
#include "esp_err.h"

namespace node_config {

enum class BatteryType : uint8_t {
    Lithium  = 0, // 2xAA Li-FeS2 (e.g. Energizer Ultimate Lithium)
    Alkaline = 1, // 2xAA Alkaline
};

struct Config {
    uint32_t version{2};
    bool configured{false};

    char wifi_ssid[33]{};
    char wifi_pass[65]{};

    bool mqtt_enabled{true};
    char mqtt_ip[40]{};
    uint16_t mqtt_port{1883};
    char mqtt_user[33]{};
    char mqtt_pass[65]{};
    char topic_prefix[33]{};

    char friendly_name[41]{};
    uint32_t sleep_sec{30};
    bool led_blink{true};

    bool enable_temp_hum{true};
    bool enable_lux{true};
    bool enable_door{true};

    // Stored in separate NVS keys so OTA upgrades preserve existing cfg_v2 credentials.
    BatteryType battery_type{BatteryType::Lithium};
    bool enable_shock{true};
    uint16_t shock_ths_mg{350};
    bool adaptive_enabled{true};
    uint32_t max_interval_sec{900}; // Max heartbeat interval (15 min default) when adaptive is active

    // LIS2DW12TR pose / tilt / 6D orientation settings (separate NVS keys).
    bool enable_tilt{false};
    uint8_t tilt_ths_deg{8};        // Tilt/vasistas trigger threshold (3..45 deg)
    bool vasistas_opens_door{true}; // If true, vasistas reports door/window OPEN; if false, keeps door CLOSED
    bool enable_6d{false};
    uint8_t sixd_ths_idx{2};        // 6D_THS[1:0]: 0=80deg, 1=70deg, 2=60deg, 3=50deg
    bool has_pose_ref{false};
    int16_t ref_gx_mg{0};           // Calibrated reference gravity vector (mg)
    int16_t ref_gy_mg{0};
    int16_t ref_gz_mg{1000};
};

// Load configuration: returns RTC-cached copy on warm wake (0 ms, no NVS access),
// or reads from NVS once on cold boot.
const Config &load();

// Persist configuration to NVS and update RTC cache.
esp_err_t save(const Config &cfg);

// Erase saved configuration from NVS and invalidate RTC cache.
esp_err_t clear();

// Helper to safely copy a string_view into a null-terminated fixed char array.
template <std::size_t N>
void copy_str(char (&dst)[N], std::string_view src) {
    const std::size_t len = (src.size() < N - 1) ? src.size() : (N - 1);
    for (std::size_t i = 0; i < len; ++i) dst[i] = src[i];
    dst[len] = '\0';
}

} // namespace node_config
