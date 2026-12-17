#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>

#include <ArduinoJson.h>

#include "adaptive_sampler.hpp"
#include "board_pins.hpp"
#include "captive_portal.hpp"
#include "ha_discovery.hpp"
#include "mqtt_mini.hpp"
#include "node_config.hpp"
#include "ota_pull.hpp"
#include "sensors.hpp"
#include "wifi_fast.hpp"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr uint32_t kBtnLongPressMs       = 3000U;
constexpr uint32_t kPortalTimeoutSec     = 180U;
constexpr uint32_t kUnconfiguredSleepSec = 300U;
constexpr uint32_t kAdaptiveBaseSampleS  = 30U;

// Total active runtime (ms) of the previous wake cycle, persisted in RTC memory and reported on wake N+1.
RTC_DATA_ATTR uint32_t s_last_run_ms = 0;
RTC_DATA_ATTR bool     s_has_last_run = false;

// Last known 6D orientation face (encoded as 1..6, 0=unknown) persisted across deep sleep
// so we can reliably distinguish a 6D orientation wakeup from a shock wakeup even with LIR=0.
RTC_DATA_ATTR uint8_t  s_last_pose_6d = 0;

uint8_t encode_pose_6d(std::string_view pose) {
    if (pose == "face_up")   return 1;
    if (pose == "face_down") return 2;
    if (pose == "top_up")    return 3;
    if (pose == "bottom_up") return 4;
    if (pose == "right_up")  return 5;
    if (pose == "left_up")   return 6;
    return 0;
}

void led_set_disabled() {
    gpio_set_level(board::kPinLed, 0);
    gpio_config_t off{};
    off.pin_bit_mask = (1ULL << board::kPinLed);
    off.mode = GPIO_MODE_DISABLE;
    off.pull_up_en = GPIO_PULLUP_DISABLE;
    off.pull_down_en = GPIO_PULLDOWN_DISABLE;
    off.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&off);
}

void led_enable_output(int level) {
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << board::kPinLed);
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    gpio_set_level(board::kPinLed, level);
}

void configure_wakeup_inputs() {
    gpio_config_t in_cfg{};
    in_cfg.pin_bit_mask = (1ULL << board::kPinBtn) | (1ULL << board::kPinHall) | (1ULL << board::kPinAccInt);
    in_cfg.mode = GPIO_MODE_INPUT;
    in_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    in_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&in_cfg);
}

struct NodeIdentity {
    std::string mac_suffix_lower;    // e.g. "2de8f4"
    std::string mac_suffix_upper;    // e.g. "2DE8F4"
    std::string node_id;             // e.g. "esp32c6_2de8f4" (client_id + HA unique_id prefix)
    std::string state_topic;         // e.g. "esp32c6/2de8f4/state"
    std::string cmd_wildcard;        // e.g. "esp32c6/2de8f4/cmd/#"
    std::string ota_cmd_topic;          // e.g. "esp32c6/2de8f4/cmd/ota"
    std::string shock_ths_cmd_topic;    // e.g. "esp32c6/2de8f4/cmd/shock_ths"
    std::string tilt_ths_cmd_topic;     // e.g. "esp32c6/2de8f4/cmd/tilt_ths"
    std::string cal_rest_cmd_topic;     // e.g. "esp32c6/2de8f4/cmd/cal_rest"
    std::string cal_vasistas_cmd_topic; // e.g. "esp32c6/2de8f4/cmd/cal_vasistas"
    std::string latest_fw_topic;        // e.g. "esp32c6/firmware/latest"
};

NodeIdentity read_node_identity(std::string_view topic_prefix) {
    std::array<uint8_t, 6> mac{};
    esp_read_mac(mac.data(), ESP_MAC_WIFI_STA);

    constexpr std::string_view kHexLower = "0123456789abcdef";
    constexpr std::string_view kHexUpper = "0123456789ABCDEF";

    NodeIdentity id;
    id.mac_suffix_lower.reserve(6);
    id.mac_suffix_upper.reserve(6);
    for (std::size_t i = 3; i < 6; ++i) {
        id.mac_suffix_lower.push_back(kHexLower[(mac[i] >> 4) & 0x0F]);
        id.mac_suffix_lower.push_back(kHexLower[mac[i] & 0x0F]);
        id.mac_suffix_upper.push_back(kHexUpper[(mac[i] >> 4) & 0x0F]);
        id.mac_suffix_upper.push_back(kHexUpper[mac[i] & 0x0F]);
    }

    const std::string_view prefix = topic_prefix.empty() ? std::string_view("esp32c6") : topic_prefix;
    const std::string base = std::string(prefix) + "/" + id.mac_suffix_lower;
    id.node_id             = std::string(prefix) + "_" + id.mac_suffix_lower;
    id.state_topic         = base + "/state";
    id.cmd_wildcard        = base + "/cmd/#";
    id.ota_cmd_topic          = base + "/cmd/ota";
    id.shock_ths_cmd_topic    = base + "/cmd/shock_ths";
    id.tilt_ths_cmd_topic     = base + "/cmd/tilt_ths";
    id.cal_rest_cmd_topic     = base + "/cmd/cal_rest";
    id.cal_vasistas_cmd_topic = base + "/cmd/cal_vasistas";
    id.latest_fw_topic        = std::string(prefix) + "/firmware/latest";
    return id;
}

float round_to(float v, float factor) {
    return std::round(v * factor) / factor;
}

sensors::EnabledSensors make_sensor_cfg(const node_config::Config &cfg, bool read_temp_hum) {
    return sensors::EnabledSensors{
        read_temp_hum,
        cfg.enable_lux,
        cfg.enable_door,
        cfg.enable_shock,
        cfg.shock_ths_mg,
        cfg.enable_tilt,
        cfg.tilt_ths_deg,
        cfg.enable_6d,
        cfg.sixd_ths_idx,
        cfg.has_pose_ref,
        cfg.ref_gx_mg,
        cfg.ref_gy_mg,
        cfg.ref_gz_mg,
    };
}

void enter_deep_sleep(uint32_t sleep_sec, bool enable_door, bool enable_acc_int) {
    // Ensure wakeup pins are configured as inputs with zero internal pulls before reading levels.
    configure_wakeup_inputs();

    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(sleep_sec) * 1'000'000ULL);

    // EXT1 is level-triggered: arm BTN on LOW only if currently released (prevents stuck-button loop).
    if (gpio_get_level(board::kPinBtn) != 0) {
        esp_sleep_enable_ext1_wakeup_io(1ULL << board::kPinBtn, ESP_EXT1_WAKEUP_ANY_LOW);
    }

    // Arm HALL (GPIO1) on the opposite level of its current state so both open and close wake immediately.
    if (enable_door) {
        const bool hall_is_low = (gpio_get_level(board::kPinHall) == 0);
        esp_sleep_enable_ext1_wakeup_io(
            1ULL << board::kPinHall,
            hall_is_low ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW);
    }

    // Arm ACC_INT (GPIO5) on HIGH for shock and/or 6D orientation wakeup: with LIR=0 (20 ms pulse),
    // wait briefly for vibration bursts to settle, then ALWAYS arm EXT1 so wakeup is never disabled.
    if (enable_acc_int) {
        for (int i = 0; i < 20 && gpio_get_level(board::kPinAccInt) != 0; ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        esp_sleep_enable_ext1_wakeup_io(1ULL << board::kPinAccInt, ESP_EXT1_WAKEUP_ANY_HIGH);
    }

    esp_deep_sleep_start();
}

// Check if BTN is held continuously for kBtnLongPressMs (3 s) to enter pairing portal.
bool check_btn_long_press() {
    const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(kBtnLongPressMs) * 1000LL;
    while (gpio_get_level(board::kPinBtn) == 0) {
        if (esp_timer_get_time() >= deadline_us) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

// Fetch all retained commands under <prefix>/<mac>/cmd/# in a single RTT (~2-3 ms).
// Applies live config updates (shock_ths, tilt_ths, cal_pose) immediately and returns any pending OTA URL.
std::string process_retained_commands(mqtt_mini::Session &mqtt,
                                      const NodeIdentity &id,
                                      const node_config::Config &cfg,
                                      sensors::Readings &readings,
                                      bool &cfg_updated) {
    cfg_updated = false;
    std::string ota_url;

    const auto msgs = mqtt.fetch_retained_multi(id.cmd_wildcard);
    for (const auto &msg : msgs) {
        if (msg.topic == id.ota_cmd_topic) {
            if (msg.payload.empty() || msg.payload == "none") continue;
            if (msg.payload.rfind("http://", 0) == 0 || msg.payload.rfind("https://", 0) == 0) {
                ota_url = msg.payload;
            } else if (msg.payload == "install") {
                const auto latest_msgs = mqtt.fetch_retained_multi(id.latest_fw_topic, 1);
                if (!latest_msgs.empty() && !latest_msgs.front().payload.empty()) {
                    JsonDocument doc;
                    if (deserializeJson(doc, latest_msgs.front().payload) == DeserializationError::Ok) {
                        const char *u = doc["url"] | "";
                        if (u[0] != '\0') ota_url = u;
                    }
                }
            }
            if (!ota_url.empty()) {
                // Consume retained OTA command immediately to prevent battery-draining OTA loops
                // if the local HTTP server is down; OTA failure is reported via Last Failure on HA.
                mqtt.publish(id.ota_cmd_topic, "none", mqtt_mini::Qos::AtLeastOnce, true);
            }
        } else if (msg.topic == id.shock_ths_cmd_topic && !msg.payload.empty()) {
            char *end = nullptr;
            const long raw = std::strtol(msg.payload.c_str(), &end, 10);
            if (end != msg.payload.c_str() && raw > 0) {
                const uint16_t clamped = static_cast<uint16_t>(std::clamp<long>(raw, 30L, 3900L));
                if (clamped != cfg.shock_ths_mg) {
                    node_config::Config updated = cfg;
                    updated.shock_ths_mg = clamped;
                    if (node_config::save(updated) == ESP_OK) {
                        sensors::reconfigure_lis2dw12(make_sensor_cfg(updated, false));
                        cfg_updated = true;
                    }
                }
            }
        } else if (msg.topic == id.tilt_ths_cmd_topic && !msg.payload.empty()) {
            char *end = nullptr;
            const long raw = std::strtol(msg.payload.c_str(), &end, 10);
            if (end != msg.payload.c_str() && raw > 0) {
                const uint8_t clamped = static_cast<uint8_t>(std::clamp<long>(raw, 3L, 45L));
                if (clamped != cfg.tilt_ths_deg) {
                    node_config::Config updated = cfg;
                    updated.tilt_ths_deg = clamped;
                    if (node_config::save(updated) == ESP_OK) {
                        if (readings.tilt_deg.has_value()) {
                            readings.tilt_active = (*readings.tilt_deg >= static_cast<float>(clamped));
                        }
                        cfg_updated = true;
                    }
                }
            }
        } else if (msg.topic == id.cal_rest_cmd_topic && msg.payload == "rest") {
            const auto avg = sensors::sample_averaged_gravity(make_sensor_cfg(cfg, false), 5000);
            if (avg.valid) {
                node_config::Config updated = cfg;
                updated.has_pose_ref = true;
                updated.ref_gx_mg = avg.gx_mg;
                updated.ref_gy_mg = avg.gy_mg;
                updated.ref_gz_mg = avg.gz_mg;
                if (node_config::save(updated) == ESP_OK) {
                    readings.gx_mg = avg.gx_mg;
                    readings.gy_mg = avg.gy_mg;
                    readings.gz_mg = avg.gz_mg;
                    readings.has_accel = true;
                    readings.tilt_deg = 0.0f;
                    readings.tilt_active = false;
                    cfg_updated = true;
                }
            }
            // Consume retained calibration press so it only runs once.
            mqtt.publish(id.cal_rest_cmd_topic, "none", mqtt_mini::Qos::AtLeastOnce, true);
        } else if (msg.topic == id.cal_vasistas_cmd_topic && msg.payload == "vasistas") {
            const auto avg = sensors::sample_averaged_gravity(make_sensor_cfg(cfg, false), 5000);
            if (avg.valid) {
                const int16_t rx_mg = cfg.has_pose_ref ? cfg.ref_gx_mg : static_cast<int16_t>(0);
                const int16_t ry_mg = cfg.has_pose_ref ? cfg.ref_gy_mg : static_cast<int16_t>(0);
                const int16_t rz_mg = cfg.has_pose_ref ? cfg.ref_gz_mg : static_cast<int16_t>(1000);
                const float deg = sensors::compute_tilt_deg(avg.gx_mg, avg.gy_mg, avg.gz_mg, rx_mg, ry_mg, rz_mg);
                // Place threshold halfway between calibrated rest (0 deg) and vasistas open angle.
                const int half_deg = static_cast<int>(std::round(deg * 0.5f));
                const uint8_t new_ths = static_cast<uint8_t>(std::clamp(half_deg, 3, 45));
                node_config::Config updated = cfg;
                updated.tilt_ths_deg = new_ths;
                if (node_config::save(updated) == ESP_OK) {
                    readings.gx_mg = avg.gx_mg;
                    readings.gy_mg = avg.gy_mg;
                    readings.gz_mg = avg.gz_mg;
                    readings.has_accel = true;
                    readings.tilt_deg = deg;
                    readings.tilt_active = (deg >= static_cast<float>(new_ths));
                    cfg_updated = true;
                }
            }
            // Consume retained calibration press so it only runs once.
            mqtt.publish(id.cal_vasistas_cmd_topic, "none", mqtt_mini::Qos::AtLeastOnce, true);
        }
    }

    return ota_url;
}

std::string build_telemetry_json(const sensors::Readings &r,
                                 uint8_t bat_pct,
                                 const node_config::Config &cfg,
                                 const adaptive_sampler::Decision &adapt,
                                 uint32_t sample_s,
                                 const wifi_fast::Stats &w,
                                 uint32_t boot_count,
                                 std::string_view wake_reason,
                                 std::string_view last_fail,
                                 std::optional<uint32_t> last_run_ms) {
    JsonDocument doc;
    if (r.temp_c)  doc["temp"] = round_to(*r.temp_c, 100.0f);  else doc["temp"] = nullptr;
    if (r.hum_pct) doc["hum"]  = round_to(*r.hum_pct, 100.0f); else doc["hum"]  = nullptr;
    if (r.lux)     doc["lux"]  = round_to(*r.lux, 10.0f);      else doc["lux"]  = nullptr;

    const bool hall_open = !r.hall_active;
    const bool door_open = cfg.enable_tilt
                               ? (cfg.vasistas_opens_door ? (hall_open || r.tilt_active)
                                                          : (hall_open && !r.tilt_active))
                               : hall_open;

    doc["vbat"]        = round_to(r.vbat_v, 1000.0f);
    doc["bat_pct"]     = bat_pct;
    doc["hall"]        = r.hall_active;
    doc["door_open"]   = door_open;
    doc["shock"]       = r.shock_detected;
    doc["shock_ths"]   = cfg.shock_ths_mg;
    if (cfg.enable_tilt) {
        if (r.tilt_deg) doc["tilt_deg"] = round_to(*r.tilt_deg, 10.0f); else doc["tilt_deg"] = nullptr;
        doc["tilt"]      = r.tilt_active;
        doc["tilt_ths"]  = cfg.tilt_ths_deg;
    }
    if (cfg.enable_6d && !r.pose_6d.empty()) {
        doc["pose_6d"] = r.pose_6d;
    }
    doc["adaptive"]    = cfg.adaptive_enabled;
    doc["max_int"]     = cfg.max_interval_sec;
    doc["t_std"]       = round_to(adapt.temp_std, 1000.0f);
    doc["rh_std"]      = round_to(adapt.hum_std, 100.0f);
    doc["sample_s"]    = sample_s;
    doc["btn"]         = r.btn_pressed;
    doc["rssi"]        = w.rssi;
    doc["ch"]          = w.channel;
    doc["boot"]        = boot_count;
    doc["fw"]          = ota_pull::running_version();
    doc["wake_reason"] = wake_reason;
    doc["last_fail"]   = last_fail;
    if (last_run_ms) doc["wake_ms"] = *last_run_ms; else doc["wake_ms"] = nullptr;

    std::string out;
    out.reserve(320);
    serializeJson(doc, out);
    return out;
}

} // namespace

extern "C" void app_main(void) {
    const int64_t t_app_start = esp_timer_get_time();

    // Load config (0 ms from RTC cache on warm wakes; single NVS read on cold boot).
    const node_config::Config &cfg = node_config::load();

    std::string_view wake_reason = "cold";
    bool woke_by_btn = false;
    bool woke_by_acc = false;
    bool enter_portal = false;
    const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    const bool acc_int_enabled = cfg.configured && (cfg.enable_shock || cfg.enable_6d);

    if (cause == ESP_SLEEP_WAKEUP_EXT1) {
        const uint64_t ext1_mask = esp_sleep_get_ext1_wakeup_status();
        if ((ext1_mask & (1ULL << board::kPinBtn)) != 0) {
            configure_wakeup_inputs();
            // Debounce / glitch filter at ~29 ms after wake: if BTN is already released, sleep immediately.
            if (gpio_get_level(board::kPinBtn) != 0) {
                const uint32_t fallback_s = cfg.configured
                                                ? (cfg.enable_temp_hum
                                                       ? (cfg.adaptive_enabled
                                                              ? adaptive_sampler::current_sleep_sec(kAdaptiveBaseSampleS)
                                                              : cfg.sleep_sec)
                                                       : cfg.max_interval_sec)
                                                : kUnconfiguredSleepSec;
                enter_deep_sleep(fallback_s,
                                 cfg.configured && cfg.enable_door,
                                 acc_int_enabled);
            }
            if (check_btn_long_press()) {
                enter_portal = true;
            } else {
                wake_reason = "btn";
                woke_by_btn = true;
                wifi_fast::reset_backoff();
            }
        } else if ((ext1_mask & (1ULL << board::kPinAccInt)) != 0) {
            wake_reason = (cfg.enable_6d && !cfg.enable_shock) ? "pose_6d" : "shock";
            woke_by_acc = true;
        } else if ((ext1_mask & (1ULL << board::kPinHall)) != 0) {
            wake_reason = "hall";
        } else {
            wake_reason = "ext1";
        }
    } else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
        wake_reason = "timer";
    } else if (cause == ESP_SLEEP_WAKEUP_ULP) {
        wake_reason = "lp_core";
    } else {
        // Cold boot: allow holding BTN during power-on/reset to force pairing mode.
        configure_wakeup_inputs();
        if (gpio_get_level(board::kPinBtn) == 0 && check_btn_long_press()) {
            enter_portal = true;
        }
    }

    if (enter_portal || !cfg.configured) {
        const NodeIdentity id = read_node_identity(cfg.topic_prefix);
        captive_portal::run(id.mac_suffix_upper, kPortalTimeoutSec);
        // If portal timed out without saving, return to deep sleep to protect battery.
        const uint32_t fallback_s = cfg.configured
                                        ? (cfg.enable_temp_hum ? cfg.sleep_sec : cfg.max_interval_sec)
                                        : kUnconfiguredSleepSec;
        enter_deep_sleep(fallback_s,
                         cfg.configured && cfg.enable_door,
                         acc_int_enabled);
    }

    // Fast silent wake path: on timer wakes with adaptive sampling enabled, read SHT4x only (~10 ms)
    // and return straight to deep sleep without starting Wi-Fi/ADC/VEML7700 if within variance band.
    adaptive_sampler::Decision adapt_dec{};
    adapt_dec.next_sleep_sec = cfg.enable_temp_hum ? cfg.sleep_sec : cfg.max_interval_sec;
    sensors::TempHumSample pre_sht{};
    bool used_pre_sht = false;

    const bool can_silent_sample = (cause == ESP_SLEEP_WAKEUP_TIMER) &&
                                   cfg.adaptive_enabled &&
                                   cfg.enable_temp_hum &&
                                   !wifi_fast::has_pending_backoff();
    if (can_silent_sample) {
        pre_sht = sensors::sample_sht4x_only();
        adapt_dec = adaptive_sampler::evaluate(
            pre_sht.temp_c, pre_sht.hum_pct, kAdaptiveBaseSampleS, cfg.max_interval_sec, false);
        if (!adapt_dec.should_tx) {
            const int64_t silent_ms = (esp_timer_get_time() - t_app_start) / 1000;
            std::printf("[SILENT | T=%.2fC(std=%.3f,th=%.2f) RH=%.1f%%(std=%.2f,th=%.1f) | "
                        "next=%lus wakes=%lu app=%lldms]\n",
                        pre_sht.temp_c.value_or(-99.9f), adapt_dec.temp_std, adapt_dec.temp_th,
                        pre_sht.hum_pct.value_or(-1.0f), adapt_dec.hum_std, adapt_dec.hum_th,
                        static_cast<unsigned long>(adapt_dec.next_sleep_sec),
                        static_cast<unsigned long>(adapt_dec.silent_wakes),
                        static_cast<long long>(silent_ms));
            std::fflush(stdout);
            enter_deep_sleep(adapt_dec.next_sleep_sec, cfg.enable_door, acc_int_enabled);
        }
        used_pre_sht = true;
        wake_reason = adapt_dec.reason; // "temp", "hum", or "heartbeat"
    }

    const uint32_t boot_count = wifi_fast::next_boot_count();
    const bool is_cold_boot = (boot_count == 1);
    if (is_cold_boot) {
        s_has_last_run = false;
        s_last_run_ms = 0;
        s_last_pose_6d = 0;
        adaptive_sampler::reset();

        // Immediate triple blink on cold boot to confirm power-on before Wi-Fi starts.
        led_enable_output(0);
        for (int i = 0; i < 3; ++i) {
            gpio_set_level(board::kPinLed, 1);
            vTaskDelay(pdMS_TO_TICKS(60));
            gpio_set_level(board::kPinLed, 0);
            if (i < 2) {
                vTaskDelay(pdMS_TO_TICKS(80));
            }
        }
        led_set_disabled();
    }
    const std::optional<uint32_t> prev_run_ms = s_has_last_run ? std::optional<uint32_t>{s_last_run_ms}
                                                               : std::nullopt;

    sensors::Readings readings{};
    wifi_fast::Stats wstats{};
    esp_err_t wifi_err = ESP_FAIL;

    {
        // RAII: sample unloaded battery BEFORE Wi-Fi, trigger enabled I2C sensors in parallel with Wi-Fi;
        // skip SHT4x if already sampled in the pre-check above.
        const sensors::EnabledSensors enabled = make_sensor_cfg(cfg, cfg.enable_temp_hum && !used_pre_sht);
        sensors::SensorSession sensor_session(is_cold_boot, enabled);

        wifi_err = wifi_fast::connect(cfg.wifi_ssid, cfg.wifi_pass,
                                      cfg.mqtt_enabled ? std::string_view(cfg.mqtt_ip) : std::string_view{},
                                      wstats);

        sensor_session.collect(readings);
    }

    if (used_pre_sht) {
        readings.temp_c  = pre_sht.temp_c;
        readings.hum_pct = pre_sht.hum_pct;
    } else if (cfg.adaptive_enabled && cfg.enable_temp_hum) {
        adapt_dec = adaptive_sampler::evaluate(
            readings.temp_c, readings.hum_pct, kAdaptiveBaseSampleS, cfg.max_interval_sec, true);
    }

    if (woke_by_btn) {
        readings.btn_pressed = true;
    }
    const uint8_t cur_pose_6d = cfg.enable_6d ? encode_pose_6d(readings.pose_6d) : 0U;
    const bool pose_6d_changed =
        cfg.enable_6d && cur_pose_6d != 0U && s_last_pose_6d != 0U && (cur_pose_6d != s_last_pose_6d);
    if (cur_pose_6d != 0U) {
        s_last_pose_6d = cur_pose_6d;
    }
    if (woke_by_acc) {
        if (cfg.enable_6d && (!cfg.enable_shock || readings.sixd_triggered || pose_6d_changed)) {
            wake_reason = "pose_6d";
            readings.shock_detected = false;
        } else if (cfg.enable_shock) {
            readings.shock_detected = true;
            wake_reason = "shock";
        }
    }

    const uint8_t bat_pct = sensors::battery_voltage_to_pct(readings.vbat_v, cfg.battery_type);
    const auto compute_planned_sleep = [&]() -> uint32_t {
        if (!cfg.enable_temp_hum) return cfg.max_interval_sec;
        return cfg.adaptive_enabled ? adapt_dec.next_sleep_sec : cfg.sleep_sec;
    };
    const uint32_t planned_sample_s = compute_planned_sleep();

    int64_t tx_ms = 0;
    bool tx_ok = false;
    std::string pending_ota_url;
    const std::string prev_fail = wifi_fast::format_last_fail();

    if (wifi_err == ESP_OK && cfg.mqtt_enabled) {
        const int64_t t_tx0 = esp_timer_get_time();
        const NodeIdentity id = read_node_identity(cfg.topic_prefix);
        std::string payload = build_telemetry_json(readings, bat_pct, cfg, adapt_dec, planned_sample_s,
                                                   wstats, boot_count, wake_reason, prev_fail, prev_run_ms);

        const mqtt_mini::BrokerConfig broker{
            cfg.mqtt_ip,
            cfg.mqtt_port,
            id.node_id,
            cfg.mqtt_user,
            cfg.mqtt_pass,
        };

        {
            mqtt_mini::Session mqtt(broker);
            if (mqtt.connected()) {
                if (!wifi_fast::is_discovery_sent()) {
                    const uint32_t hb_sec = (cfg.enable_temp_hum && !cfg.adaptive_enabled)
                                                ? cfg.sleep_sec
                                                : cfg.max_interval_sec;
                    const uint32_t expire_after_sec = hb_sec * 2U + 120U;
                    const ha_discovery::EnabledFlags flags{
                        cfg.enable_temp_hum, cfg.enable_lux, cfg.enable_door,
                        cfg.enable_shock, cfg.enable_tilt, cfg.enable_6d, cfg.adaptive_enabled};
                    if (ha_discovery::publish_all(mqtt, id.node_id, id.mac_suffix_upper,
                                                  cfg.friendly_name, ota_pull::running_version(),
                                                  flags, expire_after_sec,
                                                  id.state_topic, id.ota_cmd_topic,
                                                  id.shock_ths_cmd_topic, id.tilt_ths_cmd_topic,
                                                  id.cal_rest_cmd_topic, id.cal_vasistas_cmd_topic,
                                                  id.latest_fw_topic)) {
                        wifi_fast::mark_discovery_sent();
                    }
                }
                tx_ok = (mqtt.publish(id.state_topic, payload,
                                      mqtt_mini::Qos::AtLeastOnce, true) == ESP_OK);
                if (tx_ok) {
                    bool cfg_updated = false;
                    pending_ota_url = process_retained_commands(mqtt, id, cfg, readings, cfg_updated);
                    if (cfg_updated) {
                        // Republish state so HA immediately reflects the newly applied config.
                        payload = build_telemetry_json(readings, bat_pct, cfg, adapt_dec, compute_planned_sleep(),
                                                       wstats, boot_count, wake_reason, prev_fail, prev_run_ms);
                        mqtt.publish(id.state_topic, payload, mqtt_mini::Qos::AtLeastOnce, true);
                    }
                }
            }
        }
        tx_ms = (esp_timer_get_time() - t_tx0) / 1000;

        if (tx_ok) {
            wifi_fast::cache_arp(cfg.mqtt_ip);
        }
    }

    const bool cycle_ok = (wifi_err == ESP_OK) && (!cfg.mqtt_enabled || tx_ok);

    // Confirm OTA image, commit adaptive reference, and clear failure diagnostics only on verified TX.
    if (cycle_ok) {
        ota_pull::confirm_running_app();
        wifi_fast::clear_last_fail();
        if (cfg.adaptive_enabled && cfg.enable_temp_hum) {
            adaptive_sampler::commit_tx(readings.temp_c, readings.hum_pct);
        }
    }

    // Execute Pull OTA if requested before tearing down Wi-Fi.
    bool ota_failed = false;
    if (wifi_err == ESP_OK && !pending_ota_url.empty()) {
        if (ota_pull::run(pending_ota_url) == ESP_OK) {
            wifi_fast::clear_discovery_sent();
            wifi_fast::stop();
            esp_restart();
        }
        ota_failed = true;
    }

    const wifi_fast::FailReason fail_reason =
        ota_failed ? wifi_fast::FailReason::OtaError
                   : (cycle_ok ? wifi_fast::FailReason::None
                               : (wifi_err != ESP_OK ? wstats.fail_reason : wifi_fast::FailReason::MqttError));
    const uint32_t attempt_ms = static_cast<uint32_t>((esp_timer_get_time() - t_app_start) / 1000);
    const uint32_t fails = wifi_fast::record_cycle_result(cycle_ok && !ota_failed, wstats.used_cached_ip, fail_reason, attempt_ms);
    const uint32_t base_next_sleep = compute_planned_sleep();
    const uint32_t sleep_sec = (fails > 0)
                                   ? wifi_fast::compute_backoff_sleep_sec(base_next_sleep, fails)
                                   : base_next_sleep;

    // Flash LED on TX success: stays lit during wifi_fast::stop() (~10-15 ms) -> ~0 ms extra CPU time.
    int64_t t_led_on = 0;
    const bool do_led_blink = cycle_ok && cfg.led_blink;
    if (do_led_blink) {
        led_enable_output(1);
        t_led_on = esp_timer_get_time();
    }

    wifi_fast::stop();

    const int64_t app_total_ms = (esp_timer_get_time() - t_app_start) / 1000;
    std::printf("[BOOT #%lu | %s | v%.*s | wake=%.*s | ip_cache=%d arp_cache=%d lease=%lds] "
                "T=%.2fC RH=%.1f%% Lux=%.1f Vbat=%.3fV(%u%%) Hall=%d Shock=%d | "
                "wifi=%lldms(%s,rssi=%d,ch=%u) tx=%lldms(%s) prev_run=%lums app_total=%lldms",
                static_cast<unsigned long>(boot_count),
                wstats.is_warm_boot ? "WARM" : "COLD",
                static_cast<int>(ota_pull::running_version().size()), ota_pull::running_version().data(),
                static_cast<int>(wake_reason.size()), wake_reason.data(),
                wstats.used_cached_ip ? 1 : 0,
                wstats.used_cached_arp ? 1 : 0,
                static_cast<long>(wstats.lease_rem_s),
                readings.temp_c.value_or(-99.9f),
                readings.hum_pct.value_or(-1.0f),
                readings.lux.value_or(-1.0f),
                readings.vbat_v,
                static_cast<unsigned>(bat_pct),
                readings.hall_active ? 1 : 0,
                readings.shock_detected ? 1 : 0,
                static_cast<long long>(wstats.connect_ms),
                (wifi_err == ESP_OK) ? "OK" : "FAIL",
                wstats.rssi,
                static_cast<unsigned>(wstats.channel),
                static_cast<long long>(tx_ms),
                cfg.mqtt_enabled ? (tx_ok ? "OK" : "FAIL") : "OFF",
                static_cast<unsigned long>(prev_run_ms.value_or(0)),
                static_cast<long long>(app_total_ms));
    if (fails > 0) {
        std::printf(" | BACKOFF fails=%lu sleep=%lus\n",
                    static_cast<unsigned long>(fails),
                    static_cast<unsigned long>(sleep_sec));
    } else {
        std::printf("\n");
    }

    std::fflush(stdout);

    if (do_led_blink) {
        const int64_t led_elapsed_us = esp_timer_get_time() - t_led_on;
        if (led_elapsed_us < 10'000) {
            esp_rom_delay_us(static_cast<uint32_t>(10'000 - led_elapsed_us));
        }
        led_set_disabled();
    }

    // Record exact full active runtime (incl. MQTT TX, Wi-Fi stop, LED, UART flush) for wake N+1.
    s_last_run_ms = static_cast<uint32_t>((esp_timer_get_time() - t_app_start) / 1000);
    s_has_last_run = true;

    enter_deep_sleep(sleep_sec, cfg.enable_door, cfg.enable_shock || cfg.enable_6d);
}
