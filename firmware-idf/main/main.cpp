#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>

#include <ArduinoJson.h>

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
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr uint32_t kBtnLongPressMs       = 3000U;
constexpr uint32_t kPortalTimeoutSec     = 180U;
constexpr uint32_t kUnconfiguredSleepSec = 300U;

// Total active runtime (ms) of the previous wake cycle, persisted in RTC memory and reported on wake N+1.
RTC_DATA_ATTR uint32_t s_last_run_ms = 0;
RTC_DATA_ATTR bool     s_has_last_run = false;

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
    in_cfg.pin_bit_mask = (1ULL << board::kPinBtn) | (1ULL << board::kPinHall);
    in_cfg.mode = GPIO_MODE_INPUT;
    in_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    in_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&in_cfg);
}

struct NodeIdentity {
    std::string mac_suffix_lower; // e.g. "2de8f4"
    std::string mac_suffix_upper; // e.g. "2DE8F4"
    std::string node_id;          // e.g. "esp32c6_2de8f4" (client_id + HA unique_id prefix)
    std::string state_topic;      // e.g. "esp32c6/2de8f4/state"
    std::string ota_cmd_topic;    // e.g. "esp32c6/2de8f4/ota"
    std::string latest_fw_topic;  // e.g. "esp32c6/firmware/latest"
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
    id.node_id         = std::string(prefix) + "_" + id.mac_suffix_lower;
    id.state_topic     = std::string(prefix) + "/" + id.mac_suffix_lower + "/state";
    id.ota_cmd_topic   = std::string(prefix) + "/" + id.mac_suffix_lower + "/ota";
    id.latest_fw_topic = std::string(prefix) + "/firmware/latest";
    return id;
}

float round_to(float v, float factor) {
    return std::round(v * factor) / factor;
}

void enter_deep_sleep(uint32_t sleep_sec) {
    // Ensure wakeup pins are configured as inputs with zero internal pulls before reading levels.
    configure_wakeup_inputs();
    gpio_pullup_dis(board::kPinAccInt);
    gpio_pulldown_dis(board::kPinAccInt);

    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(sleep_sec) * 1'000'000ULL);

    // EXT1 is level-triggered: arm BTN on LOW only if currently released (prevents stuck-button loop).
    if (gpio_get_level(board::kPinBtn) != 0) {
        esp_sleep_enable_ext1_wakeup_io(1ULL << board::kPinBtn, ESP_EXT1_WAKEUP_ANY_LOW);
    }

    // Arm HALL (GPIO1) on the opposite level of its current state so both open and close wake immediately.
    const bool hall_is_low = (gpio_get_level(board::kPinHall) == 0);
    esp_sleep_enable_ext1_wakeup_io(
        1ULL << board::kPinHall,
        hall_is_low ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW);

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

// Resolve pending OTA URL from retained ota_cmd_topic:
// accepts either a direct "http://..." URL or "install" (reads URL from fleet latest_fw_topic).
std::string check_pending_ota_url(mqtt_mini::Session &mqtt, const NodeIdentity &id) {
    const auto cmd = mqtt.check_retained(id.ota_cmd_topic, 15);
    if (!cmd.has_value() || cmd->empty() || *cmd == "none") {
        return {};
    }

    std::string url;
    if (cmd->rfind("http://", 0) == 0 || cmd->rfind("https://", 0) == 0) {
        url = *cmd;
    } else if (*cmd == "install") {
        const auto latest = mqtt.check_retained(id.latest_fw_topic, 25);
        if (latest.has_value() && !latest->empty()) {
            JsonDocument doc;
            if (deserializeJson(doc, *latest) == DeserializationError::Ok) {
                const char *u = doc["url"] | "";
                if (u[0] != '\0') url = u;
            }
        }
    }

    if (!url.empty()) {
        // Consume retained command immediately so the node never loops OTA on reboot.
        // Keeping "none" retained also makes future check_retained() calls return in ~3 ms (0 ms wait).
        mqtt.publish(id.ota_cmd_topic, "none", mqtt_mini::Qos::AtLeastOnce, true);
    }
    return url;
}

std::string build_telemetry_json(const sensors::Readings &r,
                                 uint8_t bat_pct,
                                 const wifi_fast::Stats &w,
                                 uint32_t boot_count,
                                 std::string_view wake_reason,
                                 std::string_view last_fail,
                                 std::optional<uint32_t> last_run_ms) {
    JsonDocument doc;
    if (r.temp_c)  doc["temp"] = round_to(*r.temp_c, 100.0f);  else doc["temp"] = nullptr;
    if (r.hum_pct) doc["hum"]  = round_to(*r.hum_pct, 100.0f); else doc["hum"]  = nullptr;
    if (r.lux)     doc["lux"]  = round_to(*r.lux, 10.0f);      else doc["lux"]  = nullptr;

    doc["vbat"]        = round_to(r.vbat_v, 1000.0f);
    doc["bat_pct"]     = bat_pct;
    doc["hall"]        = r.hall_active;
    doc["btn"]         = r.btn_pressed;
    doc["rssi"]        = w.rssi;
    doc["ch"]          = w.channel;
    doc["boot"]        = boot_count;
    doc["fw"]          = ota_pull::running_version();
    doc["wake_reason"] = wake_reason;
    doc["last_fail"]   = last_fail;
    if (last_run_ms) doc["wake_ms"] = *last_run_ms; else doc["wake_ms"] = nullptr;

    std::string out;
    out.reserve(256);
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
    bool enter_portal = false;
    const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

    if (cause == ESP_SLEEP_WAKEUP_EXT1) {
        const uint64_t ext1_mask = esp_sleep_get_ext1_wakeup_status();
        if ((ext1_mask & (1ULL << board::kPinBtn)) != 0) {
            configure_wakeup_inputs();
            // Debounce / glitch filter at ~29 ms after wake: if BTN is already released, sleep immediately.
            if (gpio_get_level(board::kPinBtn) != 0) {
                enter_deep_sleep(cfg.configured ? cfg.sleep_sec : kUnconfiguredSleepSec);
            }
            if (check_btn_long_press()) {
                enter_portal = true;
            } else {
                wake_reason = "btn";
                woke_by_btn = true;
                wifi_fast::reset_backoff();
            }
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
        enter_deep_sleep(cfg.configured ? cfg.sleep_sec : kUnconfiguredSleepSec);
    }

    const uint32_t boot_count = wifi_fast::next_boot_count();
    const bool is_cold_boot = (boot_count == 1);
    if (is_cold_boot) {
        s_has_last_run = false;
        s_last_run_ms = 0;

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
        // guarantees VEML7700 shutdown and ADC_EN High-Z on scope exit.
        const sensors::EnabledSensors enabled{cfg.enable_temp_hum, cfg.enable_lux, cfg.enable_door};
        sensors::SensorSession sensor_session(is_cold_boot, enabled);

        wifi_err = wifi_fast::connect(cfg.wifi_ssid, cfg.wifi_pass,
                                      cfg.mqtt_enabled ? std::string_view(cfg.mqtt_ip) : std::string_view{},
                                      wstats);

        sensor_session.collect(readings);
    }

    if (woke_by_btn) {
        readings.btn_pressed = true;
    }

    const uint8_t bat_pct = sensors::battery_voltage_to_pct(readings.vbat_v, cfg.battery_type);

    int64_t tx_ms = 0;
    bool tx_ok = false;
    std::string pending_ota_url;
    const std::string_view prev_fail = wifi_fast::consume_last_fail_reason();

    if (wifi_err == ESP_OK && cfg.mqtt_enabled) {
        const int64_t t_tx0 = esp_timer_get_time();
        const NodeIdentity id = read_node_identity(cfg.topic_prefix);
        const std::string payload = build_telemetry_json(readings, bat_pct, wstats, boot_count,
                                                         wake_reason, prev_fail, prev_run_ms);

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
                    if (ha_discovery::publish_all(mqtt, id.node_id, id.mac_suffix_upper,
                                                  cfg.friendly_name, ota_pull::running_version(),
                                                  id.state_topic, id.ota_cmd_topic, id.latest_fw_topic)) {
                        wifi_fast::mark_discovery_sent();
                    }
                    // Seed retained "none" on cold boot if empty, so future OTA checks return in ~3 ms.
                }
                tx_ok = (mqtt.publish(id.state_topic, payload,
                                      mqtt_mini::Qos::AtLeastOnce, true) == ESP_OK);
                if (tx_ok) {
                    pending_ota_url = check_pending_ota_url(mqtt, id);
                }
            }
        }
        tx_ms = (esp_timer_get_time() - t_tx0) / 1000;

        if (tx_ok) {
            wifi_fast::cache_arp(cfg.mqtt_ip);
        }
    }

    const bool cycle_ok = (wifi_err == ESP_OK) && (!cfg.mqtt_enabled || tx_ok);

    // Confirm OTA image only after a verified Wi-Fi + MQTT cycle; otherwise bootloader rolls back.
    if (cycle_ok) {
        ota_pull::confirm_running_app();
    }

    // Execute Pull OTA if requested before tearing down Wi-Fi.
    if (wifi_err == ESP_OK && !pending_ota_url.empty()) {
        if (ota_pull::run(pending_ota_url) == ESP_OK) {
            wifi_fast::clear_discovery_sent();
            wifi_fast::stop();
            esp_restart();
        }
    }

    const wifi_fast::FailReason fail_reason =
        cycle_ok ? wifi_fast::FailReason::None
                 : (wifi_err != ESP_OK ? wstats.fail_reason : wifi_fast::FailReason::MqttError);
    const uint32_t fails = wifi_fast::record_cycle_result(cycle_ok, wstats.used_cached_ip, fail_reason);
    const uint32_t sleep_sec = wifi_fast::compute_backoff_sleep_sec(cfg.sleep_sec, fails);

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
                "T=%.2fC RH=%.1f%% Lux=%.1f Vbat=%.3fV(%u%%) Hall=%d | "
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
        const int64_t led_elapsed_ms = (esp_timer_get_time() - t_led_on) / 1000;
        if (led_elapsed_ms < 10) {
            vTaskDelay(pdMS_TO_TICKS(10 - led_elapsed_ms));
        }
        led_set_disabled();
    }

    // Record exact full active runtime (incl. MQTT TX, Wi-Fi stop, LED, UART flush) for wake N+1.
    s_last_run_ms = static_cast<uint32_t>((esp_timer_get_time() - t_app_start) / 1000);
    s_has_last_run = true;

    enter_deep_sleep(sleep_sec);
}
