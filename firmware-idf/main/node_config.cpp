#include "node_config.hpp"

#include <cstddef>
#include <cstring>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace node_config {

namespace {

constexpr const char *kTag          = "node_cfg";
constexpr const char *kNvsNamespace = "node_cfg";
constexpr const char *kNvsBlobKeyV1 = "cfg_v1";
constexpr const char *kNvsBlobKey   = "cfg_v2";
constexpr const char *kNvsBatKey      = "bat_type";
constexpr const char *kNvsShockEnKey  = "en_shock";
constexpr const char *kNvsShockMgKey  = "shock_mg";
constexpr const char *kNvsAdaptEnKey  = "en_adapt";
constexpr const char *kNvsMaxIntKey   = "max_int";
constexpr const char *kNvsTiltEnKey   = "en_tilt";
constexpr const char *kNvsTiltDegKey  = "tilt_deg";
constexpr const char *kNvsVasDoorKey  = "vas_door";
constexpr const char *kNvsSixdEnKey   = "en_6d";
constexpr const char *kNvsSixdIdxKey  = "sixd_idx";
constexpr const char *kNvsPoseRefKey  = "pose_ref";
constexpr uint32_t    kRtcMagic       = 0xC6CF6007UL;
constexpr uint32_t    kVersion      = 2U;

// Exact v2 blob layout (without trailing extension fields) for seamless OTA NVS compatibility.
constexpr std::size_t kV2BlobSize = offsetof(Config, battery_type);

struct ConfigV1 {
    uint32_t version;
    bool configured;
    char wifi_ssid[33];
    char wifi_pass[65];
    bool mqtt_enabled;
    char mqtt_ip[40];
    uint16_t mqtt_port;
    char mqtt_user[33];
    char mqtt_pass[65];
    char topic_prefix[33];
    char friendly_name[41];
    uint32_t sleep_sec;
    bool led_blink;
};

struct PoseRefBlob {
    uint8_t valid;
    uint8_t pad;
    int16_t gx_mg;
    int16_t gy_mg;
    int16_t gz_mg;
};

struct RtcConfigBox {
    uint32_t magic;
    Config cfg;
};

RTC_DATA_ATTR RtcConfigBox s_rtc{};

void init_defaults(Config &cfg) {
    cfg = Config{};
    cfg.version      = kVersion;
    cfg.battery_type = BatteryType::Lithium;
    cfg.enable_shock     = true;
    cfg.shock_ths_mg     = 350;
    cfg.adaptive_enabled = true;
    cfg.max_interval_sec = 900;
    cfg.enable_tilt         = false;
    cfg.tilt_ths_deg        = 8;
    cfg.vasistas_opens_door = true;
    cfg.enable_6d           = false;
    cfg.sixd_ths_idx     = 2;
    cfg.has_pose_ref     = false;
    cfg.ref_gx_mg        = 0;
    cfg.ref_gy_mg        = 0;
    cfg.ref_gz_mg        = 1000;
    copy_str(cfg.mqtt_ip, "192.168.1.10");
    copy_str(cfg.topic_prefix, "esp32c6");
}

void ensure_nvs_ready() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

class ScopedNvsHandle {
public:
    ScopedNvsHandle(const char *ns, nvs_open_mode_t mode) {
        err_ = nvs_open(ns, mode, &handle_);
    }
    ~ScopedNvsHandle() {
        if (err_ == ESP_OK) nvs_close(handle_);
    }

    ScopedNvsHandle(const ScopedNvsHandle &) = delete;
    ScopedNvsHandle &operator=(const ScopedNvsHandle &) = delete;

    [[nodiscard]] bool ok() const noexcept { return err_ == ESP_OK; }
    [[nodiscard]] nvs_handle_t get() const noexcept { return handle_; }

private:
    nvs_handle_t handle_{0};
    esp_err_t err_{ESP_FAIL};
};

} // namespace

const Config &load() {
    // Warm wake fast path: already in RTC memory, zero flash/NVS access.
    if (s_rtc.magic == kRtcMagic) {
        return s_rtc.cfg;
    }

    init_defaults(s_rtc.cfg);
    ensure_nvs_ready();

    ScopedNvsHandle nvs(kNvsNamespace, NVS_READONLY);
    if (nvs.ok()) {
        Config tmp{};
        init_defaults(tmp);
        std::size_t sz = sizeof(tmp);
        if (nvs_get_blob(nvs.get(), kNvsBlobKey, &tmp, &sz) == ESP_OK &&
            (sz == kV2BlobSize || sz == sizeof(tmp)) && tmp.version == kVersion) {
            s_rtc.cfg = tmp;
        } else {
            // Migrate legacy v1 config so existing Wi-Fi/MQTT credentials are preserved.
            ConfigV1 old{};
            std::size_t old_sz = sizeof(old);
            if (nvs_get_blob(nvs.get(), kNvsBlobKeyV1, &old, &old_sz) == ESP_OK &&
                old_sz == sizeof(old) && old.version == 1U) {
                s_rtc.cfg.version      = kVersion;
                s_rtc.cfg.configured   = old.configured;
                copy_str(s_rtc.cfg.wifi_ssid, old.wifi_ssid);
                copy_str(s_rtc.cfg.wifi_pass, old.wifi_pass);
                s_rtc.cfg.mqtt_enabled = old.mqtt_enabled;
                copy_str(s_rtc.cfg.mqtt_ip, old.mqtt_ip);
                s_rtc.cfg.mqtt_port    = old.mqtt_port;
                copy_str(s_rtc.cfg.mqtt_user, old.mqtt_user);
                copy_str(s_rtc.cfg.mqtt_pass, old.mqtt_pass);
                copy_str(s_rtc.cfg.topic_prefix, old.topic_prefix);
                copy_str(s_rtc.cfg.friendly_name, old.friendly_name);
                s_rtc.cfg.sleep_sec    = old.sleep_sec;
                s_rtc.cfg.led_blink    = old.led_blink;
            }
        }

        uint8_t bat = static_cast<uint8_t>(BatteryType::Lithium);
        if (nvs_get_u8(nvs.get(), kNvsBatKey, &bat) == ESP_OK && bat <= 1) {
            s_rtc.cfg.battery_type = static_cast<BatteryType>(bat);
        }
        uint8_t en_shock = 1;
        if (nvs_get_u8(nvs.get(), kNvsShockEnKey, &en_shock) == ESP_OK) {
            s_rtc.cfg.enable_shock = (en_shock != 0);
        }
        uint16_t shock_mg = 350;
        if (nvs_get_u16(nvs.get(), kNvsShockMgKey, &shock_mg) == ESP_OK && shock_mg >= 30 && shock_mg <= 3900) {
            s_rtc.cfg.shock_ths_mg = shock_mg;
        }
        uint8_t en_adapt = 1;
        if (nvs_get_u8(nvs.get(), kNvsAdaptEnKey, &en_adapt) == ESP_OK) {
            s_rtc.cfg.adaptive_enabled = (en_adapt != 0);
        }
        uint32_t max_int = 900;
        if (nvs_get_u32(nvs.get(), kNvsMaxIntKey, &max_int) == ESP_OK && max_int >= 60 && max_int <= 86400) {
            s_rtc.cfg.max_interval_sec = max_int;
        }
        uint8_t en_tilt = 0;
        if (nvs_get_u8(nvs.get(), kNvsTiltEnKey, &en_tilt) == ESP_OK) {
            s_rtc.cfg.enable_tilt = (en_tilt != 0);
        }
        uint8_t tilt_deg = 8;
        if (nvs_get_u8(nvs.get(), kNvsTiltDegKey, &tilt_deg) == ESP_OK && tilt_deg >= 3 && tilt_deg <= 45) {
            s_rtc.cfg.tilt_ths_deg = tilt_deg;
        }
        uint8_t vas_door = 1;
        if (nvs_get_u8(nvs.get(), kNvsVasDoorKey, &vas_door) == ESP_OK) {
            s_rtc.cfg.vasistas_opens_door = (vas_door != 0);
        }
        uint8_t en_6d = 0;
        if (nvs_get_u8(nvs.get(), kNvsSixdEnKey, &en_6d) == ESP_OK) {
            s_rtc.cfg.enable_6d = (en_6d != 0);
        }
        uint8_t sixd_idx = 2;
        if (nvs_get_u8(nvs.get(), kNvsSixdIdxKey, &sixd_idx) == ESP_OK && sixd_idx <= 3) {
            s_rtc.cfg.sixd_ths_idx = sixd_idx;
        }
        PoseRefBlob pref{};
        std::size_t psz = sizeof(pref);
        if (nvs_get_blob(nvs.get(), kNvsPoseRefKey, &pref, &psz) == ESP_OK &&
            psz == sizeof(pref) && pref.valid == 1) {
            s_rtc.cfg.has_pose_ref = true;
            s_rtc.cfg.ref_gx_mg = pref.gx_mg;
            s_rtc.cfg.ref_gy_mg = pref.gy_mg;
            s_rtc.cfg.ref_gz_mg = pref.gz_mg;
        }
    }

    s_rtc.magic = kRtcMagic;
    return s_rtc.cfg;
}

esp_err_t save(const Config &cfg) {
    ensure_nvs_ready();

    Config copy = cfg;
    copy.version = kVersion;
    copy.configured = (copy.wifi_ssid[0] != '\0');
    if (copy.mqtt_port == 0) copy.mqtt_port = 1883;
    if (copy.sleep_sec < 5) copy.sleep_sec = 5;
    if (copy.shock_ths_mg < 30) copy.shock_ths_mg = 30;
    if (copy.shock_ths_mg > 3900) copy.shock_ths_mg = 3900;
    if (copy.max_interval_sec < 60) copy.max_interval_sec = 60;
    if (copy.max_interval_sec > 86400) copy.max_interval_sec = 86400;
    if (copy.tilt_ths_deg < 3) copy.tilt_ths_deg = 3;
    if (copy.tilt_ths_deg > 45) copy.tilt_ths_deg = 45;
    if (copy.sixd_ths_idx > 3) copy.sixd_ths_idx = 2;
    if (copy.topic_prefix[0] == '\0') copy_str(copy.topic_prefix, "esp32c6");

    ScopedNvsHandle nvs(kNvsNamespace, NVS_READWRITE);
    if (!nvs.ok()) {
        ESP_LOGE(kTag, "Failed to open NVS namespace for write");
        return ESP_FAIL;
    }

    esp_err_t err = nvs_set_blob(nvs.get(), kNvsBlobKey, &copy, kV2BlobSize);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsBatKey, static_cast<uint8_t>(copy.battery_type));
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsShockEnKey, copy.enable_shock ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u16(nvs.get(), kNvsShockMgKey, copy.shock_ths_mg);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsAdaptEnKey, copy.adaptive_enabled ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u32(nvs.get(), kNvsMaxIntKey, copy.max_interval_sec);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsTiltEnKey, copy.enable_tilt ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsTiltDegKey, copy.tilt_ths_deg);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsVasDoorKey, copy.vasistas_opens_door ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsSixdEnKey, copy.enable_6d ? 1 : 0);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs.get(), kNvsSixdIdxKey, copy.sixd_ths_idx);
    }
    if (err == ESP_OK) {
        const PoseRefBlob pref{
            copy.has_pose_ref ? static_cast<uint8_t>(1) : static_cast<uint8_t>(0),
            0,
            copy.ref_gx_mg,
            copy.ref_gy_mg,
            copy.ref_gz_mg,
        };
        err = nvs_set_blob(nvs.get(), kNvsPoseRefKey, &pref, sizeof(pref));
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs.get());
    }
    if (err == ESP_OK) {
        s_rtc.cfg = copy;
        s_rtc.magic = kRtcMagic;
    }
    return err;
}

esp_err_t clear() {
    ensure_nvs_ready();

    ScopedNvsHandle nvs(kNvsNamespace, NVS_READWRITE);
    if (nvs.ok()) {
        nvs_erase_all(nvs.get());
        nvs_commit(nvs.get());
    }
    init_defaults(s_rtc.cfg);
    s_rtc.magic = 0;
    return ESP_OK;
}

} // namespace node_config
