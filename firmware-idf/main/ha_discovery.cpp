#include "ha_discovery.hpp"

#include <array>
#include <string>

#include <ArduinoJson.h>

namespace ha_discovery {

namespace {

struct SensorSpec {
    std::string_view key;
    std::string_view name;
    std::string_view dev_class;
    std::string_view unit;
    std::string_view val_tpl;
    std::string_view entity_cat; // empty for primary sensors, "diagnostic" for RSSI/wake
};

constexpr std::array<SensorSpec, 13> kSensors{{
    {"temp",        "Temperature",     "temperature",     "°C",  "{{ value_json.temp }}",        ""},
    {"hum",         "Humidity",        "humidity",        "%",   "{{ value_json.hum }}",         ""},
    {"lux",         "Illuminance",     "illuminance",     "lx",  "{{ value_json.lux }}",         ""},
    {"bat_pct",     "Battery",         "battery",         "%",   "{{ value_json.bat_pct }}",     ""},
    {"vbat",        "Battery Voltage", "voltage",         "V",   "{{ value_json.vbat }}",        "diagnostic"},
    {"rssi",        "Wi-Fi RSSI",      "signal_strength", "dBm", "{{ value_json.rssi }}",        "diagnostic"},
    {"wake_ms",     "Last Wake Time",  "duration",        "ms",  "{{ value_json.wake_ms }}",     "diagnostic"},
    {"wake_reason", "Wake Reason",     "",                "",    "{{ value_json.wake_reason }}", "diagnostic"},
    {"last_fail",   "Last Failure",    "",                "",    "{{ value_json.last_fail }}",   "diagnostic"},
    {"last_seen",   "Last Seen",       "timestamp",       "",    "{{ now().isoformat() }}",      "diagnostic"},
    {"t_std",       "Temp Std Dev",    "",                "°C",  "{{ value_json.t_std }}",       "diagnostic"},
    {"rh_std",      "Hum Std Dev",     "",                "%",   "{{ value_json.rh_std }}",      "diagnostic"},
    {"max_int",     "Max Heartbeat",   "duration",        "s",   "{{ value_json.max_int }}",     "diagnostic"},
}};

void fill_device_info(JsonObject dev,
                      std::string_view node_id,
                      std::string_view mac_suffix_upper,
                      std::string_view friendly_name,
                      std::string_view fw_version) {
    JsonArray ids = dev["ids"].to<JsonArray>();
    ids.add(node_id);

    if (!friendly_name.empty()) {
        dev["name"] = friendly_name;
    } else {
        std::string dev_name("ESP32-C6 ULP ");
        dev_name += mac_suffix_upper;
        dev["name"] = dev_name;
    }
    dev["mdl"] = "ESP32-C6-WROOM-1 ULP";
    dev["mf"]  = "Custom";
    dev["sw"]  = fw_version;
}

bool publish_config(mqtt_mini::Session &mqtt,
                    std::string_view component,
                    std::string_view node_id,
                    std::string_view key,
                    const JsonDocument &doc) {
    std::string topic;
    topic.reserve(64);
    topic += "homeassistant/";
    topic += component;
    topic += '/';
    topic += node_id;
    topic += '/';
    topic += key;
    topic += "/config";

    std::string payload;
    payload.reserve(448);
    serializeJson(doc, payload);

    return mqtt.publish(topic, payload, mqtt_mini::Qos::AtLeastOnce, true) == ESP_OK;
}

bool clear_config(mqtt_mini::Session &mqtt,
                  std::string_view component,
                  std::string_view node_id,
                  std::string_view key) {
    std::string topic;
    topic.reserve(64);
    topic += "homeassistant/";
    topic += component;
    topic += '/';
    topic += node_id;
    topic += '/';
    topic += key;
    topic += "/config";
    return mqtt.publish(topic, "", mqtt_mini::Qos::AtLeastOnce, true) == ESP_OK;
}

} // namespace

bool publish_all(mqtt_mini::Session &mqtt,
                 std::string_view node_id,
                 std::string_view mac_suffix_upper,
                 std::string_view friendly_name,
                 std::string_view fw_version,
                 const EnabledFlags &flags,
                 uint32_t expire_after_sec,
                 std::string_view state_topic,
                 std::string_view ota_cmd_topic,
                 std::string_view shock_ths_cmd_topic,
                 std::string_view tilt_ths_cmd_topic,
                 std::string_view cal_rest_cmd_topic,
                 std::string_view cal_vasistas_cmd_topic,
                 std::string_view latest_fw_topic) {
    bool all_ok = true;

    for (const auto &s : kSensors) {
        const bool enabled =
            (s.key == "temp" || s.key == "hum" || s.key == "t_std" || s.key == "rh_std") ? flags.temp_hum :
            (s.key == "lux") ? flags.lux : true;
        if (!enabled) {
            all_ok &= clear_config(mqtt, "sensor", node_id, s.key);
            continue;
        }
        JsonDocument doc;
        doc["name"]    = s.name;
        doc["uniq_id"] = std::string(node_id) + "_" + std::string(s.key);
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = s.val_tpl;
        doc["exp_aft"] = expire_after_sec;
        if (!s.unit.empty())       doc["stat_cla"] = "measurement";
        if (!s.dev_class.empty())  doc["dev_cla"] = s.dev_class;
        if (!s.unit.empty())       doc["unit_of_meas"] = s.unit;
        if (!s.entity_cat.empty()) doc["ent_cat"] = s.entity_cat;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "sensor", node_id, s.key, doc);
    }

    // Binary sensor: SM353LT Hall magnetic sensor (only published when door sensor is enabled).
    if (flags.door) {
        JsonDocument doc;
        doc["name"]    = "Hall Sensor";
        doc["uniq_id"] = std::string(node_id) + "_hall";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ 'ON' if value_json.door_open else 'OFF' }}";
        doc["dev_cla"] = "door";
        doc["exp_aft"] = expire_after_sec;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "binary_sensor", node_id, "hall", doc);
    } else {
        all_ok &= clear_config(mqtt, "binary_sensor", node_id, "hall");
    }

    // Binary sensor + threshold number: LIS2DW12TR shock detector (only published when shock is enabled).
    if (flags.shock) {
        {
            JsonDocument doc;
            doc["name"]    = "Shock";
            doc["uniq_id"] = std::string(node_id) + "_shock";
            doc["stat_t"]  = state_topic;
            doc["val_tpl"] = "{{ 'ON' if value_json.shock else 'OFF' }}";
            doc["dev_cla"] = "vibration";
            doc["off_dly"] = 5;
            doc["exp_aft"] = expire_after_sec;
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

            all_ok &= publish_config(mqtt, "binary_sensor", node_id, "shock", doc);
        }
        {
            JsonDocument doc;
            doc["name"]         = "Shock Threshold";
            doc["uniq_id"]      = std::string(node_id) + "_shock_ths";
            doc["stat_t"]       = state_topic;
            doc["val_tpl"]      = "{{ value_json.shock_ths }}";
            doc["cmd_t"]        = shock_ths_cmd_topic;
            doc["min"]          = 30;
            doc["max"]          = 3900;
            doc["step"]         = 10;
            doc["unit_of_meas"] = "mg";
            doc["mode"]         = "box";
            doc["ret"]          = true;
            doc["ent_cat"]      = "config";
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

            all_ok &= publish_config(mqtt, "number", node_id, "shock_ths", doc);
        }
    } else {
        all_ok &= clear_config(mqtt, "binary_sensor", node_id, "shock");
        all_ok &= clear_config(mqtt, "number", node_id, "shock_ths");
    }

    // Vasistas / Tilt entities (only published when tilt is enabled).
    if (flags.tilt) {
        {
            JsonDocument doc;
            doc["name"]    = "Vasistas";
            doc["uniq_id"] = std::string(node_id) + "_tilt";
            doc["stat_t"]  = state_topic;
            doc["val_tpl"] = "{{ 'ON' if value_json.tilt else 'OFF' }}";
            doc["dev_cla"] = "window";
            doc["exp_aft"] = expire_after_sec;
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
            all_ok &= publish_config(mqtt, "binary_sensor", node_id, "tilt", doc);
        }
        {
            JsonDocument doc;
            doc["name"]         = "Tilt Angle";
            doc["uniq_id"]      = std::string(node_id) + "_tilt_deg";
            doc["stat_t"]       = state_topic;
            doc["val_tpl"]      = "{{ value_json.tilt_deg }}";
            doc["unit_of_meas"] = "°";
            doc["stat_cla"]     = "measurement";
            doc["ent_cat"]      = "diagnostic";
            doc["exp_aft"]      = expire_after_sec;
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
            all_ok &= publish_config(mqtt, "sensor", node_id, "tilt_deg", doc);
        }
        {
            JsonDocument doc;
            doc["name"]         = "Tilt Threshold";
            doc["uniq_id"]      = std::string(node_id) + "_tilt_ths";
            doc["stat_t"]       = state_topic;
            doc["val_tpl"]      = "{{ value_json.tilt_ths }}";
            doc["cmd_t"]        = tilt_ths_cmd_topic;
            doc["min"]          = 3;
            doc["max"]          = 45;
            doc["step"]         = 1;
            doc["unit_of_meas"] = "°";
            doc["mode"]         = "box";
            doc["ret"]          = true;
            doc["ent_cat"]      = "config";
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
            all_ok &= publish_config(mqtt, "number", node_id, "tilt_ths", doc);
        }
        {
            JsonDocument doc;
            doc["name"]    = "Calibra Riposo";
            doc["uniq_id"] = std::string(node_id) + "_cal_rest";
            doc["cmd_t"]   = cal_rest_cmd_topic;
            doc["pl_prs"]  = "rest";
            doc["ret"]     = true;
            doc["ent_cat"] = "config";
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
            all_ok &= publish_config(mqtt, "button", node_id, "cal_rest", doc);
        }
        {
            JsonDocument doc;
            doc["name"]    = "Calibra Vasistas";
            doc["uniq_id"] = std::string(node_id) + "_cal_vasistas";
            doc["cmd_t"]   = cal_vasistas_cmd_topic;
            doc["pl_prs"]  = "vasistas";
            doc["ret"]     = true;
            doc["ent_cat"] = "config";
            fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
            all_ok &= publish_config(mqtt, "button", node_id, "cal_vasistas", doc);
        }
        all_ok &= clear_config(mqtt, "button", node_id, "cal_pose");
        all_ok &= clear_config(mqtt, "sensor", node_id, "win_state");
    } else {
        all_ok &= clear_config(mqtt, "sensor", node_id, "tilt_deg");
        all_ok &= clear_config(mqtt, "binary_sensor", node_id, "tilt");
        all_ok &= clear_config(mqtt, "number", node_id, "tilt_ths");
        all_ok &= clear_config(mqtt, "button", node_id, "cal_pose");
        all_ok &= clear_config(mqtt, "button", node_id, "cal_rest");
        all_ok &= clear_config(mqtt, "button", node_id, "cal_vasistas");
        all_ok &= clear_config(mqtt, "sensor", node_id, "win_state");
    }

    // 6D hardware orientation sensor (only published when 6D is enabled).
    if (flags.sixd) {
        JsonDocument doc;
        doc["name"]    = "Orientation 6D";
        doc["uniq_id"] = std::string(node_id) + "_pose_6d";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ value_json.pose_6d }}";
        doc["exp_aft"] = expire_after_sec;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
        all_ok &= publish_config(mqtt, "sensor", node_id, "pose_6d", doc);
    } else {
        all_ok &= clear_config(mqtt, "sensor", node_id, "pose_6d");
    }

    // Diagnostic sensor: fixed T/RH sample interval (only exposed when T/RH is ON and adaptive is OFF).
    if (flags.temp_hum && !flags.adaptive) {
        JsonDocument doc;
        doc["name"]         = "Temperature Sample Interval";
        doc["uniq_id"]      = std::string(node_id) + "_sample_s";
        doc["stat_t"]       = state_topic;
        doc["val_tpl"]      = "{{ value_json.sample_s }}";
        doc["dev_cla"]      = "duration";
        doc["unit_of_meas"] = "s";
        doc["ent_cat"]      = "diagnostic";
        doc["exp_aft"]      = expire_after_sec;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
        all_ok &= publish_config(mqtt, "sensor", node_id, "sample_s", doc);
    } else {
        all_ok &= clear_config(mqtt, "sensor", node_id, "sample_s");
    }

    // Diagnostic binary sensor: Adaptive Sampling status (read-only; configured via Captive Portal).
    {
        JsonDocument doc;
        doc["name"]    = "Adaptive Sampling";
        doc["uniq_id"] = std::string(node_id) + "_adaptive_diag";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ 'ON' if value_json.adaptive else 'OFF' }}";
        doc["ent_cat"] = "diagnostic";
        doc["exp_aft"] = expire_after_sec;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);
        all_ok &= publish_config(mqtt, "binary_sensor", node_id, "adaptive", doc);
    }

    // Clean up legacy writable switch/number configs if present from earlier 0.4.x builds.
    all_ok &= clear_config(mqtt, "switch", node_id, "adaptive");
    all_ok &= clear_config(mqtt, "number", node_id, "max_int");

    // Native HA Update entity: clicking "Install" publishes retained "install" to ota_cmd_topic.
    {
        JsonDocument doc;
        doc["name"]      = "Firmware";
        doc["uniq_id"]   = std::string(node_id) + "_fw";
        doc["stat_t"]    = state_topic;
        doc["val_tpl"]   = "{{ value_json.fw }}";
        doc["l_ver_t"]   = latest_fw_topic;
        doc["l_ver_tpl"] = "{{ value_json.version }}";
        doc["cmd_t"]     = ota_cmd_topic;
        doc["pl_inst"]   = "install";
        doc["ret"]       = true;
        doc["ent_cat"]   = "config";
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "update", node_id, "firmware", doc);
    }

    return all_ok;
}

} // namespace ha_discovery
