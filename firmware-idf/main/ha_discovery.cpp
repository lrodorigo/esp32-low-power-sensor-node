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

constexpr std::array<SensorSpec, 9> kSensors{{
    {"temp",        "Temperature",     "temperature",     "°C",  "{{ value_json.temp }}",        ""},
    {"hum",         "Humidity",        "humidity",        "%",   "{{ value_json.hum }}",         ""},
    {"lux",         "Illuminance",     "illuminance",     "lx",  "{{ value_json.lux }}",         ""},
    {"bat_pct",     "Battery",         "battery",         "%",   "{{ value_json.bat_pct }}",     ""},
    {"vbat",        "Battery Voltage", "voltage",         "V",   "{{ value_json.vbat }}",        "diagnostic"},
    {"rssi",        "Wi-Fi RSSI",      "signal_strength", "dBm", "{{ value_json.rssi }}",        "diagnostic"},
    {"wake_ms",     "Last Wake Time",  "duration",        "ms",  "{{ value_json.wake_ms }}",     "diagnostic"},
    {"wake_reason", "Wake Reason",     "",                "",    "{{ value_json.wake_reason }}", "diagnostic"},
    {"last_fail",   "Last Failure",    "",                "",    "{{ value_json.last_fail }}",   "diagnostic"},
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

} // namespace

bool publish_all(mqtt_mini::Session &mqtt,
                 std::string_view node_id,
                 std::string_view mac_suffix_upper,
                 std::string_view friendly_name,
                 std::string_view fw_version,
                 std::string_view state_topic,
                 std::string_view ota_cmd_topic,
                 std::string_view shock_ths_cmd_topic,
                 std::string_view latest_fw_topic) {
    bool all_ok = true;

    for (const auto &s : kSensors) {
        JsonDocument doc;
        doc["name"]    = s.name;
        doc["uniq_id"] = std::string(node_id) + "_" + std::string(s.key);
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = s.val_tpl;
        if (!s.unit.empty())       doc["stat_cla"] = "measurement";
        if (!s.dev_class.empty())  doc["dev_cla"] = s.dev_class;
        if (!s.unit.empty())       doc["unit_of_meas"] = s.unit;
        if (!s.entity_cat.empty()) doc["ent_cat"] = s.entity_cat;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "sensor", node_id, s.key, doc);
    }

    // Binary sensor: SM353LT Hall magnetic sensor (HA device_class "door": OFF = closed/magnet, ON = open/no magnet)
    {
        JsonDocument doc;
        doc["name"]    = "Hall Sensor";
        doc["uniq_id"] = std::string(node_id) + "_hall";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ 'OFF' if value_json.hall else 'ON' }}";
        doc["dev_cla"] = "door";
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "binary_sensor", node_id, "hall", doc);
    }

    // Binary sensor: LIS2DW12TR shock/vibration detector (auto-resets to OFF in HA after 5 s).
    {
        JsonDocument doc;
        doc["name"]    = "Shock";
        doc["uniq_id"] = std::string(node_id) + "_shock";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ 'ON' if value_json.shock else 'OFF' }}";
        doc["dev_cla"] = "vibration";
        doc["off_dly"] = 5;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper, friendly_name, fw_version);

        all_ok &= publish_config(mqtt, "binary_sensor", node_id, "shock", doc);
    }

    // Native HA Number entity: LIS2DW12TR shock threshold (mg), retained under cmd/shock_ths.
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
