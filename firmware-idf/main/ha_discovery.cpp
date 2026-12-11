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

constexpr std::array<SensorSpec, 7> kSensors{{
    {"temp",        "Temperature",     "temperature",     "°C",  "{{ value_json.temp }}",        ""},
    {"hum",         "Humidity",        "humidity",        "%",   "{{ value_json.hum }}",         ""},
    {"lux",         "Illuminance",     "illuminance",     "lx",  "{{ value_json.lux }}",         ""},
    {"vbat",        "Battery Voltage", "voltage",         "V",   "{{ value_json.vbat }}",        "diagnostic"},
    {"rssi",        "Wi-Fi RSSI",      "signal_strength", "dBm", "{{ value_json.rssi }}",        "diagnostic"},
    {"wake_ms",     "Last Wake Time",  "duration",        "ms",  "{{ value_json.wake_ms }}",     "diagnostic"},
    {"wake_reason", "Wake Reason",     "",                "",    "{{ value_json.wake_reason }}", "diagnostic"},
}};

void fill_device_info(JsonObject dev, std::string_view node_id, std::string_view mac_suffix_upper) {
    JsonArray ids = dev["ids"].to<JsonArray>();
    ids.add(node_id);

    std::string dev_name("ESP32-C6 ULP ");
    dev_name += mac_suffix_upper;
    dev["name"] = dev_name;
    dev["mdl"]  = "ESP32-C6-WROOM-1 ULP";
    dev["mf"]   = "Custom";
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
    payload.reserve(384);
    serializeJson(doc, payload);

    return mqtt.publish(topic, payload, mqtt_mini::Qos::AtLeastOnce, true) == ESP_OK;
}

} // namespace

bool publish_all(mqtt_mini::Session &mqtt,
                 std::string_view node_id,
                 std::string_view mac_suffix_upper,
                 std::string_view state_topic) {
    bool all_ok = true;

    for (const auto &s : kSensors) {
        JsonDocument doc;
        doc["name"]     = s.name;
        doc["uniq_id"]  = std::string(node_id) + "_" + std::string(s.key);
        doc["stat_t"]   = state_topic;
        doc["val_tpl"]  = s.val_tpl;
        if (!s.unit.empty())       doc["stat_cla"] = "measurement";
        if (!s.dev_class.empty())  doc["dev_cla"] = s.dev_class;
        if (!s.unit.empty())       doc["unit_of_meas"] = s.unit;
        if (!s.entity_cat.empty()) doc["ent_cat"] = s.entity_cat;
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper);

        all_ok &= publish_config(mqtt, "sensor", node_id, s.key, doc);
    }

    // Binary sensor: SM353LT Hall magnetic sensor
    {
        JsonDocument doc;
        doc["name"]    = "Hall Sensor";
        doc["uniq_id"] = std::string(node_id) + "_hall";
        doc["stat_t"]  = state_topic;
        doc["val_tpl"] = "{{ 'ON' if value_json.hall else 'OFF' }}";
        doc["dev_cla"] = "door";
        fill_device_info(doc["dev"].to<JsonObject>(), node_id, mac_suffix_upper);

        all_ok &= publish_config(mqtt, "binary_sensor", node_id, "hall", doc);
    }

    return all_ok;
}

} // namespace ha_discovery
