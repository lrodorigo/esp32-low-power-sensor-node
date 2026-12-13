#pragma once

#include <string_view>
#include "mqtt_mini.hpp"

namespace ha_discovery {

// Publish Home Assistant MQTT Discovery configs (retained) for all node entities,
// including the native HA `update` entity for Pull OTA.
bool publish_all(mqtt_mini::Session &mqtt,
                 std::string_view node_id,
                 std::string_view mac_suffix_upper,
                 std::string_view friendly_name,
                 std::string_view fw_version,
                 bool adaptive_enabled,
                 uint32_t expire_after_sec,
                 std::string_view state_topic,
                 std::string_view ota_cmd_topic,
                 std::string_view shock_ths_cmd_topic,
                 std::string_view latest_fw_topic);

} // namespace ha_discovery
