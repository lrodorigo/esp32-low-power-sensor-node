#pragma once

#include <string_view>
#include "mqtt_mini.hpp"

namespace ha_discovery {

// Publish Home Assistant MQTT Discovery configs (retained) for all node entities.
// Intended to be called once on cold boot over an existing mqtt_mini::Session.
bool publish_all(mqtt_mini::Session &mqtt,
                 std::string_view node_id,
                 std::string_view mac_suffix_upper,
                 std::string_view state_topic);

} // namespace ha_discovery
