#pragma once

#include <string_view>
#include "mqtt_mini.hpp"

namespace ha_discovery {

struct EnabledFlags {
    bool temp_hum{true};
    bool lux{true};
    bool door{true};
    bool shock{true};
    bool tilt{false};
    bool sixd{false};
    bool adaptive{true};
};

// Publish Home Assistant MQTT Discovery configs (retained) for enabled node entities,
// clearing discovery entries for any disabled sensors so HA stays clean.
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
                 std::string_view latest_fw_topic);

} // namespace ha_discovery
