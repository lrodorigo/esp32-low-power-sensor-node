#pragma once

#include <cstdint>
#include <string_view>

namespace captive_portal {

// Start SoftAP + DNS hijack + HTTP provisioning portal.
// Blocks until configuration is saved (triggers esp_restart) or timeout_sec expires.
// Returns true if config was saved, false if timed out / cancelled.
bool run(std::string_view mac_suffix_upper, uint32_t timeout_sec = 180);

} // namespace captive_portal
