#pragma once

#include <string_view>
#include "esp_err.h"

namespace ota_pull {

// Return firmware version string from esp_app_desc (set via PROJECT_VER in CMakeLists.txt).
std::string_view running_version();

// If booted into a newly flashed OTA image (PENDING_VERIFY), mark it valid to cancel rollback.
void confirm_running_app();

// Download and flash firmware from an HTTP/HTTPS URL, blinking LED during transfer.
// Does not call esp_restart() so caller can perform final cleanup before rebooting.
esp_err_t run(std::string_view url);

} // namespace ota_pull
