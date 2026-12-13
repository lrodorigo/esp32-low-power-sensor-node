#include "ota_pull.hpp"

#include <cstdio>
#include <string>

#include "board_pins.hpp"

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_ota_ops.h"

namespace ota_pull {

namespace {

constexpr const char *kTag = "ota_pull";

class ScopedOtaLed {
public:
    ScopedOtaLed() {
        gpio_config_t cfg{};
        cfg.pin_bit_mask = (1ULL << board::kPinLed);
        cfg.mode = GPIO_MODE_OUTPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&cfg);
        gpio_set_level(board::kPinLed, 1);
    }

    ~ScopedOtaLed() {
        gpio_set_level(board::kPinLed, 0);
        gpio_config_t off{};
        off.pin_bit_mask = (1ULL << board::kPinLed);
        off.mode = GPIO_MODE_DISABLE;
        off.pull_up_en = GPIO_PULLUP_DISABLE;
        off.pull_down_en = GPIO_PULLDOWN_DISABLE;
        off.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&off);
    }

    void toggle() {
        state_ = !state_;
        gpio_set_level(board::kPinLed, state_ ? 1 : 0);
    }

private:
    bool state_{true};
};

} // namespace

std::string_view running_version() {
    const esp_app_desc_t *desc = esp_app_get_description();
    return desc ? std::string_view(desc->version) : std::string_view("0.0.0");
}

void confirm_running_app() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
        if (state == ESP_OTA_IMG_PENDING_VERIFY) {
            if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
                std::printf("[OTA] Confirmed new firmware v%.*s (rollback cancelled)\n",
                            static_cast<int>(running_version().size()), running_version().data());
            }
        }
    }
}

esp_err_t run(std::string_view url) {
    if (url.empty()) return ESP_ERR_INVALID_ARG;

    const std::string url_str(url);
    std::printf("[OTA] Pulling firmware from %s\n", url_str.c_str());
    std::fflush(stdout);

    ScopedOtaLed led;

    esp_http_client_config_t http_cfg{};
    http_cfg.url = url_str.c_str();
    http_cfg.timeout_ms = 10000;
    http_cfg.keep_alive_enable = true;
    http_cfg.buffer_size = 4096;

    esp_https_ota_config_t ota_cfg{};
    ota_cfg.http_config = &http_cfg;

    esp_https_ota_handle_t handle = nullptr;
    esp_err_t err = esp_https_ota_begin(&ota_cfg, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_https_ota_begin failed: %s", esp_err_to_name(err));
        return err;
    }

    const int total_size = esp_https_ota_get_image_size(handle);
    int chunks = 0;
    int last_logged_kb = 0;
    while (true) {
        err = esp_https_ota_perform(handle);
        if (err != ESP_ERR_HTTPS_OTA_IN_PROGRESS) break;
        if ((++chunks % 8) == 0) {
            led.toggle();
        }
        const int read_kb = esp_https_ota_get_image_len_read(handle) / 1024;
        if (read_kb - last_logged_kb >= 64) {
            last_logged_kb = read_kb;
            if (total_size >= 1024) {
                const int pct = (read_kb * 100) / (total_size / 1024);
                std::printf("[OTA] %d / %d KB (%d%%)\n", read_kb, total_size / 1024, pct);
            } else {
                std::printf("[OTA] %d KB downloaded...\n", read_kb);
            }
            std::fflush(stdout);
        }
    }

    if (err == ESP_OK && esp_https_ota_is_complete_data_received(handle)) {
        const int total_bytes = esp_https_ota_get_image_len_read(handle);
        err = esp_https_ota_finish(handle);
        if (err == ESP_OK) {
            std::printf("[OTA] Flash complete (%d bytes), ready to reboot!\n", total_bytes);
            std::fflush(stdout);
            return ESP_OK;
        }
    } else {
        esp_https_ota_abort(handle);
    }

    ESP_LOGE(kTag, "OTA failed: %s", esp_err_to_name(err));
    return (err == ESP_OK) ? ESP_FAIL : err;
}

} // namespace ota_pull
