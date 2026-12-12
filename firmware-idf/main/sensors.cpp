#include "sensors.hpp"
#include "board_pins.hpp"

#include <algorithm>
#include <array>

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace sensors {

namespace {

constexpr const char *kTag = "sensors";

constexpr uint8_t  kSht4xCmdHighPrec  = 0xFD;
constexpr uint8_t  kVemlRegConf       = 0x00;
constexpr uint8_t  kVemlRegAls        = 0x04;
constexpr uint16_t kVemlConfOn2x50ms  = 0x0A00; // Gain 2x (01<<11), IT 50ms (1000<<6), ALS_SD=0
constexpr uint16_t kVemlConfShutdown  = 0x0001; // ALS_SD=1 (~0.5 uA)
constexpr float    kVemlLuxPerCount   = 0.0576f;
constexpr uint8_t  kLisRegWhoAmI      = 0x0F;
constexpr uint8_t  kLisRegCtrl1       = 0x20;
constexpr uint8_t  kLisExpectedWhoAmI = 0x44;

constexpr uint8_t sht4x_crc8(const uint8_t *data, std::size_t len) {
    uint8_t crc = 0xFF;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

} // namespace

SensorSession::SensorSession(bool is_cold_boot, EnabledSensors enabled)
    : enabled_(enabled) {
    gpio_config_t in_cfg{};
    in_cfg.pin_bit_mask = (1ULL << board::kPinBtn);
    if (enabled_.door) {
        in_cfg.pin_bit_mask |= (1ULL << board::kPinHall);
    }
    in_cfg.mode = GPIO_MODE_INPUT;
    in_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    in_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&in_cfg);

    // Enable battery divider (open-drain LOW) before I2C setup so C3 settles before Wi-Fi turns on.
    const int64_t t_adc_en = esp_timer_get_time();
    gpio_config_t en_cfg{};
    en_cfg.pin_bit_mask = (1ULL << board::kPinAdcEn);
    en_cfg.mode = GPIO_MODE_OUTPUT_OD;
    en_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    en_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    en_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&en_cfg);
    gpio_set_level(board::kPinAdcEn, 0);

    const bool need_i2c = enabled_.temp_hum || enabled_.lux || is_cold_boot;
    if (need_i2c) {
        i2c_master_bus_config_t bus_cfg{};
        bus_cfg.i2c_port = I2C_NUM_0;
        bus_cfg.sda_io_num = board::kPinI2cSda;
        bus_cfg.scl_io_num = board::kPinI2cScl;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = false; // External 4.7k pull-ups (R1/R2)

        if (i2c_new_master_bus(&bus_cfg, &bus_) != ESP_OK) {
            ESP_LOGE(kTag, "i2c_new_master_bus failed");
            bus_ = nullptr;
        } else {
            i2c_device_config_t dev_cfg{};
            dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            dev_cfg.scl_speed_hz = board::kI2cFreqHz;

            if (enabled_.temp_hum) {
                dev_cfg.device_address = board::kAddrSht4x;
                ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_, &dev_cfg, &sht4x_));
                if (i2c_master_transmit(sht4x_, &kSht4xCmdHighPrec, 1, 50) != ESP_OK) {
                    ESP_LOGW(kTag, "SHT4x trigger failed");
                }
            }

            if (enabled_.lux || is_cold_boot) {
                dev_cfg.device_address = board::kAddrVeml7700;
                ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_, &dev_cfg, &veml_));
                if (enabled_.lux) {
                    if (!veml_write_reg(kVemlRegConf, kVemlConfOn2x50ms)) {
                        ESP_LOGW(kTag, "VEML7700 start failed");
                    }
                } else {
                    // Cold boot with lux disabled: ensure VEML7700 is explicitly in shutdown (~0.5 uA).
                    veml_write_reg(kVemlRegConf, kVemlConfShutdown);
                }
            }

            // On cold boot: verify LIS2DW12TR WHO_AM_I and put it in power-down (~50 nA).
            if (is_cold_boot) {
                dev_cfg.device_address = board::kAddrLis2dw12;
                i2c_master_dev_handle_t lis = nullptr;
                if (i2c_master_bus_add_device(bus_, &dev_cfg, &lis) == ESP_OK) {
                    uint8_t who = 0;
                    if (i2c_master_transmit_receive(lis, &kLisRegWhoAmI, 1, &who, 1, 50) == ESP_OK) {
                        ESP_LOGI(kTag, "LIS2DW12 WHO_AM_I=0x%02X (expected 0x%02X)", who, kLisExpectedWhoAmI);
                        const std::array<uint8_t, 2> pd{kLisRegCtrl1, 0x00};
                        i2c_master_transmit(lis, pd.data(), pd.size(), 50);
                    }
                    i2c_master_bus_rm_device(lis);
                }
            }
        }
    }

    trigger_time_us_ = esp_timer_get_time();

    // Sample battery voltage BEFORE Wi-Fi starts (unloaded ~20 mA instead of ~100 mA TX sag).
    // C3 = 100 nF with R3||R4 = 5k -> tau = 0.5 ms -> 4 ms = 8*tau (99.97% settled).
    const int64_t adc_elapsed_us = esp_timer_get_time() - t_adc_en;
    if (adc_elapsed_us < 4000) {
        esp_rom_delay_us(static_cast<uint32_t>(4000 - adc_elapsed_us));
    }
    vbat_v_ = sample_battery_v();

    // Disable battery divider immediately (High-Z, no internal pulls -> 0 uA leakage).
    gpio_set_level(board::kPinAdcEn, 1);
    gpio_config_t off_cfg{};
    off_cfg.pin_bit_mask = (1ULL << board::kPinAdcEn);
    off_cfg.mode = GPIO_MODE_DISABLE;
    off_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    off_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    off_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&off_cfg);
}

SensorSession::~SensorSession() {
    // Disable battery divider (High-Z, no internal pulls -> 0 uA leakage).
    gpio_set_level(board::kPinAdcEn, 1);
    gpio_config_t off_cfg{};
    off_cfg.pin_bit_mask = (1ULL << board::kPinAdcEn);
    off_cfg.mode = GPIO_MODE_DISABLE;
    off_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    off_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    off_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&off_cfg);

    if (veml_) {
        // Ensure VEML7700 is put into shutdown (~0.5 uA instead of ~45 uA).
        veml_write_reg(kVemlRegConf, kVemlConfShutdown);
        i2c_master_bus_rm_device(veml_);
    }
    if (sht4x_) {
        i2c_master_bus_rm_device(sht4x_);
    }
    if (bus_) {
        i2c_del_master_bus(bus_);
    }
}

bool SensorSession::veml_write_reg(uint8_t reg, uint16_t val) const {
    const std::array<uint8_t, 3> tx{
        reg,
        static_cast<uint8_t>(val & 0xFF),
        static_cast<uint8_t>(val >> 8),
    };
    return i2c_master_transmit(veml_, tx.data(), tx.size(), 50) == ESP_OK;
}

std::optional<uint16_t> SensorSession::veml_read_reg(uint8_t reg) const {
    std::array<uint8_t, 2> rx{};
    if (i2c_master_transmit_receive(veml_, &reg, 1, rx.data(), rx.size(), 50) != ESP_OK) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(rx[0]) | (static_cast<uint16_t>(rx[1]) << 8);
}

float SensorSession::sample_battery_v() const {
    adc_oneshot_unit_handle_t adc = nullptr;
    adc_oneshot_unit_init_cfg_t init_cfg{};
    init_cfg.unit_id = board::kBatteryAdcUnit;
    init_cfg.clk_src = ADC_DIGI_CLK_SRC_DEFAULT;
    init_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &adc));

    // Use 6 dB attenuation (full scale ~1.75 V -> 3.50 V battery) for much better linearity than 12 dB.
    adc_oneshot_chan_cfg_t chan_cfg{};
    chan_cfg.atten = ADC_ATTEN_DB_6;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, board::kBatteryAdcChannel, &chan_cfg));

    adc_cali_handle_t cali = nullptr;
    adc_cali_curve_fitting_config_t cali_cfg{};
    cali_cfg.unit_id = board::kBatteryAdcUnit;
    cali_cfg.chan = board::kBatteryAdcChannel;
    cali_cfg.atten = ADC_ATTEN_DB_6;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    const bool cali_ok = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali) == ESP_OK);

    constexpr int kSamples = 16;
    int sum = 0;
    for (int i = 0; i < kSamples; ++i) {
        int raw = 0;
        adc_oneshot_read(adc, board::kBatteryAdcChannel, &raw);
        sum += raw;
    }

    int mv = 0;
    if (cali_ok) {
        adc_cali_raw_to_voltage(cali, sum / kSamples, &mv);
        adc_cali_delete_scheme_curve_fitting(cali);
    }
    adc_oneshot_del_unit(adc);

    return (static_cast<float>(mv) * board::kBatteryDivider) / 1000.0f;
}

void SensorSession::collect(Readings &out) {
    out.hall_active = enabled_.door ? (gpio_get_level(board::kPinHall) == 0) : false;
    out.btn_pressed = (gpio_get_level(board::kPinBtn) == 0);

    // Ensure at least 10 ms have elapsed for both SHT4x and C3 (normally 0 ms wait after Wi-Fi).
    const int64_t elapsed_ms = (esp_timer_get_time() - trigger_time_us_) / 1000;
    if (elapsed_ms < 10) {
        vTaskDelay(pdMS_TO_TICKS(10 - elapsed_ms));
    }

    out.vbat_v = vbat_v_;
    if (!bus_) return;

    if (sht4x_) {
        std::array<uint8_t, 6> rx{};
        if (i2c_master_receive(sht4x_, rx.data(), rx.size(), 50) == ESP_OK) {
            if (sht4x_crc8(&rx[0], 2) == rx[2] && sht4x_crc8(&rx[3], 2) == rx[5]) {
                const uint16_t raw_t  = (static_cast<uint16_t>(rx[0]) << 8) | rx[1];
                const uint16_t raw_rh = (static_cast<uint16_t>(rx[3]) << 8) | rx[4];
                out.temp_c  = -45.0f + 175.0f * static_cast<float>(raw_t) / 65535.0f;
                out.hum_pct = std::clamp(-6.0f + 125.0f * static_cast<float>(raw_rh) / 65535.0f, 0.0f, 100.0f);
            }
        }
    }

    if (enabled_.lux && veml_) {
        if (auto als_raw = veml_read_reg(kVemlRegAls); als_raw.has_value()) {
            out.lux = static_cast<float>(*als_raw) * kVemlLuxPerCount;
        }
    }
}

uint8_t battery_voltage_to_pct(float vbat_v, node_config::BatteryType type) {
    struct Point {
        float v;
        float pct;
    };

    // 2xAA Li-FeS2 (e.g. Energizer Ultimate Lithium): flat plateau ~3.00-3.15 V, sharp drop below 2.90 V.
    static constexpr std::array<Point, 8> kLithiumLut{{
        {3.45f, 100.0f},
        {3.20f,  90.0f},
        {3.10f,  75.0f},
        {3.05f,  50.0f},
        {3.00f,  25.0f},
        {2.90f,  12.0f},
        {2.75f,   5.0f},
        {2.40f,   0.0f},
    }};

    // 2xAA Alkaline: steady slope from ~3.10 V down to ESP32-C6 Wi-Fi brownout cutoff (~2.40 V).
    static constexpr std::array<Point, 8> kAlkalineLut{{
        {3.10f, 100.0f},
        {2.98f,  85.0f},
        {2.86f,  65.0f},
        {2.74f,  45.0f},
        {2.62f,  25.0f},
        {2.52f,  12.0f},
        {2.46f,   5.0f},
        {2.40f,   0.0f},
    }};

    const auto &lut = (type == node_config::BatteryType::Alkaline) ? kAlkalineLut : kLithiumLut;
    if (vbat_v >= lut.front().v) return 100;
    if (vbat_v <= lut.back().v)  return 0;

    for (std::size_t i = 0; i + 1 < lut.size(); ++i) {
        if (vbat_v >= lut[i + 1].v) {
            const float frac = (vbat_v - lut[i + 1].v) / (lut[i].v - lut[i + 1].v);
            const float pct = lut[i + 1].pct + frac * (lut[i].pct - lut[i + 1].pct);
            return static_cast<uint8_t>(std::clamp(pct + 0.5f, 0.0f, 100.0f));
        }
    }
    return 0;
}

} // namespace sensors
