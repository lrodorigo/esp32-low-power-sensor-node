#include "sensors.hpp"
#include "board_pins.hpp"

#include <algorithm>
#include <array>
#include <cmath>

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
constexpr uint8_t  kLisRegCtrl2       = 0x21;
constexpr uint8_t  kLisRegCtrl3       = 0x22;
constexpr uint8_t  kLisRegCtrl4Int1   = 0x23;
constexpr uint8_t  kLisRegCtrl6       = 0x25;
constexpr uint8_t  kLisRegWakeUpThs   = 0x34;
constexpr uint8_t  kLisRegWakeUpDur   = 0x35;
constexpr uint8_t  kLisRegWakeUpSrc   = 0x38;
constexpr uint8_t  kLisRegAllIntSrc   = 0x3B;
constexpr uint8_t  kLisRegCtrl7       = 0x3F;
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

bool lis_write(i2c_master_dev_handle_t lis, uint8_t reg, uint8_t val) {
    const std::array<uint8_t, 2> tx{reg, val};
    return i2c_master_transmit(lis, tx.data(), tx.size(), 50) == ESP_OK;
}

std::optional<uint8_t> lis_read(i2c_master_dev_handle_t lis, uint8_t reg) {
    uint8_t rx = 0;
    if (i2c_master_transmit_receive(lis, &reg, 1, &rx, 1, 50) != ESP_OK) {
        return std::nullopt;
    }
    return rx;
}

bool configure_lis2dw12_registers(i2c_master_dev_handle_t lis, bool enable, uint16_t shock_ths_mg) {
    const auto who = lis_read(lis, kLisRegWhoAmI);
    if (!who.has_value()) return false;

    ESP_LOGI(kTag, "LIS2DW12 WHO_AM_I=0x%02X (expected 0x%02X)", *who, kLisExpectedWhoAmI);
    if (enable) {
        // 50 Hz Low-Power Mode, HPF enabled (FDS=1), unlatched active-HIGH INT1 (20 ms pulse).
        // Below 100 mg automatically enables LP Mode 2 (14-bit) + LOW_NOISE (~6.5 uA vs ~3 uA)
        // to halve RMS noise (~2.4 mg vs ~4.5 mg) and avoid false triggers at 30-90 mg.
        const bool use_4g = (shock_ths_mg > 1900U);
        const bool ultra_sens = (shock_ths_mg < 100U);
        const uint8_t ctrl1 = ultra_sens ? 0x41U : 0x40U; // 50 Hz LP Mode 2 (14-bit) vs LP Mode 1 (12-bit)
        const uint8_t ctrl6 = static_cast<uint8_t>((use_4g ? 0x18U : 0x08U) | (ultra_sens ? 0x04U : 0x00U));
        const float lsb_mg = use_4g ? 62.5f : 31.25f;
        const int steps = static_cast<int>(std::round(static_cast<float>(shock_ths_mg) / lsb_mg));
        const uint8_t ths_reg = static_cast<uint8_t>(std::clamp(steps, 1, 63));

        bool ok = true;
        ok &= lis_write(lis, kLisRegCtrl7, 0x00U);     // Disable interrupts while configuring
        ok &= lis_write(lis, kLisRegCtrl2, 0x04U);     // IF_ADD_INC=1
        ok &= lis_write(lis, kLisRegCtrl6, ctrl6);     // FS + HPF (FDS=1) + optional LOW_NOISE
        ok &= lis_write(lis, kLisRegWakeUpThs, ths_reg);
        ok &= lis_write(lis, kLisRegWakeUpDur, 0x00U); // Single-sample shock
        ok &= lis_write(lis, kLisRegCtrl3, 0x00U);     // LIR=0 (pulsed), active-HIGH, push-pull
        ok &= lis_write(lis, kLisRegCtrl4Int1, 0x20U); // INT1_WU=1 -> GPIO5
        ok &= lis_write(lis, kLisRegCtrl1, ctrl1);     // 50 Hz LP1 or LP2
        ok &= lis_write(lis, kLisRegCtrl7, 0x20U);     // INTERRUPTS_ENABLE=1
        return ok;
    }

    // Shock disabled: power-down (~50 nA) and clear any previous latch.
    bool ok = true;
    ok &= lis_write(lis, kLisRegCtrl7, 0x00U);
    ok &= lis_write(lis, kLisRegCtrl1, 0x00U);
    (void)lis_read(lis, kLisRegWakeUpSrc);
    return ok;
}

} // namespace

SensorSession::SensorSession(bool is_cold_boot, EnabledSensors enabled)
    : is_cold_boot_(is_cold_boot), enabled_(enabled) {
    gpio_config_t in_cfg{};
    in_cfg.pin_bit_mask = (1ULL << board::kPinBtn);
    if (enabled_.door) {
        in_cfg.pin_bit_mask |= (1ULL << board::kPinHall);
    }
    if (enabled_.shock) {
        in_cfg.pin_bit_mask |= (1ULL << board::kPinAccInt);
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

            // Configure LIS2DW12TR once on cold boot (zero I2C traffic on warm wakes with LIR=0).
            if (is_cold_boot) {
                dev_cfg.device_address = board::kAddrLis2dw12;
                if (i2c_master_bus_add_device(bus_, &dev_cfg, &lis_) == ESP_OK) {
                    configure_lis2dw12_registers(lis_, enabled_.shock, enabled_.shock_ths_mg);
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

    if (lis_) {
        i2c_master_bus_rm_device(lis_);
    }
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

bool SensorSession::lis_write_reg(uint8_t reg, uint8_t val) const {
    return lis_write(lis_, reg, val);
}

std::optional<uint8_t> SensorSession::lis_read_reg(uint8_t reg) const {
    return lis_read(lis_, reg);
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

    // Ensure at least 10 ms have elapsed for SHT4x high-precision conversion (max 8.3 ms).
    // Use esp_rom_delay_us instead of vTaskDelay(pdMS_TO_TICKS(<10)) which truncates to 0 ticks at 100 Hz!
    const int64_t elapsed_us = esp_timer_get_time() - trigger_time_us_;
    if (elapsed_us < 10'000) {
        esp_rom_delay_us(static_cast<uint32_t>(10'000 - elapsed_us));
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

    if (enabled_.shock && is_cold_boot_ && lis_) {
        // Clear any startup HPF transient latch after Wi-Fi (HPF has settled by now).
        (void)lis_read_reg(kLisRegWakeUpSrc);
    }

    out.shock_detected = shock_detected_;
    out.shock_axes = shock_axes_;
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

bool reconfigure_lis2dw12_shock(bool enable, uint16_t threshold_mg) {
    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = board::kPinI2cSda;
    bus_cfg.scl_io_num = board::kPinI2cScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = false;

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return false;

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.scl_speed_hz = board::kI2cFreqHz;
    dev_cfg.device_address = board::kAddrLis2dw12;

    bool ok = false;
    i2c_master_dev_handle_t lis = nullptr;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &lis) == ESP_OK) {
        ok = configure_lis2dw12_registers(lis, enable, threshold_mg);
        (void)lis_read(lis, kLisRegWakeUpSrc);
        (void)lis_read(lis, kLisRegAllIntSrc);
        i2c_master_bus_rm_device(lis);
    }
    i2c_del_master_bus(bus);
    return ok;
}

TempHumSample sample_sht4x_only() {
    TempHumSample out{};

    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = board::kPinI2cSda;
    bus_cfg.scl_io_num = board::kPinI2cScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = false; // External 4.7k pull-ups (R1/R2)

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return out;

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.scl_speed_hz = board::kI2cFreqHz;
    dev_cfg.device_address = board::kAddrSht4x;

    i2c_master_dev_handle_t sht = nullptr;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &sht) == ESP_OK) {
        if (i2c_master_transmit(sht, &kSht4xCmdHighPrec, 1, 50) == ESP_OK) {
            // SHT4x high-precision measurement takes max 8.3 ms -> wait 9.0 ms exact.
            // Do NOT use vTaskDelay(pdMS_TO_TICKS(9)): at 100 Hz FreeRTOS tick it truncates to 0 ticks!
            esp_rom_delay_us(9000);
            std::array<uint8_t, 6> rx{};
            if (i2c_master_receive(sht, rx.data(), rx.size(), 50) == ESP_OK) {
                if (sht4x_crc8(&rx[0], 2) == rx[2] && sht4x_crc8(&rx[3], 2) == rx[5]) {
                    const uint16_t raw_t  = (static_cast<uint16_t>(rx[0]) << 8) | rx[1];
                    const uint16_t raw_rh = (static_cast<uint16_t>(rx[3]) << 8) | rx[4];
                    out.temp_c  = -45.0f + 175.0f * static_cast<float>(raw_t) / 65535.0f;
                    out.hum_pct = std::clamp(-6.0f + 125.0f * static_cast<float>(raw_rh) / 65535.0f, 0.0f, 100.0f);
                }
            }
        }
        i2c_master_bus_rm_device(sht);
    }
    i2c_del_master_bus(bus);
    return out;
}

} // namespace sensors
