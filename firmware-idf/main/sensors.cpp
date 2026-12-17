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
constexpr uint8_t  kLisRegOutXL       = 0x28;
constexpr uint8_t  kLisRegTapThsX     = 0x30;
constexpr uint8_t  kLisRegWakeUpThs   = 0x34;
constexpr uint8_t  kLisRegWakeUpDur   = 0x35;
constexpr uint8_t  kLisRegWakeUpSrc   = 0x38;
constexpr uint8_t  kLisRegSixdSrc     = 0x3A;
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

uint8_t compute_lis_sleep_ctrl6(const EnabledSensors &cfg) {
    const bool use_4g = cfg.shock && (cfg.shock_ths_mg > 1900U);
    const bool ultra_sens = cfg.shock && (cfg.shock_ths_mg < 100U);
    const uint8_t fs_bits = use_4g ? 0x10U : 0x00U;      // +/-4g vs +/-2g
    const uint8_t fds_bit = cfg.shock ? 0x08U : 0x00U;   // HPF for shock, LPF when shock OFF
    const uint8_t ln_bit  = ultra_sens ? 0x04U : 0x00U;  // LOW_NOISE for <100 mg
    return static_cast<uint8_t>(fs_bits | fds_bit | ln_bit);
}

std::string_view decode_sixd_pose(uint8_t src) {
    if (src & 0x20U) return "face_up";
    if (src & 0x10U) return "face_down";
    if (src & 0x08U) return "top_up";
    if (src & 0x04U) return "bottom_up";
    if (src & 0x02U) return "right_up";
    if (src & 0x01U) return "left_up";
    return "unknown";
}

bool configure_lis2dw12_registers(i2c_master_dev_handle_t lis, const EnabledSensors &cfg) {
    const auto who = lis_read(lis, kLisRegWhoAmI);
    if (!who.has_value()) return false;

    ESP_LOGI(kTag, "LIS2DW12 WHO_AM_I=0x%02X (expected 0x%02X)", *who, kLisExpectedWhoAmI);
    const bool any_active = cfg.shock || cfg.sixd || cfg.tilt;
    if (any_active) {
        const bool use_4g = cfg.shock && (cfg.shock_ths_mg > 1900U);
        const bool ultra_sens = cfg.shock && (cfg.shock_ths_mg < 100U);
        const uint8_t ctrl1 = ultra_sens ? 0x41U : 0x40U; // 50 Hz LP Mode 2 (14-bit) vs LP Mode 1 (12-bit)
        const uint8_t ctrl6 = compute_lis_sleep_ctrl6(cfg);
        const float lsb_mg = use_4g ? 62.5f : 31.25f;
        const int steps = static_cast<int>(std::round(static_cast<float>(cfg.shock_ths_mg) / lsb_mg));
        const uint8_t ths_reg = static_cast<uint8_t>(std::clamp(steps, 1, 63));
        const uint8_t tap_ths_x = static_cast<uint8_t>((cfg.sixd_ths_idx & 0x03U) << 5);
        const uint8_t ctrl4 = static_cast<uint8_t>((cfg.shock ? 0x20U : 0x00U) | (cfg.sixd ? 0x80U : 0x00U));
        const uint8_t ctrl7 = static_cast<uint8_t>(
            ((cfg.shock || cfg.sixd) ? 0x20U : 0x00U) | (cfg.sixd ? 0x01U : 0x00U)); // INT_EN | LPASS_ON6D

        bool ok = true;
        ok &= lis_write(lis, kLisRegCtrl7, 0x00U);     // Disable interrupts while configuring
        ok &= lis_write(lis, kLisRegCtrl2, 0x04U);     // IF_ADD_INC=1
        ok &= lis_write(lis, kLisRegCtrl6, ctrl6);     // FS + FDS + optional LOW_NOISE
        ok &= lis_write(lis, kLisRegTapThsX, tap_ths_x); // 6D_THS[1:0]
        ok &= lis_write(lis, kLisRegWakeUpThs, ths_reg);
        ok &= lis_write(lis, kLisRegWakeUpDur, 0x00U); // Single-sample shock
        ok &= lis_write(lis, kLisRegCtrl3, 0x00U);     // LIR=0 (pulsed), active-HIGH, push-pull
        ok &= lis_write(lis, kLisRegCtrl4Int1, ctrl4); // INT1_WU and/or INT1_6D -> GPIO5
        ok &= lis_write(lis, kLisRegCtrl1, ctrl1);     // 50 Hz LP1 or LP2
        ok &= lis_write(lis, kLisRegCtrl7, ctrl7);     // INTERRUPTS_ENABLE + LPASS_ON6D
        return ok;
    }

    // All accelerometer features disabled: power-down (~50 nA) and clear any previous latch.
    bool ok = true;
    ok &= lis_write(lis, kLisRegCtrl7, 0x00U);
    ok &= lis_write(lis, kLisRegCtrl4Int1, 0x00U);
    ok &= lis_write(lis, kLisRegCtrl1, 0x00U);
    (void)lis_read(lis, kLisRegWakeUpSrc);
    (void)lis_read(lis, kLisRegSixdSrc);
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
    if (enabled_.shock || enabled_.sixd) {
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

    const bool need_lis = is_cold_boot || enabled_.tilt || enabled_.sixd;
    const bool need_i2c = enabled_.temp_hum || enabled_.lux || need_lis;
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

            // Configure LIS2DW12TR on cold boot, and prepare LPF gravity read in parallel with Wi-Fi when tilt is ON.
            if (need_lis) {
                dev_cfg.device_address = board::kAddrLis2dw12;
                if (i2c_master_bus_add_device(bus_, &dev_cfg, &lis_) == ESP_OK) {
                    lis_sleep_ctrl6_ = compute_lis_sleep_ctrl6(enabled_);
                    if (is_cold_boot) {
                        configure_lis2dw12_registers(lis_, enabled_);
                    }
                    if (enabled_.tilt && enabled_.shock) {
                        // Temporarily switch CTRL6 FDS=0 (LPF) while Wi-Fi connects (~60 ms = 3 samples at 50 Hz)
                        // so OUT_X/Y/Z report pure gravity; ~SensorSession() restores FDS=1 before deep sleep.
                        lis_write_reg(kLisRegCtrl6, static_cast<uint8_t>(lis_sleep_ctrl6_ & ~0x08U));
                        restore_fds_ = true;
                    }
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
        if (restore_fds_) {
            // Restore FDS=1 (HPF) for shock detection before returning to deep sleep.
            lis_write_reg(kLisRegCtrl6, lis_sleep_ctrl6_);
        }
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

    // Ensure conversion is complete before reading: 55 ms for VEML7700, 45 ms for LIS2DW12 LPF settle,
    // or 10 ms for SHT4x only. Since Wi-Fi runs in parallel (~57-65 ms), extra wait is normally 0 ms.
    const int64_t min_wait_us = enabled_.lux ? 55'000LL : (restore_fds_ ? 45'000LL : 10'000LL);
    const int64_t elapsed_us = esp_timer_get_time() - trigger_time_us_;
    if (elapsed_us < min_wait_us) {
        esp_rom_delay_us(static_cast<uint32_t>(min_wait_us - elapsed_us));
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

    if (lis_) {
        if (enabled_.sixd) {
            if (auto src = lis_read_reg(kLisRegSixdSrc); src.has_value()) {
                out.sixd_triggered = ((*src & 0x40U) != 0);
                out.pose_6d = decode_sixd_pose(*src);
            }
        }
        if (enabled_.tilt) {
            std::array<uint8_t, 6> rx{};
            if (i2c_master_transmit_receive(lis_, &kLisRegOutXL, 1, rx.data(), rx.size(), 50) == ESP_OK) {
                const int16_t raw_x = static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[0]);
                const int16_t raw_y = static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[2]);
                const int16_t raw_z = static_cast<int16_t>((static_cast<uint16_t>(rx[5]) << 8) | rx[4]);
                const float fs_mg = (enabled_.shock && enabled_.shock_ths_mg > 1900U) ? 4000.0f : 2000.0f;
                const float scale = fs_mg / 32768.0f;
                out.gx_mg = static_cast<int16_t>(std::round(static_cast<float>(raw_x) * scale));
                out.gy_mg = static_cast<int16_t>(std::round(static_cast<float>(raw_y) * scale));
                out.gz_mg = static_cast<int16_t>(std::round(static_cast<float>(raw_z) * scale));
                out.has_accel = true;

                const int16_t rx_mg = enabled_.has_pose_ref ? enabled_.ref_gx_mg : static_cast<int16_t>(0);
                const int16_t ry_mg = enabled_.has_pose_ref ? enabled_.ref_gy_mg : static_cast<int16_t>(0);
                const int16_t rz_mg = enabled_.has_pose_ref ? enabled_.ref_gz_mg : static_cast<int16_t>(1000);
                const float deg = compute_tilt_deg(out.gx_mg, out.gy_mg, out.gz_mg, rx_mg, ry_mg, rz_mg);
                out.tilt_deg = deg;
                out.tilt_active = (deg >= static_cast<float>(enabled_.tilt_ths_deg));
            }
        }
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

float compute_tilt_deg(int16_t gx_mg, int16_t gy_mg, int16_t gz_mg,
                       int16_t rx_mg, int16_t ry_mg, int16_t rz_mg) {
    const float fx = static_cast<float>(gx_mg);
    const float fy = static_cast<float>(gy_mg);
    const float fz = static_cast<float>(gz_mg);
    const float frx = static_cast<float>(rx_mg);
    const float fry = static_cast<float>(ry_mg);
    const float frz = static_cast<float>(rz_mg);
    const float n1 = std::sqrt(fx * fx + fy * fy + fz * fz);
    const float n2 = std::sqrt(frx * frx + fry * fry + frz * frz);
    if (n1 < 100.0f || n2 < 100.0f) return 0.0f;
    const float cos_a = std::clamp((fx * frx + fy * fry + fz * frz) / (n1 * n2), -1.0f, 1.0f);
    return std::acos(cos_a) * (180.0f / 3.14159265f);
}

bool reconfigure_lis2dw12(const EnabledSensors &cfg) {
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
        ok = configure_lis2dw12_registers(lis, cfg);
        (void)lis_read(lis, kLisRegWakeUpSrc);
        (void)lis_read(lis, kLisRegSixdSrc);
        (void)lis_read(lis, kLisRegAllIntSrc);
        i2c_master_bus_rm_device(lis);
    }
    i2c_del_master_bus(bus);
    return ok;
}

AccelSample sample_averaged_gravity(const EnabledSensors &restore_cfg, uint32_t duration_ms) {
    AccelSample out{};

    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = board::kPinI2cSda;
    bus_cfg.scl_io_num = board::kPinI2cScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = false;

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return out;

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.scl_speed_hz = board::kI2cFreqHz;
    dev_cfg.device_address = board::kAddrLis2dw12;

    i2c_master_dev_handle_t lis = nullptr;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &lis) == ESP_OK) {
        // Switch temporarily to 50 Hz LP Mode 2 (14-bit), +/-2g, LPF (FDS=0), LOW_NOISE=1.
        lis_write(lis, kLisRegCtrl7, 0x00U);
        lis_write(lis, kLisRegCtrl2, 0x04U);
        lis_write(lis, kLisRegCtrl6, 0x04U); // FS=+/-2g, FDS=0 (LPF), LOW_NOISE=1
        lis_write(lis, kLisRegCtrl1, 0x41U); // 50 Hz, LP Mode 2 (14-bit)

        // Blink LED during calibration so the user knows not to move the window/device.
        gpio_config_t led_cfg{};
        led_cfg.pin_bit_mask = (1ULL << board::kPinLed);
        led_cfg.mode = GPIO_MODE_OUTPUT;
        led_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        led_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        led_cfg.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&led_cfg);
        gpio_set_level(board::kPinLed, 1);

        // Initial settle (300 ms) to let LPF and any finger tap vibrations die out.
        vTaskDelay(pdMS_TO_TICKS(300));

        constexpr float kScale2g = 2000.0f / 32768.0f;
        constexpr float kLpfAlpha = 0.10f; // Exponential LPF (tau ~ 200 ms at 50 Hz)
        const uint32_t total_steps = std::max<uint32_t>(duration_ms / 20U, 25U);
        const uint32_t warmup_steps = std::min<uint32_t>(35U, total_steps / 4U); // First ~700 ms LPF warmup

        bool lpf_init = false;
        float fx = 0.0f, fy = 0.0f, fz = 0.0f;
        double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
        uint32_t count = 0;

        for (uint32_t i = 0; i < total_steps; ++i) {
            // Subtle LED pulse every 240 ms (on 40 ms, off 200 ms).
            gpio_set_level(board::kPinLed, ((i % 12U) < 2U) ? 1 : 0);

            std::array<uint8_t, 6> rx{};
            if (i2c_master_transmit_receive(lis, &kLisRegOutXL, 1, rx.data(), rx.size(), 50) == ESP_OK) {
                const int16_t raw_x = static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[0]);
                const int16_t raw_y = static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[2]);
                const int16_t raw_z = static_cast<int16_t>((static_cast<uint16_t>(rx[5]) << 8) | rx[4]);
                const float mx = static_cast<float>(raw_x) * kScale2g;
                const float my = static_cast<float>(raw_y) * kScale2g;
                const float mz = static_cast<float>(raw_z) * kScale2g;
                if (!lpf_init) {
                    fx = mx; fy = my; fz = mz;
                    lpf_init = true;
                } else {
                    fx = (1.0f - kLpfAlpha) * fx + kLpfAlpha * mx;
                    fy = (1.0f - kLpfAlpha) * fy + kLpfAlpha * my;
                    fz = (1.0f - kLpfAlpha) * fz + kLpfAlpha * mz;
                }
                if (i >= warmup_steps) {
                    sum_x += fx;
                    sum_y += fy;
                    sum_z += fz;
                    ++count;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        gpio_set_level(board::kPinLed, 0);
        led_cfg.mode = GPIO_MODE_DISABLE;
        gpio_config(&led_cfg);

        if (count > 0) {
            out.gx_mg = static_cast<int16_t>(std::round(sum_x / static_cast<double>(count)));
            out.gy_mg = static_cast<int16_t>(std::round(sum_y / static_cast<double>(count)));
            out.gz_mg = static_cast<int16_t>(std::round(sum_z / static_cast<double>(count)));
            out.valid = true;
        }

        // Restore normal sleep/interrupt LIS2DW12TR configuration.
        configure_lis2dw12_registers(lis, restore_cfg);
        (void)lis_read(lis, kLisRegWakeUpSrc);
        (void)lis_read(lis, kLisRegSixdSrc);
        (void)lis_read(lis, kLisRegAllIntSrc);
        i2c_master_bus_rm_device(lis);
    }
    i2c_del_master_bus(bus);
    return out;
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
