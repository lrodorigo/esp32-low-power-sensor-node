#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include "driver/i2c_master.h"
#include "node_config.hpp"

namespace sensors {

struct EnabledSensors {
    bool temp_hum{true};
    bool lux{true};
    bool door{true};
    bool shock{true};
    uint16_t shock_ths_mg{350};
    bool tilt{false};
    uint8_t tilt_ths_deg{8};
    bool sixd{false};
    uint8_t sixd_ths_idx{2};
    bool has_pose_ref{false};
    int16_t ref_gx_mg{0};
    int16_t ref_gy_mg{0};
    int16_t ref_gz_mg{1000};
};

struct Readings {
    std::optional<float> temp_c;
    std::optional<float> hum_pct;
    std::optional<float> lux;
    float vbat_v{0.0f};
    bool hall_active{false};
    bool btn_pressed{false};
    bool shock_detected{false};
    uint8_t shock_axes{0}; // Bitmask: bit0=Z, bit1=Y, bit2=X
    bool has_accel{false};
    int16_t gx_mg{0};
    int16_t gy_mg{0};
    int16_t gz_mg{0};
    std::optional<float> tilt_deg;
    bool tilt_active{false};
    std::string_view pose_6d; // "face_up", "face_down", "top_up", "bottom_up", "right_up", "left_up"
    bool sixd_triggered{false};
};

// RAII session: triggers enabled sensors + battery divider (ADC_EN) in parallel with Wi-Fi,
// and guarantees VEML7700 shutdown (ALS_SD = 1), ADC_EN High-Z, and I2C teardown on destruction.
class SensorSession {
public:
    explicit SensorSession(bool is_cold_boot, EnabledSensors enabled = {});
    ~SensorSession();

    SensorSession(const SensorSession &) = delete;
    SensorSession &operator=(const SensorSession &) = delete;

    void collect(Readings &out);

private:
    bool veml_write_reg(uint8_t reg, uint16_t val) const;
    std::optional<uint16_t> veml_read_reg(uint8_t reg) const;
    bool lis_write_reg(uint8_t reg, uint8_t val) const;
    std::optional<uint8_t> lis_read_reg(uint8_t reg) const;
    float sample_battery_v() const;

    bool is_cold_boot_{false};
    EnabledSensors enabled_{};
    i2c_master_bus_handle_t bus_{nullptr};
    i2c_master_dev_handle_t sht4x_{nullptr};
    i2c_master_dev_handle_t veml_{nullptr};
    i2c_master_dev_handle_t lis_{nullptr};
    int64_t trigger_time_us_{0};
    float vbat_v_{0.0f};
    bool shock_detected_{false};
    uint8_t shock_axes_{0};
    bool restore_fds_{false};
    uint8_t lis_sleep_ctrl6_{0x08};
};

// Convert battery voltage to 0..100% using piecewise-linear discharge curve for 2xAA chemistry.
uint8_t battery_voltage_to_pct(float vbat_v, node_config::BatteryType type);

// Compute angle (degrees, 0..180) between measured gravity vector and calibrated reference.
float compute_tilt_deg(int16_t gx_mg, int16_t gy_mg, int16_t gz_mg,
                       int16_t rx_mg, int16_t ry_mg, int16_t rz_mg);

// Reconfigure LIS2DW12TR shock/6D/tilt registers live (e.g. after MQTT threshold update)
// without rebooting. Opens I2C briefly, writes registers, and tears down I2C.
bool reconfigure_lis2dw12(const EnabledSensors &cfg);

struct AccelSample {
    bool valid{false};
    int16_t gx_mg{0};
    int16_t gy_mg{0};
    int16_t gz_mg{0};
};

// Low-pass filtered + averaged gravity vector over duration_ms (default 5 s at 50 Hz, 14-bit LOW_NOISE)
// for rock-solid pose calibration, then restores normal LIS2DW12TR registers.
AccelSample sample_averaged_gravity(const EnabledSensors &restore_cfg, uint32_t duration_ms = 5000);

struct TempHumSample {
    std::optional<float> temp_c;
    std::optional<float> hum_pct;
};

// Ultra-fast SHT4x-only read (~10 ms) for silent adaptive wakes without Wi-Fi/ADC/VEML7700.
TempHumSample sample_sht4x_only();

} // namespace sensors
