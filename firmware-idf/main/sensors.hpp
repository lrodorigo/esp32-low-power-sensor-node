#pragma once

#include <cstdint>
#include <optional>
#include "driver/i2c_master.h"
#include "node_config.hpp"

namespace sensors {

struct EnabledSensors {
    bool temp_hum{true};
    bool lux{true};
    bool door{true};
    bool shock{true};
    uint16_t shock_ths_mg{350};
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
};

// Convert battery voltage to 0..100% using piecewise-linear discharge curve for 2xAA chemistry.
uint8_t battery_voltage_to_pct(float vbat_v, node_config::BatteryType type);

// Reconfigure LIS2DW12TR shock detection live (e.g. after MQTT threshold update)
// without rebooting. Opens I2C briefly, writes registers, and tears down I2C.
bool reconfigure_lis2dw12_shock(bool enable, uint16_t threshold_mg);

struct TempHumSample {
    std::optional<float> temp_c;
    std::optional<float> hum_pct;
};

// Ultra-fast SHT4x-only read (~10 ms) for silent adaptive wakes without Wi-Fi/ADC/VEML7700.
TempHumSample sample_sht4x_only();

} // namespace sensors
