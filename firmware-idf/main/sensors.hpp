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
};

struct Readings {
    std::optional<float> temp_c;
    std::optional<float> hum_pct;
    std::optional<float> lux;
    float vbat_v{0.0f};
    bool hall_active{false};
    bool btn_pressed{false};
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
    float sample_battery_v() const;

    EnabledSensors enabled_{};
    i2c_master_bus_handle_t bus_{nullptr};
    i2c_master_dev_handle_t sht4x_{nullptr};
    i2c_master_dev_handle_t veml_{nullptr};
    int64_t trigger_time_us_{0};
    float vbat_v_{0.0f};
};

// Convert battery voltage to 0..100% using piecewise-linear discharge curve for 2xAA chemistry.
uint8_t battery_voltage_to_pct(float vbat_v, node_config::BatteryType type);

} // namespace sensors
