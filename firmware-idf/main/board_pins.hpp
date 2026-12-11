#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"

namespace board {

// ESP32-C6-WROOM-1 pinout (esp32-ulp-temp.kicad_sch) — all in LP domain (GPIO0-GPIO7).
inline constexpr gpio_num_t kPinBtn    = GPIO_NUM_0; // SW3 to GND, external 10k pull-up, active LOW
inline constexpr gpio_num_t kPinHall   = GPIO_NUM_1; // U3 SM353LT push-pull, active LOW
inline constexpr gpio_num_t kPinAdcIn  = GPIO_NUM_2; // Battery divider R3/R4 10k/10k (x2) + C3 100nF
inline constexpr gpio_num_t kPinAdcEn  = GPIO_NUM_3; // Open-drain LOW to measure, High-Z when idle
inline constexpr gpio_num_t kPinLed    = GPIO_NUM_4; // LED1 red + 1k to GND, active HIGH
inline constexpr gpio_num_t kPinAccInt = GPIO_NUM_5; // U5 LIS2DW12TR INT1
inline constexpr gpio_num_t kPinI2cSda = GPIO_NUM_6; // LP_I2C_SDA (external 4.7k pull-up)
inline constexpr gpio_num_t kPinI2cScl = GPIO_NUM_7; // LP_I2C_SCL (external 4.7k pull-up)

inline constexpr adc_unit_t    kBatteryAdcUnit    = ADC_UNIT_1;
inline constexpr adc_channel_t kBatteryAdcChannel = ADC_CHANNEL_2; // GPIO2
inline constexpr float         kBatteryDivider    = 2.0f;          // R3 = R4 = 10k

// I2C bus (400 kHz supported by all three devices).
inline constexpr uint32_t kI2cFreqHz    = 400'000;
inline constexpr uint8_t  kAddrVeml7700 = 0x10;
inline constexpr uint8_t  kAddrLis2dw12 = 0x19;
inline constexpr uint8_t  kAddrSht4x    = 0x44;

} // namespace board
