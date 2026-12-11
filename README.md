# esp32-low-power-sensor-node

Ultra-low-power **ESP32-C6** Wi-Fi sensor node powered directly from 2×AA batteries.

- **Deep sleep**: `10 µA` (full board)
- **Warm wake → MQTT QoS 1 PUBACK → sleep**: `~75–81 ms` app (`~105 ms` total)
- **Sensors**: SHT4x (T/RH), VEML7700 (lux), LIS2DW12TR (accel), SM353LT (Hall), battery ADC
- **Home Assistant**: MQTT Auto-Discovery

## Layout

- [`firmware-idf/`](firmware-idf/) — C++17 ESP-IDF firmware (RTC Wi-Fi/PMK/DHCP/ARP cache, raw lwIP MQTT 3.1.1). See [`firmware-idf/OPTIMIZATIONS.md`](firmware-idf/OPTIMIZATIONS.md).
- [`esphome/`](esphome/) — Hardware bring-up config.

## Quick Start

```bash
cp firmware-idf/main/secrets.hpp.example firmware-idf/main/secrets.hpp
# edit firmware-idf/main/secrets.hpp
cd firmware-idf
idf.py set-target esp32c6
idf.py build
```
