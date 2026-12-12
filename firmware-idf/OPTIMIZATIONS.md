# Low-Power & Fast-Wake Optimizations (`firmware-idf`)

Measured on `ESP32-C6-WROOM-1` powered directly from 2×AA batteries (verified with Nordic **PPK2**):
- **Deep sleep standby current (full PCB, PPK2)**: **`11 µA`** (`0.950 C/day`)
- **Single warm wake charge (PPK2)**: **`~10 mC` (`2.78 µAh`)** per full cycle (deep sleep → SHT4x + VEML7700 + ADC + Wi-Fi + MQTT QoS 1 `PUBACK` + LED blink → deep sleep)
- **Cold boot**: `~2.6–8.5 s` (full 13-channel scan + PMK derivation + DHCP)
- **Warm wake duration**: **`74–81 ms` app** (`~105 ms` total incl. bootloader; `wifi=57–62 ms`, `tx=9–11 ms`)
- **40 wakes/day (PPK2 real numbers)**: `0.400 C/day` Wi-Fi (`4.63 µA` avg) + `0.950 C/day` sleep (`11 µA`) + `~0.017 C/day` LP-Core = **`1.37 C/day` (`~15.8 µA` avg)** → **~20+ years theoretical** (10+ years shelf-life limited on 2×AA Li-FeS₂)

---

## 1. Bootloader & System (`sdkconfig.defaults`)
- **Silent 2nd-stage bootloader** (`BOOTLOADER_LOG_LEVEL_NONE=y`): removes UART log blocking at boot.
- **Skip image validation on deep sleep wake** (`BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP=y`): skips SHA-256 flash verification on warm wakes (~29 ms from reset to `cpu_start`).
- **Fast flash read** (`QIO @ 80 MHz`) + **CPU at 160 MHz**: finishes active window faster (lower total mAs).
- **Suppressed ESP-IDF INFO/WARN logs** (`LOG_DEFAULT_LEVEL_ERROR=y`): saves ~300–350 ms of 115200-baud UART blocking per wake.
- **RF calibration stored in NVS** (`ESP_PHY_CALIBRATION_AND_DATA_STORAGE=y`): avoids full RF recalibration on every wake.
- **Wi-Fi NVS disabled** (`ESP_WIFI_NVS_ENABLED=n`): avoids flash reads/writes on every Wi-Fi init (state is kept in RTC RAM instead).
- **TX power capped at 15 dBm** (`ESP_PHY_MAX_WIFI_TX_POWER=15`): reduces peak current draw on 2×AA cells.
- **Lean lwIP**: IPv6 disabled (`LWIP_IPV6=n`), Gratuitous ARP disabled (`LWIP_ESP_GRATUITOUS_ARP=n`).

## 2. Wi-Fi & Network RTC Cache (`wifi_fast.cpp`)
All state is persisted in `RTC_DATA_ATTR` (survives deep sleep, zero flash wear):
- **Pre-computed WPA2 PMK**: derived once on cold boot via PBKDF2-SHA1 (`mbedtls_pkcs5_pbkdf2_hmac_ext`) and passed as 64 hex chars to `wpa_supplicant` so PBKDF2 is skipped on every warm wake.
- **Pinned BSSID & channel**: direct `WIFI_FAST_SCAN` on the cached AP and channel (zero channel scan). On cold boot or AP roam, scans all channels with `WIFI_CONNECT_AP_BY_SIGNAL` to pick the strongest AP.
- **Real DHCP lease caching**: reads the router's actual RFC 2131 T1 renewal time (`offered_t1_renew` / `offered_t0_lease / 2`) from lwIP `netif_dhcp_data()`. On warm wakes before T1 expires, stops DHCP (`esp_netif_dhcpc_stop`) and applies the cached IP/mask/gateway directly (`0` DHCP packets).
- **Static ARP injection**: caches resolved gateway and MQTT broker MAC addresses (`etharp_find_addr`) and injects them on warm wakes (`etharp_add_static_entry`) to skip ARP round-trips.
- **Fast fallback & outage protection**:
  - Rejects APs weaker than `-85 dBm` (`threshold.rssi = -85` + post-assoc RSSI check).
  - 700 ms timeout on cached AP, 3.5 s cap on warm fallback scan; roaming on the same LAN preserves IP/lease/ARP cache.
  - Non-blocking TCP `connect()` with a **600 ms** hard timeout (`select()`) + 1 s I/O timeout so a powered-off MQTT/HA server never hangs the node for 20 s.
  - Exponential backoff in `RTC_DATA_ATTR` on Wi-Fi or MQTT outages (`1 min → 5 min → 15 min → 30 min` cap), reset immediately on recovery or manual `BTN` (`GPIO0`) press.
  - IP/ARP cache is invalidated only after 2 consecutive failures (avoids unnecessary DHCP on brief broker restarts); HA Discovery retries automatically until confirmed sent.

## 3. Transport (`mqtt_mini.cpp`)
- **Raw lwIP TCP MQTT 3.1.1 client** (no TLS, no extra FreeRTOS tasks, `TCP_NODELAY=1`): `CONNECT` → `PUBLISH` (QoS 1 with `PUBACK`) → `DISCONNECT` completes in **12–28 ms** on local LAN.
- **ArduinoJson v7** for compact JSON serialization (`-fno-exceptions -fno-rtti`).

## 4. Sensors & Sleep Leakage (`sensors.cpp`, `main.cpp`)
- **Parallel sensor & ADC settling**: SHT4x (`0xFD`), VEML7700 (`Gain 2x, IT 50 ms`), and the battery divider (`ADC_EN` open-drain LOW, 150 µA) are all enabled *before* Wi-Fi connects, so conversions and `C3` settling finish in parallel with Wi-Fi (~0 ms wait).
- **I2C at 400 kHz** with internal pull-ups disabled (uses external 4.7 kΩ pull-ups).
- **RAII power-down guarantees**:
  - `SensorSession` destructor always puts **VEML7700** into shutdown (`ALS_SD=1`, ~0.5 µA vs ~45 µA active), disables `ADC_EN` (`GPIO3` → `GPIO_MODE_DISABLE`, no pulls, 0 µA divider leakage), and tears down I2C.
  - **LIS2DW12TR** put into power-down (~50 nA) on cold boot.
- **Zero internal pull-ups/pull-downs**: explicitly disabled on all externally pulled pins (`BTN`, `HALL`, `ACC_INT`, `ADC_EN`, `SDA`, `SCL`) to eliminate sleep leakage.
