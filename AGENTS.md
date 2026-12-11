# ESP32-C6 Low-Power Node — Istruzioni Progetto

## Regole operative (OBBLIGATORIE)
- **NON flashare MAI il dispositivo per conto tuo**: non eseguire mai `esphome run`, `esphome upload`, `idf.py flash`, `esptool write_flash` o OTA. Puoi compilare, validare configurazioni e preparare comandi, ma il flash lo esegue sempre e solo l'utente.
- **ESP-IDF**: installato in `/workspace/esp-idf`.
- **ESPHome**: installato in `.venv` (`esphome==2025.6.3`, allineato a Home Assistant `2025.6.3`). Le credenziali stanno in `esphome/secrets.yaml` (non committare mai segreti).
- **Shell utente**: `fish` (fornire comandi compatibili con `fish` o indicare `export.fish` quando rilevante).

## Stile di Codice Firmware (OBBLIGATORIO)
- **Linguaggio**: **C++17** (stile embedded moderno: C++11/14/17). Niente C anni '80!
- **Commenti nel codice**: **sempre in inglese** (brevi e tecnici).
- **Sì**: `constexpr`, `namespace`, `enum class`, `std::array`, `std::string`, `std::vector` (con `reserve()` dove sensato — il nodo vive ~150 ms per wake su 512 KB SRAM, nessuna frammentazione), `std::string_view`, `std::optional`, RAII per risorse hardware (GPIO/ADC_EN, I2C, socket, power-down garantiti da distruttori).
- **No**: niente `snprintf` su buffer `char[]` grezzi nello stack, niente macro `#define` per costanti tipizzate, niente puntatori grezzi dove basta un wrapper RAII o container STL.
- **Limiti embedded**: niente eccezioni C++ (`-fno-exceptions`), niente RTTI (`-fno-rtti`), niente `<iostream>`, evitare librerie/template inutilmente pesanti.
- *(Nota: il solo sorgente ULP `ulp/main.c` per LP-Core resta C perché compilato dalla toolchain RISC-V ULP di ESP-IDF.)*

## Hardware (`esp32-ulp-temp.kicad_sch`)
- **MCU**: `ESP32-C6-WROOM-1` (4 MB flash safe default).
- **Alimentazione**: 2×AA in diretta tramite P-MOSFET `Q1` (`AO3401A`, protezione inversione polarità) + 3×47 µF bulk (`C5`, `C7`, `C8`) + 100 nF (`C11`).
- **Clock**: **nessun quarzo esterno 32.768 kHz** (`GPIO0`/`GPIO1` sono usati da `BTN`/`HALL`).
- **Dominio LP**: tutti i segnali sensori (`GPIO0`–`GPIO7`) sono intenzionalmente instradati nel dominio LP (`LP_GPIO` / `LP_I2C`).

### Pinout
| GPIO | Net | Funzione / Note |
| :--- | :--- | :--- |
| `GPIO0` | `BTN` | `SW3` verso GND, pull-up 10k (`R5`) + 100 nF (`C2`), attivo LOW (`LP_GPIO0`) |
| `GPIO1` | `HALL` | `U3` **SM353LT** (AMR nanopower ~310 nA, push-pull, attivo LOW, `LP_GPIO1`) |
| `GPIO2` | `ADC_IN` | Partitore batteria `R3`/`R4` (10k/10k → ×2) + `C3` 100 nF (`ADC1_CH2`) |
| `GPIO3` | `ADC_EN` | Abilita partitore batteria: **open-drain LOW** per leggere (attendere ~10 ms), **High-Z** a riposo/sleep |
| `GPIO4` | `LED` | `LED1` rosso (`NCD0805R1`) + 1k (`R12`) verso GND, attivo HIGH |
| `GPIO5` | `ACC_INT` | `INT1` di `U5` **LIS2DW12TR** (`LP_GPIO5`) |
| `GPIO6` | `SDA` | Bus I2C / **`LP_I2C_SDA`** (pull-up 4.7k `R2`) |
| `GPIO7` | `SCL` | Bus I2C / **`LP_I2C_SCL`** (pull-up 4.7k `R1`) |
| `GPIO8` | — | Strapping pin, pull-up 10k (`R9`) |
| `GPIO9` | `BOOT` | Strapping pin, `SW1` verso GND + pull-up 10k (`R6`) |
| `GPIO12`/`13` | `USB_D-`/`D+` | `J1` USB Serial/JTAG nativo |
| `GPIO16`/`17` | `U0TXD`/`U0RXD` | `J2` UART0 (via 220 Ω, **senza DTR/RTS** — per reboot software post-flash usare `esptool --after watchdog-reset`) |

### Dispositivi I2C (`GPIO6` SDA / `GPIO7` SCL — tutti supportano 400 kHz)
- **`0x44`** — `U1` **SHT4x** (temperatura e umidità).
- **`0x10`** — `U2` **VEML7700-TT** (luce ambientale, filtrato `R13` 10 Ω + `C6` 22 µF). **IMPORTANTE**: mettere in shutdown (`ALS_SD = 1`) prima del deep sleep (~0.5 µA vs ~45 µA attivo).
- **`0x19`** — `U5` **LIS2DW12TR** (accelerometro 3 assi ULP, `CS=3.3V`, `SA0` pull-up 10k → `0x19`, `WHO_AM_I = 0x44`, `INT1` → `GPIO5`).

## Architettura Target Firmware ESP-IDF (`firmware-idf/`)
- **Obiettivo**: autonomia ≥4 anni su 2×AA Litio (Li-FeS₂, 3000 mAh), ~40 invii/giorno (soglia ΔT ≥ 0.2 °C + eventi `HALL`/`ACC_INT`/`BTN`).
- **Ottimizzazioni boot & Wi-Fi**:
  - Bootloader silenzioso (`BOOTLOADER_LOG_LEVEL_NONE`), `BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP=y`, `ESP_PHY_CALIBRATION_AND_DATA_STORAGE=y`.
  - Persistenza in `RTC_DATA_ATTR` di: BSSID, canale, PMK WPA2 pre-calcolata, IP/netmask/gateway da lease DHCP (con scadenza), ARP statico (`etharp_add_static_entry`) per gateway/broker.
  - Trasporto locale leggero (MQTT senza TLS o UDP).
- **LP-Core (`ulp/`)**:
  - Proprietario del bus `LP_I2C` (`GPIO6`/`GPIO7`): campiona SHT4x in autonomia e sveglia l'HP-Core solo su soglia ΔT / evento / heartbeat, passando i dati già letti in `RTC_SLOW_MEM`.
