# PPK2 Power Measurement Report — Round 1

- **File**: `measures/power-measure-round1.csv` (gitignored, 25 MB, `1,800,001` samples)
- **Hardware**: `ESP32-C6-WROOM-1` powered via Nordic PPK2 (Source Mode), full PCB populated (`SHT4x`, `VEML7700-TT`, `LIS2DW12TR`, `SM353LT`, `AO3401A`, `3×47 µF`)
- **Firmware**: `firmware-idf` Step 1 (HP-Core, 30 s timer wake, RTC Wi-Fi/PMK/DHCP/ARP cache, raw TCP MQTT QoS 1 `PUBACK`, TX power 15 dBm, LED blink on TX)
- **Capture span**: **97.2 minutes** real time (`193` wake bursts total; calibrated `dt = 3.240 ms/row` due to PPK2 CSV downsample timestamping)

---

## 1. Deep Sleep Floor (92.3 min of pure sleep)
- **Mean / Median**: **`10.79 µA`**
- **P10 – P90**: `10.67 – 10.91 µA` (**P99**: `11.01 µA`, **Min – Max**: `10.33 – 11.48 µA`)
- **Stability**: `0.00 µA` drift (`10.79 µA` first half vs `10.79 µA` second half), zero spurious spikes.

---

## 2. Wake Burst Statistics (`N = 191` complete warm wakes)
- **Cold boot (`#1`)**: `4.76 s`, `332.7 mC`, peak `246.4 mA`
- **Success rate**: **190 / 191 (`99.5%`)**

| Metric | Median | **Mean (incl. outliers)** | Min | P90 | P95 | Max |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Charge / wake** | **`11.09 mC`** | **`12.43 mC`** (`3.45 µAh`) | `7.40 mC` | `16.50 mC` | `20.73 mC` | `55.43 mC` |
| **Total duration** (boot + app) | **`165 ms`** | **`183 ms`** | `139 ms` | `230 ms` | `262 ms` | `732 ms` |
| **Peak current** (3.24 ms avg) | `181 mA` | `177 mA` | `122 mA` | `211 mA` | `219 mA` | `229 mA` |

### Charge Distribution
| Range | Count | Share |
| :--- | :---: | :---: |
| `< 10 mC` | 85 | `44.5%` |
| `10 – 12 mC` | 21 | `11.0%` |
| `12 – 15 mC` | 52 | `27.2%` |
| `15 – 20 mC` | 23 | `12.0%` |
| `20 – 30 mC` | 7 | `3.7%` |
| `> 30 mC` | 3 | `1.6%` |

### Anomalies Observed
- **3 slow wakes** (`#18`: 363 ms / 31.4 mC, `#35`: 369 ms / 27.1 mC, `#100`: 386 ms / 31.2 mC) — normal AP beacon / LAN contention retries; all succeeded.
- **1 backoff** (`#181` at `t = 90.6 min`): `732 ms`, `55.4 mC`, `next_sleep = 60.0 s` — matched the `700 ms` fast-connect timeout + fallback event race fixed in `wifi_fast.cpp`.

---

## 3. Battery Life Projections
Based on empirical **`10.79 µA`** deep sleep + **`12.43 mC`** mean warm wake (including outliers):

| Scenario | Wakes / day | Wi-Fi avg | **Total avg** | **2×AA Li-FeS₂ (2.8 Ah)** | **2×AA Alkaline (2.0 Ah)** |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **ΔT 0.2 °C + LP-Core** (`+0.2 µA`) | 40 | `5.75 µA` | **`16.74 µA`** | **~19.1 y** *(10+ y shelf-life)* | **~13.6 y** *(shelf-life)* |
| **Every 15 min** | 96 | `13.81 µA` | **`24.60 µA`** | **~13.0 y** | **~9.3 y** |
| **Every 10 min** | 144 | `20.71 µA` | **`31.50 µA`** | **~10.1 y** | **~7.2 y** |
| **Every 5 min** | 288 | `41.42 µA` | **`52.21 µA`** | **~6.1 y** | **~4.4 y** |
| **Every 1 min** | 1,440 | `207.10 µA` | **`217.89 µA`** | **~1.47 y** | **~1.05 y** |
| **30 s test interval** | 2,880 | `414.20 µA` | **`424.99 µA`** | **~0.75 y** | **~0.54 y** |
