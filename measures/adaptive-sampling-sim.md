# Adaptive T/RH Sampling — Simulazione (1° e 2° Ordine)

Simulazione fedele di `firmware-idf/main/adaptive_sampler.cpp` su **4 profili fisici realistici** (4 ore ciascuno, risoluzione 1 s, rumore SHT4x realistico).

## Parametri simulati
- **EWMA innovazioni**: $\alpha = 0.2$, soglia $\Delta_{\text{th}} = \text{clamp}(3\sigma,\ \Delta_{\min},\ \Delta_{\max})$
- **Bande**: Temperatura `0.20–0.60 °C` · Umidità `1.5–5.0 %`
- **Sampling rate adattivo**: `30 s` → raddoppia fino a `300 s` quando è calmo, torna subito a `30 s` su variazione
- **Heartbeat massimo**: `900 s` (15 min)
- **Modello energetico (misurato su PPK2)**: TX Wi-Fi `11.1 mC`, Silent wake HP-Core `0.65 mC`, Deep sleep + LIS2DW12 `14.0 µA`, batteria `2×AA Li-FeS₂ (3000 mAh)`

## Riepilogo numerico (finestra 4 ore)

| Scenario | TX Adattivi | TX Fissi (30 s) | Silent Wakes | RMSE T / Max T | RMSE RH / Max RH | Carica 4h (mC) | Risparmio | Autonomia stimata |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1. Termosifone + Finestra (1° ordine)** | 43 | 480 | 112 | `0.168°C` / `1.00°C` | `0.40%` / `1.9%` | `752` vs `5530` | **-86.4%** | **6.6 anni** *(vs 0.9)* |
| **2. Riscaldamento con Overshoot (2° ordine)** | 39 | 480 | 90 | `0.130°C` / `0.79°C` | `0.32%` / `1.8%` | `693` vs `5530` | **-87.5%** | **7.1 anni** *(vs 0.9)* |
| **3. Bagno / Doccia (2° ordine RH)** | 28 | 480 | 78 | `0.255°C` / `2.55°C` | `3.13%` / `33.4%` | `563` vs `5530` | **-89.8%** | **8.8 anni** *(vs 0.9)* |
| **4. Notte calma + Correnti d'aria rumorose** | 24 | 480 | 206 | `0.196°C` / `0.76°C` | `0.88%` / `3.1%` | `602` vs `5530` | **-89.1%** | **8.2 anni** *(vs 0.9)* |

## Profili simulati

### 1. Termosifone + Finestra (1° ordine)
_Modello RC 1° ordine: termosifone ON (30m), finestra aperta 15m (120m), recupero lento_

![1. Termosifone + Finestra (1° ordine)](plots/sim_1st_order_room.svg)

### 2. Riscaldamento con Overshoot (2° ordine)
_Modello 2° ordine sottosmorzato (ζ=0.32): sovraelongazione e oscillazione smorzata_

![2. Riscaldamento con Overshoot (2° ordine)](plots/sim_2nd_order_hvac.svg)

### 3. Bagno / Doccia (2° ordine RH)
_Picco rapido umidità (+35% in 12m) + decadimento lento con aspiratore_

![3. Bagno / Doccia (2° ordine RH)](plots/sim_bathroom_shower.svg)

### 4. Notte calma + Correnti d'aria rumorose
_2h piatte (sampling rallenta a 300s) + 2h turbolenza ±0.22°C (Δth si allarga da 0.20 a ~0.55°C)_

![4. Notte calma + Correnti d'aria rumorose](plots/sim_quiet_then_drafty.svg)

## Come rigenerare
```bash
python3 sim/adaptive_sim.py
```
