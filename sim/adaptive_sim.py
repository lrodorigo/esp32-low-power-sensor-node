#!/usr/bin/env python3
"""
Adaptive T/RH sampling simulator (1st-order & 2nd-order thermal/humidity profiles).
Mirrors firmware-idf/main/adaptive_sampler.cpp and generates clean SVG plots + Markdown report.
Zero external dependencies (Python 3 standard library only).
"""

from dataclasses import dataclass
import math
from pathlib import Path
import random
from typing import Callable, List, Tuple

# --- Firmware constants (exact match with adaptive_sampler.cpp) ---
ALPHA = 0.20
SIGMA_MULT = 3.0
TEMP_DELTA_MIN = 0.20
TEMP_DELTA_MAX = 0.60
HUM_DELTA_MIN = 1.50
HUM_DELTA_MAX = 5.00
BASE_SLEEP_S = 30
MAX_SILENT_STEP_S = 300
MAX_INTERVAL_S = 900

# --- Measured PPK2 energy model ---
TX_CHARGE_MC = 11.1        # Median warm Wi-Fi + MQTT wake (PPK2 measured)
SILENT_CHARGE_MC = 0.65    # HP-Core silent SHT4x-only wake (~30 ms, no RF)
SLEEP_CURRENT_UA = 14.0    # Deep sleep + LIS2DW12TR 50 Hz LP1
BATTERY_MAH = 3000.0       # 2xAA Li-FeS2


@dataclass
class AxisState:
    has_prev: bool = False
    has_sent: bool = False
    prev: float = 0.0
    last_sent: float = 0.0
    mean_d: float = 0.0
    var_d: float = 0.0


@dataclass
class SampleEvent:
    t_s: int
    temp: float
    hum: float
    should_tx: bool
    reason: str
    temp_std: float
    hum_std: float
    temp_th: float
    hum_th: float
    next_sleep_s: int


class AdaptiveSamplerSim:
    def __init__(self, base_sleep_s: int = BASE_SLEEP_S, max_interval_s: int = MAX_INTERVAL_S):
        self.base_s = max(base_sleep_s, 5)
        self.max_s = max(max_interval_s, self.base_s)
        self.temp = AxisState()
        self.hum = AxisState()
        self.last_tx_s = -1
        self.current_sample_s = self.base_s
        self.silent_wakes = 0

    @staticmethod
    def _update_axis(st: AxisState, val: float, d_min: float, d_max: float) -> Tuple[bool, bool, float, float]:
        if not st.has_prev:
            st.prev = val
            st.has_prev = True
            return (not st.has_sent), False, 0.0, d_min

        d = val - st.prev
        err = d - st.mean_d
        st.var_d = (1.0 - ALPHA) * st.var_d + ALPHA * err * err
        st.mean_d = (1.0 - ALPHA) * st.mean_d + ALPHA * d
        st.prev = val

        sigma = math.sqrt(max(0.0, st.var_d))
        th = max(d_min, min(d_max, SIGMA_MULT * sigma))
        moving = abs(d) >= 0.5 * d_min
        triggered = (not st.has_sent) or (abs(val - st.last_sent) >= th)
        return triggered, moving, sigma, th

    def step(self, t_s: int, temp: float, hum: float) -> SampleEvent:
        elapsed_s = (t_s - self.last_tx_s) if self.last_tx_s >= 0 else self.max_s

        t_trig, t_mov, t_sig, t_th = self._update_axis(self.temp, temp, TEMP_DELTA_MIN, TEMP_DELTA_MAX)
        h_trig, h_mov, h_sig, h_th = self._update_axis(self.hum, hum, HUM_DELTA_MIN, HUM_DELTA_MAX)

        heartbeat_due = elapsed_s >= self.max_s
        if self.last_tx_s < 0:
            should_tx, reason = True, "cold"
        elif t_trig:
            should_tx, reason = True, "temp"
        elif h_trig:
            should_tx, reason = True, "hum"
        elif heartbeat_due:
            should_tx, reason = True, "heartbeat"
        else:
            should_tx, reason = False, "silent"

        step_cap = min(MAX_SILENT_STEP_S, self.max_s)
        if t_trig or h_trig or t_mov or h_mov:
            self.current_sample_s = self.base_s
        else:
            self.current_sample_s = min(self.current_sample_s * 2, step_cap)

        if should_tx:
            self.temp.last_sent = temp
            self.temp.has_sent = True
            self.hum.last_sent = hum
            self.hum.has_sent = True
            self.last_tx_s = t_s
            self.silent_wakes = 0
            next_sleep_s = self.current_sample_s
        else:
            self.silent_wakes += 1
            rem_s = max(self.base_s, self.max_s - elapsed_s)
            next_sleep_s = min(self.current_sample_s, rem_s)

        return SampleEvent(
            t_s=t_s,
            temp=temp,
            hum=hum,
            should_tx=should_tx,
            reason=reason,
            temp_std=t_sig,
            hum_std=h_sig,
            temp_th=t_th,
            hum_th=h_th,
            next_sleep_s=next_sleep_s,
        )


# --- Physical thermal / humidity profile generators (1 s resolution, 4 hours = 14400 s) ---

def gen_first_order_room(duration_s: int = 14400) -> Tuple[List[float], List[float]]:
    """1st-order RC thermal model: radiator ON (t=30m), window open (t=120m..135m), cool down."""
    rng = random.Random(42)
    T = 19.5
    RH = 52.0
    ts, rhs = [], []
    for t in range(duration_s):
        if t < 1800:
            t_target, tau_t = 19.5, 1800.0
            rh_target, tau_rh = 52.0, 1800.0
        elif t < 7200:
            t_target, tau_t = 22.8, 1500.0  # Radiator ON (tau = 25 min)
            rh_target, tau_rh = 44.0, 1800.0
        elif t < 8100:
            t_target, tau_t = 15.0, 420.0   # Window opened for 15 min (tau = 7 min)
            rh_target, tau_rh = 62.0, 480.0
        else:
            t_target, tau_t = 21.2, 1800.0  # Window closed, slow recovery
            rh_target, tau_rh = 48.0, 2100.0

        T += (t_target - T) / tau_t
        RH += (rh_target - RH) / tau_rh
        ts.append(T + rng.gauss(0.0, 0.015))
        rhs.append(RH + rng.gauss(0.0, 0.08))
    return ts, rhs


def gen_second_order_hvac(duration_s: int = 14400) -> Tuple[List[float], List[float]]:
    """2nd-order underdamped system (zeta=0.32, overshoot + damped oscillation) on setpoint step."""
    rng = random.Random(43)
    y = 19.0
    v = 0.0
    wn = 2.0 * math.pi / 2600.0  # Natural period ~43 min
    zeta = 0.32
    ts, rhs = [], []
    for t in range(duration_s):
        u = 19.0 if t < 1200 else (22.5 if t < 9000 else 20.5)
        a = wn * wn * (u - y) - 2.0 * zeta * wn * v
        v += a
        y += v
        rh = 54.0 - 2.2 * (y - 19.0)
        ts.append(y + rng.gauss(0.0, 0.015))
        rhs.append(rh + rng.gauss(0.0, 0.08))
    return ts, rhs


def gen_bathroom_shower(duration_s: int = 14400) -> Tuple[List[float], List[float]]:
    """2nd-order / dual-tau bathroom shower: fast RH surge (+35% in 10 min) + slow exhaust decay."""
    rng = random.Random(44)
    T = 21.0
    RH = 48.0
    v_rh = 0.0
    ts, rhs = [], []
    for t in range(duration_s):
        if 2400 <= t < 3120:  # 12 min hot shower
            rh_sp, tau_rh = 92.0, 220.0
            t_sp, tau_t = 25.5, 360.0
        elif t < 2400:
            rh_sp, tau_rh = 48.0, 1200.0
            t_sp, tau_t = 21.0, 1200.0
        else:                 # Exhaust fan / door open decay
            rh_sp, tau_rh = 50.0, 1400.0
            t_sp, tau_t = 21.2, 1600.0

        # Slightly smoothed 2nd-order RH response
        target_rate = (rh_sp - RH) / tau_rh
        v_rh += (target_rate - v_rh) / 45.0
        RH += v_rh
        T += (t_sp - T) / tau_t
        ts.append(T + rng.gauss(0.0, 0.015))
        rhs.append(RH + rng.gauss(0.0, 0.08))
    return ts, rhs


def gen_quiet_then_drafty(duration_s: int = 14400) -> Tuple[List[float], List[float]]:
    """2h quiet night (flat) followed by 2h drafty/noisy corridor (auto-widening sigma band)."""
    rng = random.Random(45)
    ts, rhs = [], []
    for t in range(duration_s):
        if t < 7200:
            T = 20.0 + 0.05 * math.sin(2.0 * math.pi * t / 7200.0) + rng.gauss(0.0, 0.012)
            RH = 50.0 + rng.gauss(0.0, 0.06)
        else:
            # Oscillating draft (+/-0.22 C) + slow drift
            dt = t - 7200
            T = (20.0 + 0.22 * math.sin(2.0 * math.pi * dt / 180.0)
                 + 0.14 * math.sin(2.0 * math.pi * dt / 73.0)
                 + rng.gauss(0.0, 0.05))
            RH = 50.0 + 1.1 * math.sin(2.0 * math.pi * dt / 210.0) + rng.gauss(0.0, 0.25)
        ts.append(T)
        rhs.append(RH)
    return ts, rhs


@dataclass
class SimResult:
    name: str
    slug: str
    subtitle: str
    primary: str  # "temp" or "hum"
    duration_s: int
    t_series: List[float]
    rh_series: List[float]
    events: List[SampleEvent]
    tx_count: int
    silent_count: int
    fixed_tx_count: int
    rmse_t: float
    max_err_t: float
    rmse_rh: float
    max_err_rh: float
    charge_adapt_mc: float
    charge_fixed_mc: float
    years_adapt: float
    years_fixed: float


def run_scenario(name: str, slug: str, subtitle: str, primary: str,
                 gen_fn: Callable[[int], Tuple[List[float], List[float]]],
                 duration_s: int = 14400) -> SimResult:
    t_series, rh_series = gen_fn(duration_s)
    sim = AdaptiveSamplerSim()
    events: List[SampleEvent] = []

    t = 0
    while t < duration_s:
        ev = sim.step(t, t_series[t], rh_series[t])
        events.append(ev)
        t += ev.next_sleep_s

    # Reconstruct HA zero-order-hold curve from transmitted points only
    tx_events = [e for e in events if e.should_tx]
    sq_t, max_t, sq_rh, max_rh = 0.0, 0.0, 0.0, 0.0
    idx = 0
    for sec in range(duration_s):
        while idx + 1 < len(tx_events) and tx_events[idx + 1].t_s <= sec:
            idx += 1
        et = abs(t_series[sec] - tx_events[idx].temp)
        er = abs(rh_series[sec] - tx_events[idx].hum)
        sq_t += et * et
        sq_rh += er * er
        if et > max_t:
            max_t = et
        if er > max_rh:
            max_rh = er

    tx_count = len(tx_events)
    silent_count = len(events) - tx_count
    fixed_tx_count = duration_s // BASE_SLEEP_S

    sleep_mc = (SLEEP_CURRENT_UA * 1e-3) * duration_s  # uA * s -> uC -> mC (/1000)
    charge_adapt = sleep_mc + tx_count * TX_CHARGE_MC + silent_count * SILENT_CHARGE_MC
    charge_fixed = sleep_mc + fixed_tx_count * TX_CHARGE_MC

    avg_ua_adapt = (charge_adapt * 1000.0) / duration_s
    avg_ua_fixed = (charge_fixed * 1000.0) / duration_s
    years_adapt = (BATTERY_MAH * 1000.0) / (avg_ua_adapt * 24.0 * 365.25)
    years_fixed = (BATTERY_MAH * 1000.0) / (avg_ua_fixed * 24.0 * 365.25)

    return SimResult(
        name=name,
        slug=slug,
        subtitle=subtitle,
        primary=primary,
        duration_s=duration_s,
        t_series=t_series,
        rh_series=rh_series,
        events=events,
        tx_count=tx_count,
        silent_count=silent_count,
        fixed_tx_count=fixed_tx_count,
        rmse_t=math.sqrt(sq_t / duration_s),
        max_err_t=max_t,
        rmse_rh=math.sqrt(sq_rh / duration_s),
        max_err_rh=max_rh,
        charge_adapt_mc=charge_adapt,
        charge_fixed_mc=charge_fixed,
        years_adapt=years_adapt,
        years_fixed=years_fixed,
    )


def render_svg(res: SimResult, out_path: Path) -> None:
    W, H = 960, 470
    ML, MR = 64, 24
    PW = W - ML - MR

    # Panel 1 (top): signal + HA ZOH + silent dots + TX markers
    P1_Y, P1_H = 54, 235
    # Panel 2 (bottom): adaptive threshold & sigma + sample_s
    P2_Y, P2_H = 325, 105

    is_hum = (res.primary == "hum")
    series = res.rh_series if is_hum else res.t_series
    unit = "%RH" if is_hum else "°C"

    ymin = min(series)
    ymax = max(series)
    pad = max((ymax - ymin) * 0.12, 0.4 if not is_hum else 3.0)
    ymin -= pad
    ymax += pad

    def x_px(sec: float) -> float:
        return ML + (sec / res.duration_s) * PW

    def y1_px(val: float) -> float:
        return P1_Y + P1_H - ((val - ymin) / (ymax - ymin)) * P1_H

    th_max = HUM_DELTA_MAX * 1.15 if is_hum else TEMP_DELTA_MAX * 1.15

    def y2_px(val: float) -> float:
        return P2_Y + P2_H - (min(val, th_max) / th_max) * P2_H

    # Downsample continuous curve to every 15 s for crisp lightweight SVG
    curve_pts = " ".join(
        f"{x_px(s):.1f},{y1_px(series[s]):.1f}" for s in range(0, res.duration_s, 15)
    )

    # HA ZOH step polyline from TX events
    tx_events = [e for e in res.events if e.should_tx]
    zoh_parts: List[str] = []
    for i, ev in enumerate(tx_events):
        val = ev.hum if is_hum else ev.temp
        x0 = x_px(ev.t_s)
        y0 = y1_px(val)
        x1 = x_px(tx_events[i + 1].t_s if i + 1 < len(tx_events) else res.duration_s)
        zoh_parts.append(f"{x0:.1f},{y0:.1f} {x1:.1f},{y0:.1f}")
    zoh_pts = " ".join(zoh_parts)

    # Panel 2 polylines: adaptive threshold + 3*sigma (raw) + sample_s bars
    th_pts = " ".join(
        f"{x_px(e.t_s):.1f},{y2_px(e.hum_th if is_hum else e.temp_th):.1f}" for e in res.events
    )
    sig_pts = " ".join(
        f"{x_px(e.t_s):.1f},{y2_px(e.hum_std if is_hum else e.temp_std):.1f}" for e in res.events
    )

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">',
        '<style>'
        'text{font-family:system-ui,-apple-system,Segoe UI,sans-serif;fill:#e5e7eb}'
        '.title{font-size:15px;font-weight:700}'
        '.sub{font-size:11px;fill:#9ca3af}'
        '.ax{font-size:10px;fill:#9ca3af}'
        '.grid{stroke:#374151;stroke-width:0.7;stroke-dasharray:3,3}'
        '.box{fill:#111827;stroke:#374151;stroke-width:1}'
        '</style>',
        f'<rect width="{W}" height="{H}" rx="10" fill="#0f172a"/>',
        f'<text x="{ML}" y="24" class="title">{res.name}</text>',
        f'<text x="{ML}" y="40" class="sub">{res.subtitle}  |  TX: {res.tx_count} (vs {res.fixed_tx_count} fixed)  |  Silent: {res.silent_count}  |  Saving: {(1 - res.charge_adapt_mc/res.charge_fixed_mc)*100:.1f}%</text>',
        f'<rect x="{ML}" y="{P1_Y}" width="{PW}" height="{P1_H}" class="box"/>',
        f'<rect x="{ML}" y="{P2_Y}" width="{PW}" height="{P2_H}" class="box"/>',
    ]

    # Grid lines (time every 30 min)
    for m in range(0, 241, 30):
        gx = x_px(m * 60)
        lines.append(f'<line x1="{gx:.1f}" y1="{P1_Y}" x2="{gx:.1f}" y2="{P1_Y+P1_H}" class="grid"/>')
        lines.append(f'<line x1="{gx:.1f}" y1="{P2_Y}" x2="{gx:.1f}" y2="{P2_Y+P2_H}" class="grid"/>')
        lines.append(f'<text x="{gx:.1f}" y="{P2_Y+P2_H+16}" text-anchor="middle" class="ax">{m}m</text>')

    # Y1 ticks (5 ticks)
    for k in range(5):
        v = ymin + (ymax - ymin) * k / 4.0
        gy = y1_px(v)
        lines.append(f'<line x1="{ML}" y1="{gy:.1f}" x2="{ML+PW}" y2="{gy:.1f}" class="grid"/>')
        lbl = f"{v:.1f}{unit}" if not is_hum else f"{v:.0f}%"
        lines.append(f'<text x="{ML-6}" y="{gy+3.5:.1f}" text-anchor="end" class="ax">{lbl}</text>')

    # Y2 ticks (3 ticks)
    for k in range(3):
        v = th_max * k / 2.0
        gy = y2_px(v)
        lines.append(f'<line x1="{ML}" y1="{gy:.1f}" x2="{ML+PW}" y2="{gy:.1f}" class="grid"/>')
        lbl = f"{v:.2f}" if not is_hum else f"{v:.1f}"
        lines.append(f'<text x="{ML-6}" y="{gy+3.5:.1f}" text-anchor="end" class="ax">{lbl}</text>')

    lines.append(f'<text x="{ML+6}" y="{P2_Y+14}" class="ax">Adaptive threshold Δth (amber) &amp; σ (cyan) [{unit}]  |  gray bars = next sleep (30s..300s)</text>')

    # Sample interval subtle bars in Panel 2
    for e in res.events:
        bx = x_px(e.t_s)
        bh = (e.next_sleep_s / MAX_SILENT_STEP_S) * (P2_H * 0.45)
        lines.append(f'<line x1="{bx:.1f}" y1="{P2_Y+P2_H}" x2="{bx:.1f}" y2="{P2_Y+P2_H-bh:.1f}" stroke="#4b5563" stroke-width="2" opacity="0.55"/>')

    # Continuous physical signal & HA step curve
    lines.append(f'<polyline fill="none" stroke="#60a5fa" stroke-width="2" points="{curve_pts}"/>')
    lines.append(f'<polyline fill="none" stroke="#f59e0b" stroke-width="1.4" stroke-dasharray="4,3" opacity="0.9" points="{zoh_pts}"/>')

    # Silent wake markers (small gray dots) & TX markers (colored by reason)
    reason_colors = {
        "cold": "#a78bfa",
        "temp": "#ef4444",
        "hum": "#06b6d4",
        "heartbeat": "#10b981",
    }
    for e in res.events:
        cx = x_px(e.t_s)
        cy = y1_px(e.hum if is_hum else e.temp)
        if not e.should_tx:
            lines.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="2.2" fill="#9ca3af" opacity="0.75"/>')
        else:
            col = reason_colors.get(e.reason, "#f59e0b")
            lines.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="4.5" fill="{col}" stroke="#0f172a" stroke-width="1.2"/>')

    # Panel 2 threshold & sigma curves
    lines.append(f'<polyline fill="none" stroke="#f59e0b" stroke-width="1.8" points="{th_pts}"/>')
    lines.append(f'<polyline fill="none" stroke="#22d3ee" stroke-width="1.6" points="{sig_pts}"/>')

    # Legend (top-right inside Panel 1)
    lx = ML + PW - 375
    ly = P1_Y + 16
    lines.append(f'<rect x="{lx-8}" y="{ly-12}" width="377" height="22" rx="5" fill="#0f172a" opacity="0.82"/>')
    legend = [
        ("#60a5fa", "Physical"),
        ("#f59e0b", "HA step"),
        ("#9ca3af", "Silent"),
        ("#ef4444", "TX:temp"),
        ("#06b6d4", "TX:hum"),
        ("#10b981", "TX:hb"),
    ]
    ox = lx
    for col, lbl in legend:
        lines.append(f'<circle cx="{ox}" cy="{ly-1}" r="3.5" fill="{col}"/>')
        lines.append(f'<text x="{ox+7}" y="{ly+2.5}" class="ax">{lbl}</text>')
        ox += 62

    lines.append("</svg>")
    out_path.write_text("\n".join(lines), encoding="utf-8")


def write_markdown(results: List[SimResult], out_md: Path) -> None:
    lines = [
        "# Adaptive T/RH Sampling — Simulazione (1° e 2° Ordine)",
        "",
        "Simulazione fedele di `firmware-idf/main/adaptive_sampler.cpp` su **4 profili fisici realistici** (4 ore ciascuno, risoluzione 1 s, rumore SHT4x realistico).",
        "",
        "## Parametri simulati",
        f"- **EWMA innovazioni**: $\\alpha = {ALPHA}$, soglia $\\Delta_{{\\text{{th}}}} = \\text{{clamp}}(3\\sigma,\\ \\Delta_{{\\min}},\\ \\Delta_{{\\max}})$",
        f"- **Bande**: Temperatura `{TEMP_DELTA_MIN:.2f}–{TEMP_DELTA_MAX:.2f} °C` · Umidità `{HUM_DELTA_MIN:.1f}–{HUM_DELTA_MAX:.1f} %`",
        f"- **Sampling rate adattivo**: `{BASE_SLEEP_S} s` → raddoppia fino a `{MAX_SILENT_STEP_S} s` quando è calmo, torna subito a `{BASE_SLEEP_S} s` su variazione",
        f"- **Heartbeat massimo**: `{MAX_INTERVAL_S} s` (15 min)",
        f"- **Modello energetico (misurato su PPK2)**: TX Wi-Fi `{TX_CHARGE_MC} mC`, Silent wake HP-Core `{SILENT_CHARGE_MC} mC`, Deep sleep + LIS2DW12 `{SLEEP_CURRENT_UA} µA`, batteria `2×AA Li-FeS₂ (3000 mAh)`",
        "",
        "## Riepilogo numerico (finestra 4 ore)",
        "",
        "| Scenario | TX Adattivi | TX Fissi (30 s) | Silent Wakes | RMSE T / Max T | RMSE RH / Max RH | Carica 4h (mC) | Risparmio | Autonomia stimata |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]

    for r in results:
        saving = (1.0 - r.charge_adapt_mc / r.charge_fixed_mc) * 100.0
        lines.append(
            f"| **{r.name}** | {r.tx_count} | {r.fixed_tx_count} | {r.silent_count} | "
            f"`{r.rmse_t:.3f}°C` / `{r.max_err_t:.2f}°C` | `{r.rmse_rh:.2f}%` / `{r.max_err_rh:.1f}%` | "
            f"`{r.charge_adapt_mc:.0f}` vs `{r.charge_fixed_mc:.0f}` | **-{saving:.1f}%** | "
            f"**{r.years_adapt:.1f} anni** *(vs {r.years_fixed:.1f})* |"
        )

    lines.append("")
    lines.append("## Profili simulati")
    lines.append("")
    for r in results:
        lines.extend([
            f"### {r.name}",
            f"_{r.subtitle}_",
            "",
            f"![{r.name}](plots/{r.slug}.svg)",
            "",
        ])

    lines.extend([
        "## Come rigenerare",
        "```bash",
        "python3 sim/adaptive_sim.py",
        "```",
        "",
    ])
    out_md.write_text("\n".join(lines), encoding="utf-8")


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    plots_dir = root / "measures" / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)

    scenarios = [
        ("1. Termosifone + Finestra (1° ordine)", "sim_1st_order_room",
         "Modello RC 1° ordine: termosifone ON (30m), finestra aperta 15m (120m), recupero lento",
         "temp", gen_first_order_room),
        ("2. Riscaldamento con Overshoot (2° ordine)", "sim_2nd_order_hvac",
         "Modello 2° ordine sottosmorzato (ζ=0.32): sovraelongazione e oscillazione smorzata",
         "temp", gen_second_order_hvac),
        ("3. Bagno / Doccia (2° ordine RH)", "sim_bathroom_shower",
         "Picco rapido umidità (+35% in 12m) + decadimento lento con aspiratore",
         "hum", gen_bathroom_shower),
        ("4. Notte calma + Correnti d'aria rumorose", "sim_quiet_then_drafty",
         "2h piatte (sampling rallenta a 300s) + 2h turbolenza ±0.22°C (Δth si allarga da 0.20 a ~0.55°C)",
         "temp", gen_quiet_then_drafty),
    ]

    results: List[SimResult] = []
    for name, slug, subtitle, primary, fn in scenarios:
        res = run_scenario(name, slug, subtitle, primary, fn)
        render_svg(res, plots_dir / f"{slug}.svg")
        results.append(res)
        saving = (1.0 - res.charge_adapt_mc / res.charge_fixed_mc) * 100.0
        print(f"{name:44s} | TX={res.tx_count:3d}/{res.fixed_tx_count} | silent={res.silent_count:3d} | "
              f"RMSE_T={res.rmse_t:.3f}C | save={saving:5.1f}% | {res.years_adapt:4.1f}y")

    out_md = root / "measures" / "adaptive-sampling-sim.md"
    write_markdown(results, out_md)
    print(f"\nReport generated: {out_md}")


if __name__ == "__main__":
    main()
