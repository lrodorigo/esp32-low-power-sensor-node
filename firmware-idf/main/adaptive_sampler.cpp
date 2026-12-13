#include "adaptive_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>

#include "esp_attr.h"

namespace adaptive_sampler {

namespace {

constexpr uint32_t kRtcMagic       = 0xC6AD4902UL;
constexpr float    kAlpha          = 0.20f; // EWMA forgetting factor (~5-10 samples memory)
constexpr float    kSigmaMult      = 3.0f;  // Adaptive band = clamp(3 * sigma, min, max)
constexpr float    kTempDeltaMin   = 0.20f; // degC
constexpr float    kTempDeltaMax   = 0.60f; // degC
constexpr float    kHumDeltaMin    = 1.50f; // %RH
constexpr float    kHumDeltaMax    = 5.00f; // %RH
constexpr uint32_t kMaxSilentStepS = 300U;  // Cap silent sampling step at 5 min

struct AxisState {
    bool  has_prev;
    bool  has_sent;
    float prev;
    float last_sent;
    float mean_d; // EWMA of step-to-step delta (local slope)
    float var_d;  // EWMA of innovation variance (d - mean_d)^2
};

struct RtcState {
    uint32_t magic;
    AxisState temp;
    AxisState hum;
    bool     has_last_tx;
    int64_t  last_tx_epoch_s;
    uint32_t current_sample_sec;
    uint32_t silent_wakes;
};

RTC_DATA_ATTR RtcState s_rtc{};

void ensure_init(uint32_t base_sleep_sec) {
    if (s_rtc.magic != kRtcMagic) {
        std::memset(&s_rtc, 0, sizeof(s_rtc));
        s_rtc.magic = kRtcMagic;
        s_rtc.current_sample_sec = std::max<uint32_t>(base_sleep_sec, 5U);
    }
}

struct AxisEval {
    bool  triggered{false};
    bool  moving{false};
    float sigma{0.0f};
    float threshold{0.0f};
};

AxisEval update_axis(AxisState &st, float val, float d_min, float d_max) {
    AxisEval res{};
    if (!st.has_prev) {
        st.prev = val;
        st.has_prev = true;
        st.mean_d = 0.0f;
        st.var_d = 0.0f;
        res.sigma = 0.0f;
        res.threshold = d_min;
        res.triggered = !st.has_sent;
        return res;
    }

    const float d = val - st.prev;
    const float err = d - st.mean_d;
    st.var_d = (1.0f - kAlpha) * st.var_d + kAlpha * err * err;
    st.mean_d = (1.0f - kAlpha) * st.mean_d + kAlpha * d;
    st.prev = val;

    res.sigma = std::sqrt(std::max(0.0f, st.var_d));
    res.threshold = std::clamp(kSigmaMult * res.sigma, d_min, d_max);
    res.moving = (std::fabs(d) >= 0.5f * d_min);
    res.triggered = !st.has_sent || (std::fabs(val - st.last_sent) >= res.threshold);
    return res;
}

} // namespace

Decision evaluate(const std::optional<float> &temp_c,
                  const std::optional<float> &hum_pct,
                  uint32_t base_sleep_sec,
                  uint32_t max_interval_sec,
                  bool force_tx) {
    const uint32_t base_s = std::max<uint32_t>(base_sleep_sec, 5U);
    const uint32_t max_s  = std::max<uint32_t>(max_interval_sec, base_s);
    ensure_init(base_s);

    const int64_t now_s = static_cast<int64_t>(std::time(nullptr));
    const int64_t elapsed_s = (s_rtc.has_last_tx && now_s >= s_rtc.last_tx_epoch_s)
                                  ? (now_s - s_rtc.last_tx_epoch_s)
                                  : static_cast<int64_t>(max_s);

    AxisEval t_eval{};
    t_eval.threshold = kTempDeltaMin;
    if (temp_c.has_value()) {
        t_eval = update_axis(s_rtc.temp, *temp_c, kTempDeltaMin, kTempDeltaMax);
    }

    AxisEval h_eval{};
    h_eval.threshold = kHumDeltaMin;
    if (hum_pct.has_value()) {
        h_eval = update_axis(s_rtc.hum, *hum_pct, kHumDeltaMin, kHumDeltaMax);
    }

    Decision d{};
    d.temp_std = t_eval.sigma;
    d.hum_std  = h_eval.sigma;
    d.temp_th  = t_eval.threshold;
    d.hum_th   = h_eval.threshold;

    const bool heartbeat_due = (elapsed_s >= static_cast<int64_t>(max_s));
    if (force_tx) {
        d.should_tx = true;
        d.reason = "force";
    } else if (t_eval.triggered) {
        d.should_tx = true;
        d.reason = "temp";
    } else if (h_eval.triggered) {
        d.should_tx = true;
        d.reason = "hum";
    } else if (heartbeat_due) {
        d.should_tx = true;
        d.reason = "heartbeat";
    } else {
        d.should_tx = false;
        d.reason = "silent";
    }

    const uint32_t step_cap = std::min<uint32_t>(kMaxSilentStepS, max_s);
    if (t_eval.triggered || h_eval.triggered || t_eval.moving || h_eval.moving || force_tx) {
        // Activity detected: snap back to fast sampling to track transients cleanly.
        s_rtc.current_sample_sec = base_s;
    } else {
        // Calm environment: double silent sampling interval up to step_cap (max 5 min).
        const uint32_t cur = std::max<uint32_t>(s_rtc.current_sample_sec, base_s);
        s_rtc.current_sample_sec = std::min<uint32_t>(cur * 2U, step_cap);
    }

    if (d.should_tx) {
        d.silent_wakes = s_rtc.silent_wakes;
        d.next_sleep_sec = s_rtc.current_sample_sec;
    } else {
        ++s_rtc.silent_wakes;
        d.silent_wakes = s_rtc.silent_wakes;
        // Clamp sleep so we never overshoot the max_interval heartbeat deadline.
        const int64_t rem_s = std::max<int64_t>(5, static_cast<int64_t>(max_s) - elapsed_s);
        d.next_sleep_sec = static_cast<uint32_t>(
            std::min<int64_t>(s_rtc.current_sample_sec, rem_s));
    }

    return d;
}

void commit_tx(const std::optional<float> &temp_c,
               const std::optional<float> &hum_pct) {
    if (s_rtc.magic != kRtcMagic) return;
    if (temp_c.has_value()) {
        s_rtc.temp.last_sent = *temp_c;
        s_rtc.temp.has_sent = true;
    }
    if (hum_pct.has_value()) {
        s_rtc.hum.last_sent = *hum_pct;
        s_rtc.hum.has_sent = true;
    }
    s_rtc.has_last_tx = true;
    s_rtc.last_tx_epoch_s = static_cast<int64_t>(std::time(nullptr));
    s_rtc.silent_wakes = 0;
}

uint32_t current_sleep_sec(uint32_t fallback_sec) {
    if (s_rtc.magic == kRtcMagic && s_rtc.current_sample_sec >= 5U) {
        return s_rtc.current_sample_sec;
    }
    return fallback_sec;
}

void reset() {
    std::memset(&s_rtc, 0, sizeof(s_rtc));
}

} // namespace adaptive_sampler
