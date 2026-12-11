#pragma once

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

inline float read_c6_battery_voltage() {
  static adc_oneshot_unit_handle_t adc_handle = nullptr;
  static adc_cali_handle_t cali_handle = nullptr;

  if (adc_handle == nullptr) {
    adc_oneshot_unit_init_cfg_t init_cfg = {};
    init_cfg.unit_id = ADC_UNIT_1;
    init_cfg.clk_src = ADC_DIGI_CLK_SRC_DEFAULT;
    init_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    adc_oneshot_new_unit(&init_cfg, &adc_handle);

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten = ADC_ATTEN_DB_12;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_2, &chan_cfg);

    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id = ADC_UNIT_1;
    cali_cfg.chan = ADC_CHANNEL_2;
    cali_cfg.atten = ADC_ATTEN_DB_12;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle) != ESP_OK) {
      cali_handle = nullptr;
    }
  }

  int sum = 0;
  for (int i = 0; i < 16; i++) {
    int raw = 0;
    adc_oneshot_read(adc_handle, ADC_CHANNEL_2, &raw);
    sum += raw;
  }
  int raw_avg = sum / 16;

  int mv = 0;
  if (cali_handle != nullptr) {
    adc_cali_raw_to_voltage(cali_handle, raw_avg, &mv);
  }
  // Partitore R3/R4 = 10k/10k -> fattore 2x
  return (mv * 2.0f) / 1000.0f;
}
