#pragma once

// PRA32-U2 Filter - STM32 port
// Original: https://github.com/risgk/digital-synth-pra32-u2
// Modification: Replaced lookup table with real-time FPU coefficient computation
// for STM32F405 (Cortex-M4F with hardware FPU). Saves ~776 KB of flash.

#include "pra32-u2-common.h"
#include <math.h>

static INLINE int32_t soft_clip(int32_t value) {
    int32_t one       = (1 << 23);
    int32_t two_three = one * 2 / 3;
    volatile int32_t clamped =
         (value >  (+one))                       * (+two_three)
      +                       (value <  (-one))  * (-two_three)
      + ((value <= (+one)) && (value >= (-one))) *
        (value - (multiply_shift_right(multiply_shift_right(value << 5, value << 4, 32) << 5, value << 4, 32) / 3));
    return clamped;
}

// Compute biquad LPF/HPF coefficients using STM32F405 FPU
// Matches the original table generation from pra32-u2-generate-filter-table.rb
static void compute_filter_coefs(int16_t cutoff_current, uint8_t resonance_current,
                                  int32_t& b_2_over_a_0, int32_t& a_1_over_a_0, int32_t& a_2_over_a_0) {
    // Constants from pra32-u2-constants.h
    const int FILTER_TABLE_CUTOFF_EXT_BITS = 2;
    const int FILTER_TABLE_RESO_EXT_BITS   = 2;
    const int FILTER_TABLE_FRACTION_BITS   = 30;
    const int OCTAVES = 10;
    const float SAMPLING_RATE_F = 48000.0f;
    const float A4_FREQ_F = 440.0f;

    // Map cutoff_current (0..(254<<2)+1) to frequency index
    // f_idx is in units of (1/2 semitone) with 4x resolution
    float f_idx_raw = (float)cutoff_current / (float)(1 << FILTER_TABLE_CUTOFF_EXT_BITS);
    // Apply the same clamping as the Ruby script
    float f_idx = f_idx_raw - (float)(1 * 2);
    if (f_idx < (float)(-2)) f_idx = -2.0f;
    if (f_idx > 252.0f) f_idx = 252.0f;
    if (f_idx < 60.0f) f_idx = 60.0f;

    // Compute frequency: f_0 = 2^(f_idx/2 / (120/OCTAVES)) * (A4*2*16) * 2 / 2^(OCTAVES+1)
    float exponent = (f_idx / 2.0f) / (120.0f / (float)OCTAVES);
    float f_0 = powf(2.0f, exponent) * (A4_FREQ_F * 2.0f * 16.0f) * 2.0f / (float)(1 << (OCTAVES + 1));

    float f_0_over_f_s = f_0 / SAMPLING_RATE_F;
    if (f_0_over_f_s > 0.499f) f_0_over_f_s = 0.499f;

    float w_0 = 2.0f * (float)M_PI * f_0_over_f_s;

    // Map resonance_current (0..127) to Q
    // q = sqrt(2)^((res_id - 2*4) / (2*4)) where res_id = resonance_current >> (3 - FILTER_TABLE_RESO_EXT_BITS)
    uint8_t res_id = resonance_current >> (3 - FILTER_TABLE_RESO_EXT_BITS);
    float res_offset = (float)res_id - (float)(2 * (1 << FILTER_TABLE_RESO_EXT_BITS));
    float res_denom  = (float)(2 * (1 << FILTER_TABLE_RESO_EXT_BITS));
    float q = powf(sqrtf(2.0f), res_offset / res_denom);
    if (q < 0.1f) q = 0.1f;

    float sin_w0 = sinf(w_0);
    float cos_w0 = cosf(w_0);
    float alpha  = sin_w0 / (2.0f * q);

    float lpf_b_2 = (1.0f - cos_w0) / 2.0f;
    float a_0_f   = 1.0f + alpha;
    float a_1_f   = -2.0f * cos_w0;
    float a_2_f   = 1.0f - alpha;

    float scale = (float)(1 << FILTER_TABLE_FRACTION_BITS);

    b_2_over_a_0 = (int32_t)(lpf_b_2 / a_0_f * scale);
    a_1_over_a_0 = (int32_t)(a_1_f   / a_0_f * scale);
    a_2_over_a_0 = (int32_t)(a_2_f   / a_0_f * scale);
}

class PRA32_U2_Filter {
  int32_t         m_b_2_over_a_0;
  int32_t         m_a_1_over_a_0;
  int32_t         m_a_2_over_a_0;
  int32_t         m_z_1;
  int32_t         m_z_2;
  uint8_t         m_resonance_target;
  uint8_t         m_resonance_current;
  int16_t         m_cutoff_current;
  int16_t         m_cutoff_control;
  int16_t         m_cutoff_control_effective;
  int16_t         m_cutoff_eg_amt[2];
  int16_t         m_cutoff_lfo_amt[2];
  int16_t         m_cutoff_pitch_amt;
  uint8_t         m_filter_mode;
  int16_t         m_cutoff_breath_amt;
  int16_t         m_breath_controller;

public:
  PRA32_U2_Filter()
  : m_b_2_over_a_0()
  , m_a_1_over_a_0()
  , m_a_2_over_a_0()
  , m_z_1()
  , m_z_2()
  , m_resonance_target()
  , m_resonance_current()
  , m_cutoff_current()
  , m_cutoff_control()
  , m_cutoff_control_effective()
  , m_cutoff_eg_amt()
  , m_cutoff_lfo_amt()
  , m_cutoff_pitch_amt()
  , m_filter_mode()
  , m_cutoff_breath_amt()
  , m_breath_controller()
  {
    m_cutoff_current = 254;
    set_cutoff(127);
    set_resonance(0);
    set_cutoff_eg_amt(0, 64);
    set_cutoff_eg_amt(1, 64);
    set_cutoff_lfo_amt(0, 64);
    set_cutoff_lfo_amt(1, 64);
    set_cutoff_pitch_amt(0);
    update_coefs(0, 0, 60 << 8);
  }

  INLINE void set_cutoff(uint8_t controller_value) {
    m_cutoff_control = controller_value;
  }

  INLINE void set_resonance(uint8_t controller_value) {
    m_resonance_target = controller_value;
  }

  INLINE int8_t get_cutoff_mod_amt(uint8_t controller_value) {
    static int16_t cutoff_mod_amt_table[128] = {
      -120, -120, -120, -120, -120, -118, -116, -114,
      -112, -110, -108, -106, -104, -102, -100,  -98,
       -96,  -94,  -92,  -90,  -88,  -86,  -84,  -82,
       -80,  -78,  -76,  -74,  -72,  -70,  -68,  -66,
       -64,  -62,  -60,  -58,  -56,  -54,  -52,  -50,
       -48,  -46,  -44,  -42,  -40,  -38,  -36,  -34,
       -32,  -30,  -28,  -26,  -24,  -22,  -20,  -18,
       -16,  -14,  -12,  -10,   -8,   -6,   -4,   -2,
        +0,   +2,   +4,   +6,   +8,  +10,  +12,  +14,
       +16,  +18,  +20,  +22,  +24,  +26,  +28,  +30,
       +32,  +34,  +36,  +38,  +40,  +42,  +44,  +46,
       +48,  +50,  +52,  +54,  +56,  +58,  +60,  +62,
       +64,  +66,  +68,  +70,  +72,  +74,  +76,  +78,
       +80,  +82,  +84,  +86,  +88,  +90,  +92,  +94,
       +96,  +98, +100, +102, +104, +106, +108, +110,
      +112, +114, +116, +118, +120, +120, +120, +120,
    };
    return cutoff_mod_amt_table[controller_value];
  }

  INLINE void set_cutoff_eg_amt(uint8_t index, uint8_t controller_value) {
    m_cutoff_eg_amt[index] = get_cutoff_mod_amt(controller_value) << 1;
  }

  INLINE void set_cutoff_lfo_amt(uint8_t index, uint8_t controller_value) {
    m_cutoff_lfo_amt[index] = get_cutoff_mod_amt(controller_value) << 1;
  }

  INLINE void set_cutoff_pitch_amt(uint8_t controller_value) {
    m_cutoff_pitch_amt = ((controller_value - 64) + 4) >> 3;
  }

  INLINE void set_filter_mode(uint8_t controller_value) {
    m_filter_mode = controller_value;
  }

  INLINE void set_cutoff_breath_amt(uint8_t controller_value) {
    m_cutoff_breath_amt = get_cutoff_mod_amt(controller_value) << 1;
  }

  INLINE void set_breath_controller(uint8_t controller_value) {
    m_breath_controller = (controller_value * 16384) / 127;
  }

  INLINE void process_at_low_rate(uint8_t count, int16_t eg_input, int16_t lfo_input, uint16_t osc_pitch) {
    update_cutoff_control_effective();
    update_coefs(eg_input, lfo_input, osc_pitch);
  }

  INLINE int32_t process(int32_t audio_input_int24) {
    int32_t x_0 = audio_input_int24;
    int32_t y_0 =           m_z_1 + (multiply_shift_right(m_b_2_over_a_0, x_0,      32) << (32 - FILTER_TABLE_FRACTION_BITS));
    m_z_1       = soft_clip(m_z_2 + (multiply_shift_right(m_b_2_over_a_0, x_0 << 1, 32) << (32 - FILTER_TABLE_FRACTION_BITS))
                                  - (multiply_shift_right(m_a_1_over_a_0, y_0,      32) << (32 - FILTER_TABLE_FRACTION_BITS)));
    m_z_2       = soft_clip(        (multiply_shift_right(m_b_2_over_a_0, x_0,      32) << (32 - FILTER_TABLE_FRACTION_BITS))
                                  - (multiply_shift_right(m_a_2_over_a_0, y_0,      32) << (32 - FILTER_TABLE_FRACTION_BITS)));

    if (m_filter_mode >= 64) {
      y_0 = x_0 - y_0;
    }
    return y_0;
  }

private:
  INLINE void update_cutoff_control_effective() {
    m_cutoff_control_effective = m_cutoff_control;
  }

  INLINE void update_coefs(int16_t eg_input, int16_t lfo_input, uint16_t osc_pitch) {
    int16_t cutoff_candidate = m_cutoff_control_effective << (1 + 2);
    cutoff_candidate += (m_cutoff_eg_amt[0] * eg_input) >> (14 - 2);
    cutoff_candidate += (m_cutoff_eg_amt[1] * eg_input) >> (14 - 2);
    cutoff_candidate += (lfo_input * m_cutoff_lfo_amt[0]) >> (14 - 2);
    cutoff_candidate += (lfo_input * m_cutoff_lfo_amt[1]) >> (14 - 2);
    cutoff_candidate += (((osc_pitch - (60 << 8)) * m_cutoff_pitch_amt) + (1 << ((10 - 1) - 2))) >> (10 - 2);
    cutoff_candidate += (m_breath_controller * m_cutoff_breath_amt) >> (14 - 2);

    volatile int16_t cutoff_target = clamp(cutoff_candidate, 0, ((254 << 2) + 1));

    for (uint32_t i = 0; i < (4 * 2); ++i) {
      m_cutoff_current += (m_cutoff_current < cutoff_target);
      m_cutoff_current -= (m_cutoff_current > cutoff_target);
    }

    m_resonance_current += (m_resonance_current < m_resonance_target);
    m_resonance_current -= (m_resonance_current > m_resonance_target);

    // STM32 FPU-based real-time coefficient computation (replaces 776 KB lookup table)
    compute_filter_coefs(m_cutoff_current, m_resonance_current,
                         m_b_2_over_a_0, m_a_1_over_a_0, m_a_2_over_a_0);
  }
};
