#pragma once

/*
 * VIDEODROME v1 — User Interface
 * 16×2 I2C LCD + rotary encoder with push-button
 *
 * Default pin assignments (change to match your wiring):
 *   I2C SDA  : PB7  (I2C1 SDA, Arduino "SDA")
 *   I2C SCL  : PB6  (I2C1 SCL, Arduino "SCL")
 *   LCD I2C  : address 0x27 (common PCF8574 backpack; try 0x3F if 0x27 fails)
 *
 *   Encoder A: PB12
 *   Encoder B: PB13
 *   Button   : PB14 (active-low, internal pull-up)
 *
 * If you do not have an LCD, define VIDEODROME_UI_SERIAL_ONLY before including
 * this header; all display output goes to Serial instead.
 *
 * Depends on the LiquidCrystal_I2C library (install via Library Manager).
 * If that library is not available, fall back to VIDEODROME_UI_SERIAL_ONLY.
 */

// ─── Configuration ────────────────────────────────────────────────────────────
// Uncomment the line below to replace the LCD with Serial debug output:
// #define VIDEODROME_UI_SERIAL_ONLY

#define UI_LCD_ADDR     0x27   // PCF8574 backpack I2C address
#define UI_LCD_COLS     16
#define UI_LCD_ROWS     2
#define UI_ENC_A_PIN    PB12
#define UI_ENC_B_PIN    PB13
#define UI_BTN_PIN      PB14
#define UI_DEBOUNCE_MS  5
#define UI_DISPLAY_MS   80     // Minimum ms between full display refreshes

// ─── Includes ─────────────────────────────────────────────────────────────────
#ifndef VIDEODROME_UI_SERIAL_ONLY
  // Attempt to use LCD; if the library is missing the compiler will fail with a
  // clear error — set VIDEODROME_UI_SERIAL_ONLY in that case.
  #include <Wire.h>
  #include <LiquidCrystal_I2C.h>
  #define UI_HAS_LCD 1
#endif

#include "pra32-u2-constants.h"
#include "videodrome-arp.h"

// ─── Parameter descriptor table ───────────────────────────────────────────────
// Maps a sequential UI index to a human-readable name + MIDI CC number.
struct UIParam {
  const char* name;   // Short name (≤6 chars for display)
  uint8_t     cc;     // MIDI CC number passed to synth.control_change()
};

static const UIParam k_ui_params[] = {
  { "O1Wave",  OSC_1_WAVE     },
  { "O1Shap",  OSC_1_SHAPE    },
  { "O1Mrph",  OSC_1_MORPH    },
  { "SubOsc",  MIXER_SUB_OSC  },
  { "O2Wave",  OSC_2_WAVE     },
  { "O2Crse",  OSC_2_COARSE   },
  { "O2Ptch",  OSC_2_PITCH    },
  { "OscMix",  MIXER_OSC_MIX  },
  { "FltCut",  FILTER_CUTOFF  },
  { "FltRes",  FILTER_RESO    },
  { "FltEG",   FILTER_EG_AMT  },
  { "FltKey",  FILTER_KEY_TRK },
  { "EGAtk",   EG_ATTACK      },
  { "EGDcy",   EG_DECAY       },
  { "EGSus",   EG_SUSTAIN     },
  { "EGRel",   EG_RELEASE     },
  { "EGOsc",   EG_OSC_AMT     },
  { "EGDst",   EG_OSC_DST     },
  { "Voice",   VOICE_MODE     },
  { "Porta",   PORTAMENTO     },
  { "LFOWav",  LFO_WAVE       },
  { "LFORate", LFO_RATE       },
  { "LFODep",  LFO_DEPTH      },
  { "LFOFad",  LFO_FADE_TIME  },
  { "LFOOsc",  LFO_OSC_AMT    },
  { "LFODst",  LFO_OSC_DST    },
  { "LFOFlt",  LFO_FILTER_AMT },
  { "AmpGn",   AMP_GAIN       },
  { "AmpAtk",  AMP_ATTACK     },
  { "AmpDcy",  AMP_DECAY      },
  { "AmpSus",  AMP_SUSTAIN    },
  { "AmpRel",  AMP_RELEASE    },
  { "FltMod",  FILTER_MODE    },
  { "EGAMod",  EG_AMP_MOD     },
  { "RelEqD",  REL_EQ_DECAY   },
  { "PBRng",   P_BEND_RANGE   },
  { "BthFlt",  BTH_FILTER_AMT },
  { "BthAmp",  BTH_AMP_MOD    },
  { "EGVel",   EG_VEL_SENS    },
  { "AmpVel",  AMP_VEL_SENS   },
  { "AftLFO",  AFT_T_LFO_AMT  },
  { "VcAsgn",  VOICE_ASGN_MODE},
  { "Pan",     PAN            },
  { "ChorMx",  CHORUS_MIX     },
  { "ChorRt",  CHORUS_RATE    },
  { "ChorDp",  CHORUS_DEPTH   },
  { "DlyLvl",  DELAY_LEVEL    },
  { "DlyTm",   DELAY_TIME     },
  { "DlyFbk",  DELAY_FEEDBACK },
  { "DlyMod",  DELAY_MODE     },
};

static const uint8_t k_ui_param_count =
    static_cast<uint8_t>(sizeof(k_ui_params) / sizeof(k_ui_params[0]));

// ─── UI mode ──────────────────────────────────────────────────────────────────
enum UIMode {
  UI_MODE_PROGRAM,   // Encoder selects program number
  UI_MODE_PARAM,     // Encoder selects which parameter to edit
  UI_MODE_VALUE,     // Encoder adjusts the current parameter value
  UI_MODE_ARP,       // Encoder adjusts arpeggiator mode
  UI_NUM_MODES
};

// ─── Volatile encoder state (written from ISR) ────────────────────────────────
static volatile int16_t s_enc_delta = 0;

static void enc_isr_a() {
  // Quadrature decode: rising edge on A; check B to determine direction
  if (digitalRead(UI_ENC_A_PIN) == digitalRead(UI_ENC_B_PIN)) {
    s_enc_delta--;
  } else {
    s_enc_delta++;
  }
}

// ─── VideodromeUI class ───────────────────────────────────────────────────────
class VideodromeUI {
public:
  VideodromeUI()
  : m_mode(UI_MODE_PROGRAM)
  , m_program(0)
  , m_param_idx(0)
  , m_param_value(64)
  , m_last_display_ms(0)
  , m_dirty(true)
  , m_btn_last_state(HIGH)
  , m_btn_last_change_ms(0)
  {}

  void begin() {
#ifdef UI_HAS_LCD
    m_lcd.init();
    m_lcd.backlight();
    m_lcd.clear();
    m_lcd.print(F("VIDEODROME v1"));
    m_lcd.setCursor(0, 1);
    m_lcd.print(F("STM32F405 port"));
    delay(1200);
    m_lcd.clear();
#else
    Serial.begin(115200);
    Serial.println(F("VIDEODROME v1 - STM32F405"));
#endif

    // Encoder pins
    pinMode(UI_ENC_A_PIN, INPUT_PULLUP);
    pinMode(UI_ENC_B_PIN, INPUT_PULLUP);
    pinMode(UI_BTN_PIN,   INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(UI_ENC_A_PIN), enc_isr_a, RISING);

    m_dirty = true;
  }

  // Called from main loop with current time, synth reference, and arp reference
  void update(uint32_t now_ms, PRA32_U2_Synth& synth, VideodromeArp& arp) {
    // ── Read encoder delta (atomic copy) ─────────────────────────────────────
    noInterrupts();
    int16_t delta = s_enc_delta;
    s_enc_delta   = 0;
    interrupts();

    if (delta != 0) {
      handle_encoder(delta, synth, arp);
      m_dirty = true;
    }

    // ── Read button (debounced) ───────────────────────────────────────────────
    const uint8_t btn = digitalRead(UI_BTN_PIN);
    if (btn != m_btn_last_state) {
      if ((now_ms - m_btn_last_change_ms) >= UI_DEBOUNCE_MS) {
        m_btn_last_change_ms = now_ms;
        m_btn_last_state     = btn;
        if (btn == LOW) {
          handle_button(synth, arp);
          m_dirty = true;
        }
      }
    }

    // ── Refresh display ───────────────────────────────────────────────────────
    if (m_dirty && (now_ms - m_last_display_ms) >= UI_DISPLAY_MS) {
      m_last_display_ms = now_ms;
      m_dirty           = false;
      refresh_display(synth, arp);
    }
  }

  // Called from control-panel callback or MIDI program change
  void notify_program_change(uint8_t prog) {
    m_program = prog & 0x0F;
    m_dirty   = true;
  }

  void on_control_change(uint8_t /*control_number*/) {
    m_dirty = true;
  }

private:
#ifdef UI_HAS_LCD
  LiquidCrystal_I2C m_lcd{UI_LCD_ADDR, UI_LCD_COLS, UI_LCD_ROWS};
#endif

  UIMode   m_mode;
  uint8_t  m_program;      // 0–15
  uint8_t  m_param_idx;    // index into k_ui_params[]
  uint8_t  m_param_value;  // 0–127
  uint32_t m_last_display_ms;
  bool     m_dirty;

  uint8_t  m_btn_last_state;
  uint32_t m_btn_last_change_ms;

  // ── Encoder action ─────────────────────────────────────────────────────────
  void handle_encoder(int16_t delta, PRA32_U2_Synth& synth, VideodromeArp& arp) {
    switch (m_mode) {

      case UI_MODE_PROGRAM: {
        int16_t p = static_cast<int16_t>(m_program) + delta;
        m_program = static_cast<uint8_t>(constrain(p, 0, PROGRAM_NUMBER_MAX));
        synth.program_change(m_program);
        break;
      }

      case UI_MODE_PARAM: {
        int16_t idx = static_cast<int16_t>(m_param_idx) + delta;
        m_param_idx = static_cast<uint8_t>(constrain(idx, 0, k_ui_param_count - 1));
        // Show the current value for the newly selected parameter.
        // We don't have a public getter, so display '---' until the encoder
        // moves in UI_MODE_VALUE.
        break;
      }

      case UI_MODE_VALUE: {
        int16_t v = static_cast<int16_t>(m_param_value) + delta;
        m_param_value = static_cast<uint8_t>(constrain(v, 0, 127));
        synth.control_change(k_ui_params[m_param_idx].cc, m_param_value);
        break;
      }

      case UI_MODE_ARP: {
        int16_t mode = static_cast<int16_t>(arp.m_mode) + delta;
        mode = constrain(mode, 0, static_cast<int16_t>(ARP_NUM_MODES) - 1);
        arp.m_mode = static_cast<ArpMode>(mode);
        break;
      }

      default:
        break;
    }
  }

  // ── Button action: cycle through UI modes ─────────────────────────────────
  void handle_button(PRA32_U2_Synth& /*synth*/, VideodromeArp& /*arp*/) {
    m_mode = static_cast<UIMode>((static_cast<uint8_t>(m_mode) + 1) % UI_NUM_MODES);
  }

  // ── Display refresh ───────────────────────────────────────────────────────
  void refresh_display(PRA32_U2_Synth& /*synth*/, VideodromeArp& arp) {
    char line0[UI_LCD_COLS + 1];
    char line1[UI_LCD_COLS + 1];
    memset(line0, ' ', UI_LCD_COLS);
    memset(line1, ' ', UI_LCD_COLS);
    line0[UI_LCD_COLS] = '\0';
    line1[UI_LCD_COLS] = '\0';

    switch (m_mode) {

      case UI_MODE_PROGRAM:
        snprintf(line0, sizeof(line0), "%-8s  Prog:%2u", "Program", m_program);
        snprintf(line1, sizeof(line1), "%-16s", "< btn: param >");
        break;

      case UI_MODE_PARAM:
        snprintf(line0, sizeof(line0), "Param:%-10s", k_ui_params[m_param_idx].name);
        snprintf(line1, sizeof(line1), "CC:%-3u  %-9s", k_ui_params[m_param_idx].cc,
                 "< btn: val >");
        break;

      case UI_MODE_VALUE:
        snprintf(line0, sizeof(line0), "%-6s  CC:%-3u",
                 k_ui_params[m_param_idx].name, k_ui_params[m_param_idx].cc);
        snprintf(line1, sizeof(line1), "Val:%-3u  %-9s", m_param_value, "< btn: arp >");
        break;

      case UI_MODE_ARP: {
        static const char* const k_arp_names[] = {
          "Off ", "Up  ", "Down", "UD  ", "Rand", "Ord "
        };
        const uint8_t arp_mode = static_cast<uint8_t>(arp.m_mode);
        const char*   arp_name = (arp_mode < ARP_NUM_MODES) ? k_arp_names[arp_mode] : "????";
        snprintf(line0, sizeof(line0), "ARP: %-4s BPM:%-3u", arp_name, arp.m_bpm);
        snprintf(line1, sizeof(line1), "Div:%u Oct:%u      ", arp.m_division + 1,
                 arp.m_octave_range);
        break;
      }

      default:
        break;
    }

    // Pad to column width and write
    for (uint8_t i = strlen(line0); i < UI_LCD_COLS; i++) line0[i] = ' ';
    for (uint8_t i = strlen(line1); i < UI_LCD_COLS; i++) line1[i] = ' ';

#ifdef UI_HAS_LCD
    m_lcd.setCursor(0, 0);
    m_lcd.print(line0);
    m_lcd.setCursor(0, 1);
    m_lcd.print(line1);
#else
    Serial.print(F("\r["));
    Serial.print(line0);
    Serial.print(F("|"));
    Serial.print(line1);
    Serial.print(F("]"));
#endif
  }
};
