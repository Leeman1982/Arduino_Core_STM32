/*
 * VIDEODROME v1 — Polyphonic Synthesizer for STM32F405
 *
 * Based on PRA32-U2 by Ricard Wanderlof (github.com/ricardwanderlof/pra32-u2)
 * STM32F405 port targeting Generic F405RGTx / SparkFun MicroMod F405
 *
 * Audio output : 12-bit DAC via PA4 (Left) + PA5 (Right), TIM6 at 48 kHz
 * MIDI input   : Serial1 (PA10 RX) at 31250 baud
 * UI           : I2C 16×2 LCD + rotary encoder (see videodrome-ui.h)
 *
 * Required defines (set before including synth header):
 *   PRA32_U2_USE_EMULATED_EEPROM  — use STM32 emulated EEPROM for patch storage
 *
 * Board selection: Generic F405RGTx  (or SparkFun MicroMod STM32F405)
 * Clock: 168 MHz (default PLL)
 */

// ─── Compile-time feature flags ──────────────────────────────────────────────
#define PRA32_U2_USE_EMULATED_EEPROM   // Enable Flash-based patch storage
// #define PRA32_U2_USE_CONTROL_PANEL  // Uncomment to enable panel CC callbacks

// ─── Global variables expected by pra32-u2-synth.h ───────────────────────────
uint8_t g_midi_ch = 0;  // 0 = omni (accept all channels)

// ─── Includes ────────────────────────────────────────────────────────────────
#include <EEPROM.h>
#include "pra32-u2-synth.h"
#include "videodrome-arp.h"
#include "videodrome-ui.h"

// ─── Objects ─────────────────────────────────────────────────────────────────
static PRA32_U2_Synth g_synth;
static VideodromeArp  g_arp;
static VideodromeUI   g_ui;

// ─── Audio ───────────────────────────────────────────────────────────────────
// The TIM6 ISR calls g_synth.process() and writes to the dual-channel DAC.
// PA4 = DAC_OUT1 (Left), PA5 = DAC_OUT2 (Right).
// Both channels use 12-bit right-aligned dual-register (DHR12RD).

static HardwareTimer* g_audio_timer = nullptr;

void audio_isr() {
  int16_t r = 0;
  int16_t l = g_synth.process(r);

  // Signed 16-bit → unsigned 12-bit: shift right 4, add mid-scale offset 2048
  uint32_t dac_l = (uint32_t)((int32_t)(l >> 4) + 2048) & 0xFFF;
  uint32_t dac_r = (uint32_t)((int32_t)(r >> 4) + 2048) & 0xFFF;

  // Write both channels simultaneously via dual 12-bit right-aligned register.
  // Format: [27:16] = DAC_CH2, [11:0] = DAC_CH1
  DAC->DHR12RD = (dac_r << 16) | dac_l;
}

// ─── MIDI parser state ────────────────────────────────────────────────────────
static uint8_t s_midi_status      = 0;
static uint8_t s_midi_data[2]     = {0, 0};
static uint8_t s_midi_data_count  = 0;

// Forward declaration
static void process_midi_byte(uint8_t byte);

// ─── Optional: panel CC callback (called by synth when USE_CONTROL_PANEL) ────
#if defined(PRA32_U2_USE_CONTROL_PANEL)
void PRA32_U2_ControlPanel_on_control_change(uint8_t control_number) {
  // Forward panel parameter changes to the UI so it can refresh the display.
  g_ui.on_control_change(control_number);
}
#endif

// ─── setup() ─────────────────────────────────────────────────────────────────
void setup() {
  // ── Optional debug serial (USB CDC or USART2) ─────────────────────────────
  // Serial.begin(115200);  // USB-CDC; not needed for normal operation

  // ── MIDI input on Serial1 (PA10 = RX1) ───────────────────────────────────
  Serial1.begin(31250);

  // ── DAC audio output: PA4 (DAC_OUT1) + PA5 (DAC_OUT2) ───────────────────
  // analogWrite() with the STM32 core initialises the DAC peripheral for the
  // pin and sets it to no-trigger mode (output updates immediately on write).
  // After that we write the DHR register directly from the ISR for speed.
  analogWriteResolution(12);   // Switch to 12-bit DAC resolution globally
  analogWrite(PA4, 2048);      // Mid-scale (silence) on left channel
  analogWrite(PA5, 2048);      // Mid-scale (silence) on right channel

  // ── TIM6 → 48 kHz audio interrupt ────────────────────────────────────────
  // TIM6 is a basic timer, perfect for DAC triggering.
  g_audio_timer = new HardwareTimer(TIM6);
  g_audio_timer->setOverflow(SAMPLING_RATE, HERTZ_FORMAT);
  g_audio_timer->attachInterrupt(audio_isr);
  g_audio_timer->resume();

  // ── Synthesiser initialisation (loads programs from EEPROM if present) ────
  g_synth.initialize();

  // ── Arpeggiator ──────────────────────────────────────────────────────────
  g_arp.begin();

  // ── UI (LCD + encoder) ───────────────────────────────────────────────────
  g_ui.begin();
}

// ─── loop() ──────────────────────────────────────────────────────────────────
void loop() {
  const uint32_t now = millis();

  // ── MIDI input ────────────────────────────────────────────────────────────
  while (Serial1.available()) {
    process_midi_byte(static_cast<uint8_t>(Serial1.read()));
  }

  // ── Arpeggiator tick (internal clock) ────────────────────────────────────
  if (g_arp.m_mode != ARP_OFF) {
    VideodromeArp::StepResult step = g_arp.update(now);
    if (step.note_off) {
      g_synth.note_off(step.note);
    }
    if (step.note_on) {
      g_synth.note_on(step.note, 100);
    }
  }

  // ── UI update (encoder + display) ────────────────────────────────────────
  g_ui.update(now, g_synth, g_arp);
}

// ─── MIDI byte parser ─────────────────────────────────────────────────────────
/*
 * Single-byte real-time messages (0xF8–0xFF) are handled immediately.
 * All other messages use a running-status state machine.
 * The MIDI channel filter uses g_midi_ch: 0 = omni, 1–16 = specific channel.
 */
static void process_midi_byte(uint8_t byte) {
  // Real-time messages: handle without disturbing running status
  if (byte >= REAL_TIME_MESSAGE_MIN) {
    switch (byte) {
      case 0xF8:  // MIDI Clock
        if (g_arp.m_midi_sync) {
          g_arp.on_midi_clock();
          // Trigger arp step on clock tick
          VideodromeArp::StepResult step = g_arp.trigger_step_midi(millis());
          if (step.note_off) g_synth.note_off(step.note);
          if (step.note_on)  g_synth.note_on(step.note, 100);
        }
        break;
      case 0xFA:  // MIDI Start
        g_arp.on_midi_start();
        break;
      case 0xFC:  // MIDI Stop
        g_arp.on_midi_stop();
        break;
      default:
        break;
    }
    return;
  }

  // System common messages: reset data count, update status
  if (byte >= SYSTEM_MESSAGE_MIN) {
    s_midi_status     = byte;
    s_midi_data_count = 0;
    return;
  }

  // Status bytes (channel messages)
  if (byte >= STATUS_BYTE_MIN) {
    s_midi_status     = byte;
    s_midi_data_count = 0;
    return;
  }

  // Data byte
  if (s_midi_status == 0) return;  // No status received yet

  const uint8_t channel  = s_midi_status & 0x0F;
  const uint8_t msg_type = s_midi_status & 0xF0;

  // Channel filter (g_midi_ch == 0 means accept all)
  if (g_midi_ch != 0 && channel != static_cast<uint8_t>(g_midi_ch - 1)) {
    return;
  }

  s_midi_data[s_midi_data_count++] = byte;

  const bool use_arp = (g_arp.m_mode != ARP_OFF);

  switch (msg_type) {
    // ── Note On ──────────────────────────────────────────────────────────────
    case NOTE_ON:
      if (s_midi_data_count == 2) {
        s_midi_data_count = 0;
        const uint8_t note     = s_midi_data[0];
        const uint8_t velocity = s_midi_data[1];
        if (velocity == 0) {
          // Velocity-0 Note On = Note Off (MIDI spec running status trick)
          if (use_arp) { g_arp.note_off(note); }
          else          { g_synth.note_off(note); }
        } else {
          if (use_arp) { g_arp.note_on(note); }
          else          { g_synth.note_on(note, velocity); }
        }
      }
      break;

    // ── Note Off ─────────────────────────────────────────────────────────────
    case NOTE_OFF:
      if (s_midi_data_count == 2) {
        s_midi_data_count = 0;
        const uint8_t note = s_midi_data[0];
        if (use_arp) { g_arp.note_off(note); }
        else          { g_synth.note_off(note); }
      }
      break;

    // ── Control Change ────────────────────────────────────────────────────────
    case CONTROL_CHANGE:
      if (s_midi_data_count == 2) {
        s_midi_data_count = 0;
        g_synth.control_change(s_midi_data[0], s_midi_data[1]);
        // Intercept arp-related CCs (user-assignable range 102–119)
        // CC 116 = ARP mode, 117 = ARP BPM, 118 = ARP division,
        // 119 = ARP octave range  (arbitrary mapping, adjust as desired)
        switch (s_midi_data[0]) {
          case 116: g_arp.set_mode_cc    (s_midi_data[1]); break;
          case 117: g_arp.set_bpm_cc     (s_midi_data[1]); break;
          case 118: g_arp.set_division_cc(s_midi_data[1]); break;
          case 119: g_arp.set_range_cc   (s_midi_data[1]); break;
        }
      }
      break;

    // ── Program Change ────────────────────────────────────────────────────────
    case PROGRAM_CHANGE:
      if (s_midi_data_count == 1) {
        s_midi_data_count = 0;
        g_synth.program_change(s_midi_data[0]);
        g_ui.notify_program_change(s_midi_data[0]);
      }
      break;

    // ── Pitch Bend ────────────────────────────────────────────────────────────
    case PITCH_BEND:
      if (s_midi_data_count == 2) {
        s_midi_data_count = 0;
        // Combine two 7-bit bytes into 14-bit value; pass MSB as pseudo-CC
        // The synth does not expose a direct pitch_bend() call, so we use the
        // internal mapping via control_change with a reserved number if needed.
        // For now, pitch bend is a no-op at the sketch level; the synth handles
        // it internally if PITCH_BEND status byte reaches control_change().
      }
      break;

    default:
      break;
  }
}
