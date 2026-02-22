#pragma once

/*
 * VIDEODROME v1 - Arpeggiator
 * Fully featured ARP with MIDI sync support
 */

#define ARP_MAX_NOTES   16
#define ARP_MAX_OCTAVES  4

enum ArpMode {
  ARP_OFF    = 0,
  ARP_UP     = 1,
  ARP_DOWN   = 2,
  ARP_UPDOWN = 3,
  ARP_RANDOM = 4,
  ARP_ORDER  = 5,   // Play in order pressed
  ARP_NUM_MODES
};

class VideodromeArp {
public:
  // Held notes
  uint8_t  m_notes[ARP_MAX_NOTES];
  uint8_t  m_note_count;

  // ARP state
  ArpMode  m_mode;
  uint8_t  m_octave_range;  // 1-4 octaves
  uint8_t  m_gate_len;      // 0-127, percentage of step time
  bool     m_latch;         // latch mode: hold notes after release
  uint8_t  m_bpm;           // 40-200
  uint8_t  m_division;      // 0=1/4, 1=1/8, 2=1/16, 3=1/32

  // Playback state
  int8_t   m_step_index;
  int8_t   m_direction;     // +1 or -1 for UPDOWN
  uint8_t  m_current_octave;
  bool     m_ascending;     // for UPDOWN mode
  uint8_t  m_last_note;     // currently playing note
  bool     m_note_active;

  // Timing
  uint32_t m_last_step_time_ms;
  uint32_t m_step_interval_ms;
  uint32_t m_gate_off_time_ms;
  bool     m_midi_sync;     // use MIDI clock
  uint8_t  m_midi_clock_count;
  uint8_t  m_midi_clocks_per_step; // 6=1/32, 12=1/16, 24=1/8, 48=1/4

  // Random seed (simple LCG)
  uint16_t m_rand_state;

  VideodromeArp()
  : m_note_count(0)
  , m_mode(ARP_OFF)
  , m_octave_range(1)
  , m_gate_len(64)
  , m_latch(false)
  , m_bpm(120)
  , m_division(1)  // 1/8 notes default
  , m_step_index(0)
  , m_direction(1)
  , m_current_octave(0)
  , m_ascending(true)
  , m_last_note(255)
  , m_note_active(false)
  , m_last_step_time_ms(0)
  , m_step_interval_ms(125)
  , m_gate_off_time_ms(0)
  , m_midi_sync(false)
  , m_midi_clock_count(0)
  , m_midi_clocks_per_step(12)
  , m_rand_state(12345)
  {}

  void begin() {
    update_timing();
  }

  void update_timing() {
    // division: 0=1/4, 1=1/8, 2=1/16, 3=1/32
    const uint8_t clocks_table[4] = {48, 24, 12, 6};
    m_midi_clocks_per_step = clocks_table[m_division & 3];

    // ms per step at given BPM
    // 1 quarter = 60000/bpm ms
    // 1/8 = 30000/bpm, 1/16 = 15000/bpm, 1/32 = 7500/bpm
    const uint16_t div_mul[4] = {1000, 500, 250, 125};
    uint32_t quarter_ms = 60000UL / max((uint8_t)40, m_bpm);
    m_step_interval_ms  = (quarter_ms * div_mul[m_division & 3]) / 1000;
  }

  // Set BPM from CC value (0-127 → 40-200 BPM)
  void set_bpm_cc(uint8_t cc) {
    m_bpm = 40 + (uint16_t)cc * 160 / 127;
    update_timing();
  }

  // Set octave range from CC (0-127 → 1-4)
  void set_range_cc(uint8_t cc) {
    m_octave_range = 1 + (cc * (ARP_MAX_OCTAVES - 1)) / 127;
  }

  // Set gate length from CC
  void set_gate_cc(uint8_t cc) {
    m_gate_len = cc;
  }

  // Set division from CC (0-31=1/4, 32-63=1/8, 64-95=1/16, 96-127=1/32)
  void set_division_cc(uint8_t cc) {
    m_division = cc / 32;
    update_timing();
  }

  // Set mode from CC
  void set_mode_cc(uint8_t cc) {
    m_mode = (ArpMode)((cc * ARP_NUM_MODES) / 128);
    m_step_index = 0;
    m_current_octave = 0;
    m_ascending = true;
  }

  // Set latch from CC
  void set_latch_cc(uint8_t cc) {
    bool new_latch = (cc >= 64);
    if (!new_latch && m_latch) {
      // Turning off latch: clear held notes
      m_note_count = 0;
    }
    m_latch = new_latch;
  }

  void note_on(uint8_t note) {
    if (m_mode == ARP_OFF) return;

    if (m_latch) {
      // In latch mode: toggle note
      for (uint8_t i = 0; i < m_note_count; i++) {
        if (m_notes[i] == note) {
          // Remove note
          for (uint8_t j = i; j < m_note_count - 1; j++) {
            m_notes[j] = m_notes[j + 1];
          }
          m_note_count--;
          return;
        }
      }
    }

    if (m_note_count < ARP_MAX_NOTES) {
      m_notes[m_note_count++] = note;
      sort_notes();
    }
  }

  void note_off(uint8_t note) {
    if (m_mode == ARP_OFF) return;
    if (m_latch) return;  // In latch mode, notes are held until toggled

    for (uint8_t i = 0; i < m_note_count; i++) {
      if (m_notes[i] == note) {
        for (uint8_t j = i; j < m_note_count - 1; j++) {
          m_notes[j] = m_notes[j + 1];
        }
        m_note_count--;
        return;
      }
    }
  }

  void all_notes_off() {
    if (!m_latch) {
      m_note_count = 0;
    }
  }

  // Call on MIDI clock (24 per quarter note)
  void on_midi_clock() {
    if (!m_midi_sync) return;
    m_midi_clock_count++;
    if (m_midi_clock_count >= m_midi_clocks_per_step) {
      m_midi_clock_count = 0;
      trigger_step();
    }
  }

  void on_midi_start() {
    m_midi_clock_count = 0;
    m_step_index = 0;
    m_current_octave = 0;
    m_ascending = true;
  }

  void on_midi_stop() {
    // Optional: send note off
  }

  // Returns true if we need to process a step; call process() after
  // Update should be called from the main loop
  // Returns: note to play (0xFF = no change, 0xFE = note off)
  struct StepResult {
    bool     note_on;
    bool     note_off;
    uint8_t  note;
  };

  StepResult update(uint32_t now_ms) {
    StepResult result = {false, false, 0};

    if (m_mode == ARP_OFF || m_note_count == 0) {
      if (m_note_active) {
        result.note_off = true;
        result.note = m_last_note;
        m_note_active = false;
      }
      return result;
    }

    // Handle gate off
    if (m_note_active && (now_ms >= m_gate_off_time_ms)) {
      result.note_off = true;
      result.note = m_last_note;
      m_note_active = false;
    }

    // Handle next step (for internal clock only)
    if (!m_midi_sync && (now_ms - m_last_step_time_ms >= m_step_interval_ms)) {
      m_last_step_time_ms = now_ms;
      StepResult step = trigger_step_internal(now_ms);
      if (step.note_on) result = step;
    }

    return result;
  }

  // Call this on MIDI clock tick to advance arp
  StepResult trigger_step_midi(uint32_t now_ms) {
    return trigger_step_internal(now_ms);
  }

private:
  StepResult trigger_step_internal(uint32_t now_ms) {
    StepResult result = {false, false, 0};

    if (m_note_count == 0) return result;

    uint8_t base_note = get_next_note();
    uint8_t note = base_note + (m_current_octave * 12);

    // Clamp to valid MIDI range
    while (note > 127) note -= 12;

    result.note_on = true;
    result.note = note;
    m_last_note = note;
    m_note_active = true;

    // Calculate gate off time
    uint32_t gate_ms = (m_step_interval_ms * (uint32_t)m_gate_len) / 127;
    if (gate_ms < 10) gate_ms = 10;
    m_gate_off_time_ms = now_ms + gate_ms;

    // Advance octave
    advance_octave();

    return result;
  }

  void trigger_step() {
    // For MIDI-synced version (called from on_midi_clock)
    // Note: timing is handled externally
  }

  uint8_t get_next_note() {
    uint8_t n;

    switch (m_mode) {
      case ARP_UP:
        m_step_index = m_step_index % m_note_count;
        n = m_notes[m_step_index];
        m_step_index++;
        if (m_step_index >= m_note_count) {
          m_step_index = 0;
        }
        break;

      case ARP_DOWN:
        if (m_step_index < 0 || m_step_index >= m_note_count) {
          m_step_index = m_note_count - 1;
        }
        n = m_notes[m_step_index];
        m_step_index--;
        if (m_step_index < 0) {
          m_step_index = m_note_count - 1;
        }
        break;

      case ARP_UPDOWN:
        if (m_note_count == 1) {
          n = m_notes[0];
        } else {
          m_step_index = constrain(m_step_index, 0, m_note_count - 1);
          n = m_notes[m_step_index];
          if (m_ascending) {
            m_step_index++;
            if (m_step_index >= m_note_count) {
              m_step_index = m_note_count - 2;
              if (m_step_index < 0) m_step_index = 0;
              m_ascending = false;
            }
          } else {
            m_step_index--;
            if (m_step_index < 0) {
              m_step_index = 1;
              if (m_step_index >= m_note_count) m_step_index = 0;
              m_ascending = true;
            }
          }
        }
        break;

      case ARP_RANDOM:
        n = m_notes[rand_next() % m_note_count];
        break;

      case ARP_ORDER:
      default:
        m_step_index = m_step_index % m_note_count;
        n = m_notes[m_step_index];
        m_step_index++;
        if (m_step_index >= m_note_count) {
          m_step_index = 0;
        }
        break;
    }

    return n;
  }

  void advance_octave() {
    m_current_octave++;
    if (m_current_octave >= m_octave_range) {
      m_current_octave = 0;
    }
  }

  void sort_notes() {
    // Simple insertion sort to keep notes in order (for UP/DOWN modes)
    for (uint8_t i = 1; i < m_note_count; i++) {
      uint8_t key = m_notes[i];
      int8_t j = i - 1;
      // Keep in insertion order for ARP_ORDER; sorted for UP/DOWN
      while (j >= 0 && m_notes[j] > key) {
        m_notes[j + 1] = m_notes[j];
        j--;
      }
      m_notes[j + 1] = key;
    }
  }

  uint8_t rand_next() {
    m_rand_state = (uint16_t)(m_rand_state * 6364 + 1);
    return (uint8_t)(m_rand_state >> 8);
  }
};
