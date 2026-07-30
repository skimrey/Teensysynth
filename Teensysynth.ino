// Teensy 2.0++ Software Oscillator with USB MIDI
// Generates sine, square, triangle, and sawtooth waveforms
// Uses PWM output (no DAC needed)
// Native USB MIDI input on channel 1
// CONTINUOUS MODE - oscillator always on, MIDI changes pitch only
// No external ICs or libraries required

// Configuration
// Choose your PWM pin - uncomment ONE of these:
// Pin 14 (B6) - Timer1B - 62.5 kHz PWM
// Pin 15 (B7) - Timer1C - 62.5 kHz PWM
// Pin 25 (B5) - Timer1A - 62.5 kHz PWM

const int PWM_PIN = 25;            // Change this to 14, 15, or 25
const int SAMPLE_RATE = 31250;     // Effective sample rate
const int TABLE_SIZE = 256;        // Wavetable size
const int MIDI_CHANNEL = 1;        // Listen on MIDI channel 1
const float PITCH_BEND_RANGE = 2;  // Semitones (+/-)

// MIDI CC mapping for waveform levels
const uint8_t CC_LEVEL_SINE = 20;
const uint8_t CC_LEVEL_SQUARE = 21;
const uint8_t CC_LEVEL_TRIANGLE = 22;
const uint8_t CC_LEVEL_SAW = 23;

// Waveform types
enum Waveform {
  SINE,
  SQUARE,
  TRIANGLE,
  SAWTOOTH,
  WAVEFORM_COUNT
};

// Oscillator state
volatile uint32_t phase = 0;           // Phase accumulator
volatile uint32_t phaseIncrement = 0;  // Phase increment per sample
volatile Waveform currentWaveform = SINE;

// Waveform mix levels (0-255)
volatile uint8_t waveformLevels[WAVEFORM_COUNT] = {255, 0, 0, 0};

// Auto-cycle mode
bool autoCycle = false;  // Start with auto-cycling disabled (MIDI mode default)
unsigned long lastCycleTime = 0;
int cycleIndex = 0;
float cycleFrequencies[] = {220.0, 440.0, 880.0, 1760.0};  // A3, A4, A5, A6
int numFrequencies = 4;

// MIDI state
bool noteActive = false;
int currentNote = 0;
float baseFrequency = 440.0;
int pitchBendValue = 8192;  // 14-bit center

// Wavetables (8-bit for PWM)
uint8_t sineTable[TABLE_SIZE];
uint8_t squareTable[TABLE_SIZE];
uint8_t triangleTable[TABLE_SIZE];
uint8_t sawtoothTable[TABLE_SIZE];

void generateWavetables();
void setFrequency(float frequency);
float midiNoteToFrequency(int note);
void handleNoteOn(byte note, byte velocity);
void handleNoteOff(byte note);
void handlePitchBend(byte lsb, byte msb);
void handleControlChange(byte controller, byte value);
void updateOscillatorFrequency();
void printWaveformLevels();
void setSoloWaveform(Waveform waveform);

void setup() {
  Serial.begin(115200);  // Debug output

  // Initialize PWM on Timer1
  // Fast PWM mode, 8-bit, no prescaling
  pinMode(PWM_PIN, OUTPUT);

  // Configure Timer1 for fast PWM
  if (PWM_PIN == 25) {
    // Pin 25 = OC1A (Timer1 channel A)
    TCCR1A = _BV(COM1A1) | _BV(WGM10);  // Non-inverted PWM on OC1A, 8-bit
    TCCR1B = _BV(WGM12) | _BV(CS10);    // Fast PWM, no prescaling
    OCR1A = 128;                        // Start at mid-point
  } else if (PWM_PIN == 14) {
    // Pin 14 = OC1B (Timer1 channel B)
    TCCR1A = _BV(COM1B1) | _BV(WGM10);  // Non-inverted PWM on OC1B, 8-bit
    TCCR1B = _BV(WGM12) | _BV(CS10);    // Fast PWM, no prescaling
    OCR1B = 128;                        // Start at mid-point
  } else if (PWM_PIN == 15) {
    // Pin 15 = OC1C (Timer1 channel C)
    TCCR1A = _BV(COM1C1) | _BV(WGM10);  // Non-inverted PWM on OC1C, 8-bit
    TCCR1B = _BV(WGM12) | _BV(CS10);    // Fast PWM, no prescaling
    OCR1C = 128;                        // Start at mid-point
  }

  // Configure Timer3 for sample generation
  // CTC mode with prescaler for ~31.25 kHz sample rate
  TCCR3A = 0;                         // Normal port operation
  TCCR3B = _BV(WGM32) | _BV(CS31);    // CTC mode, prescaler = 8
  OCR3A = 63;                         // Compare value for ~31.25 kHz (16MHz/8/64)
  TIMSK3 = _BV(OCIE3A);               // Enable compare interrupt

  // Generate wavetables
  generateWavetables();

  // Set initial frequency (440 Hz - A4 note)
  updateOscillatorFrequency();

  Serial.println("Teensy 2.0++ Oscillator Ready - CONTINUOUS MODE");
  Serial.print("PWM Output on Pin ");
  Serial.println(PWM_PIN);
  Serial.println("USB MIDI Input on Channel 1");
  Serial.println("** Set Tools > USB Type > Serial + MIDI **");
  Serial.println("** Oscillator always running - MIDI changes pitch only **");
  Serial.println("MIDI CC Levels: CC20=Sine, CC21=Square, CC22=Triangle, CC23=Saw");
  Serial.println("Commands:");
  Serial.println("  f<freq>      - Set base frequency (e.g., f440)");
  Serial.println("  w<type>      - Solo waveform: 0=sine, 1=square, 2=triangle, 3=sawtooth");
  Serial.println("  l<wave> <v>  - Set waveform level (0-255), ex: l0 180");
  Serial.println("  p<range>     - Print bend range note (fixed at +/-2 semitones now)");
  Serial.println("  m            - Print current waveform levels");
  Serial.println("  a            - Toggle auto-cycle mode");
  Serial.println("  t            - Test note (sets to 440Hz)");
  Serial.println("Filter: 4.7uF cap in series (Pin -> cap -> output)");
  Serial.println("");
}

void loop() {
  // Process USB MIDI messages
  if (usbMIDI.read()) {
    byte type = usbMIDI.getType();
    byte channel = usbMIDI.getChannel();

    // Only process selected channel
    if (channel == MIDI_CHANNEL) {
      switch (type) {
        case usbMIDI.NoteOn: {
          byte note = usbMIDI.getData1();
          byte velocity = usbMIDI.getData2();
          if (velocity > 0) {
            handleNoteOn(note, velocity);
          } else {
            handleNoteOff(note);
          }
        } break;

        case usbMIDI.NoteOff: {
          byte note = usbMIDI.getData1();
          handleNoteOff(note);
        } break;

        case usbMIDI.PitchBend:
          handlePitchBend(usbMIDI.getData1(), usbMIDI.getData2());
          break;

        case usbMIDI.ControlChange:
          handleControlChange(usbMIDI.getData1(), usbMIDI.getData2());
          break;
      }
    }
  }

  // Auto-cycle mode (for testing without MIDI)
  if (autoCycle && (millis() - lastCycleTime > 2000)) {
    lastCycleTime = millis();
    baseFrequency = cycleFrequencies[cycleIndex];
    updateOscillatorFrequency();
    Serial.print("Auto-cycle: ");
    Serial.print(baseFrequency);
    Serial.println(" Hz");
    cycleIndex = (cycleIndex + 1) % numFrequencies;
  }

  // Check for serial commands
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'f') {
      // Set base frequency
      autoCycle = false;  // Disable auto-cycle when manually setting
      float freq = Serial.parseFloat();
      if (freq > 0 && freq < SAMPLE_RATE / 2) {
        baseFrequency = freq;
        updateOscillatorFrequency();
        Serial.print("Base frequency set to: ");
        Serial.print(baseFrequency);
        Serial.print(" Hz, bend-adjusted: ");
        Serial.print((baseFrequency * pow(2.0, ((pitchBendValue - 8192) / 8192.0) * (PITCH_BEND_RANGE / 12.0))));
        Serial.println(" Hz");
      }
    } else if (cmd == 'w') {
      // Solo one waveform quickly
      int waveType = Serial.parseInt();
      if (waveType >= 0 && waveType <= 3) {
        currentWaveform = (Waveform)waveType;
        setSoloWaveform(currentWaveform);
        Serial.print("Solo waveform set to: ");
        switch (currentWaveform) {
          case SINE:
            Serial.println("Sine");
            break;
          case SQUARE:
            Serial.println("Square");
            break;
          case TRIANGLE:
            Serial.println("Triangle");
            break;
          case SAWTOOTH:
            Serial.println("Sawtooth");
            break;
          default:
            break;
        }
      }
    } else if (cmd == 'l') {
      // Set an individual waveform level: l<wave> <value>
      int waveType = Serial.parseInt();
      int level = Serial.parseInt();
      if (waveType >= 0 && waveType <= 3 && level >= 0 && level <= 255) {
        waveformLevels[waveType] = (uint8_t)level;
        Serial.print("Level updated for waveform ");
        Serial.print(waveType);
        Serial.print(": ");
        Serial.println(level);
        printWaveformLevels();
      } else {
        Serial.println("Invalid level command. Use: l<wave> <0-255>  e.g. l2 200");
      }
    } else if (cmd == 'm') {
      printWaveformLevels();
    } else if (cmd == 'p') {
      Serial.print("Pitch bend range is fixed at +/-");
      Serial.print(PITCH_BEND_RANGE);
      Serial.println(" semitones");
    } else if (cmd == 'a') {
      // Toggle auto-cycle
      autoCycle = !autoCycle;
      Serial.print("Auto-cycle: ");
      Serial.println(autoCycle ? "ON" : "OFF");
      if (autoCycle) {
        cycleIndex = 0;
        lastCycleTime = millis();
      }
    } else if (cmd == 't') {
      // Test note - just sets frequency
      Serial.println("Test: Setting to 440Hz (continuous)");
      baseFrequency = 440.0;
      updateOscillatorFrequency();
    }
  }
}

// Generate all wavetables
void generateWavetables() {
  for (int i = 0; i < TABLE_SIZE; i++) {
    float t = (float)i / TABLE_SIZE;

    // Sine wave
    sineTable[i] = (uint8_t)(128 + 127 * sin(2 * PI * t));

    // Square wave
    squareTable[i] = (t < 0.5) ? 255 : 0;

    // Triangle wave
    if (t < 0.25) {
      triangleTable[i] = (uint8_t)(128 + 127 * (4 * t));
    } else if (t < 0.75) {
      triangleTable[i] = (uint8_t)(128 + 127 * (2 - 4 * t));
    } else {
      triangleTable[i] = (uint8_t)(128 + 127 * (4 * t - 4));
    }

    // Sawtooth wave
    sawtoothTable[i] = (uint8_t)(255 * t);
  }
}

// Set oscillator frequency
void setFrequency(float frequency) {
  // phaseIncrement = (frequency * 2^32) / SAMPLE_RATE
  phaseIncrement = (uint32_t)((frequency * 4294967296.0) / SAMPLE_RATE);
}

void updateOscillatorFrequency() {
  // Convert 14-bit pitch bend to +/- semitone offset.
  float bendSemitones = ((pitchBendValue - 8192) / 8192.0) * PITCH_BEND_RANGE;
  float bentFrequency = baseFrequency * pow(2.0, bendSemitones / 12.0);
  setFrequency(bentFrequency);
}

// Convert MIDI note number to frequency
float midiNoteToFrequency(int note) {
  // A4 (MIDI note 69) = 440 Hz
  return 440.0 * pow(2.0, (note - 69) / 12.0);
}

// MIDI Note On handler
void handleNoteOn(byte note, byte velocity) {
  currentNote = note;
  baseFrequency = midiNoteToFrequency(note);
  updateOscillatorFrequency();
  noteActive = true;

  Serial.print("Note ON: ");
  Serial.print(note);
  Serial.print(" (base ");
  Serial.print(baseFrequency);
  Serial.print(" Hz, bent ");
  Serial.print(baseFrequency * pow(2.0, (((pitchBendValue - 8192) / 8192.0) * PITCH_BEND_RANGE) / 12.0));
  Serial.print(" Hz) vel=");
  Serial.println(velocity);
}

// MIDI Note Off handler
void handleNoteOff(byte note) {
  if (note == currentNote) {
    noteActive = false;
    Serial.print("Note OFF: ");
    Serial.println(note);
    // Oscillator keeps running at last frequency
  }
}

void handlePitchBend(byte lsb, byte msb) {
  // MIDI pitch bend is 14-bit: 0..16383, center = 8192.
  pitchBendValue = ((int)msb << 7) | lsb;
  updateOscillatorFrequency();

  Serial.print("Pitch Bend: ");
  Serial.print(pitchBendValue);
  Serial.print(" (" );
  Serial.print(((pitchBendValue - 8192) / 8192.0) * PITCH_BEND_RANGE);
  Serial.println(" semitones)");
}

void handleControlChange(byte controller, byte value) {
  // Expand MIDI 7-bit value (0..127) to 8-bit level (0..255).
  uint8_t level = (value << 1) | (value >> 6);

  switch (controller) {
    case CC_LEVEL_SINE:
      waveformLevels[SINE] = level;
      break;
    case CC_LEVEL_SQUARE:
      waveformLevels[SQUARE] = level;
      break;
    case CC_LEVEL_TRIANGLE:
      waveformLevels[TRIANGLE] = level;
      break;
    case CC_LEVEL_SAW:
      waveformLevels[SAWTOOTH] = level;
      break;
    default:
      return;
  }

  Serial.print("CC ");
  Serial.print(controller);
  Serial.print(" -> level ");
  Serial.println(level);
}

void printWaveformLevels() {
  Serial.print("Levels SINE/SQUARE/TRIANGLE/SAW = ");
  Serial.print(waveformLevels[SINE]);
  Serial.print("/");
  Serial.print(waveformLevels[SQUARE]);
  Serial.print("/");
  Serial.print(waveformLevels[TRIANGLE]);
  Serial.print("/");
  Serial.println(waveformLevels[SAWTOOTH]);
}

void setSoloWaveform(Waveform waveform) {
  for (int i = 0; i < WAVEFORM_COUNT; i++) {
    waveformLevels[i] = 0;
  }
  waveformLevels[waveform] = 255;
  printWaveformLevels();
}

// Timer3 Compare A interrupt - called at sample rate
ISR(TIMER3_COMPA_vect) {
  // Increment phase
  phase += phaseIncrement;

  // Get table index from upper 8 bits of phase
  uint8_t index = phase >> 24;

  // Build weighted waveform mix around 0 to avoid DC offset in math
  int16_t sSine = (int16_t)sineTable[index] - 128;
  int16_t sSquare = (int16_t)squareTable[index] - 128;
  int16_t sTriangle = (int16_t)triangleTable[index] - 128;
  int16_t sSaw = (int16_t)sawtoothTable[index] - 128;

  uint16_t totalLevel = (uint16_t)waveformLevels[SINE] +
                        (uint16_t)waveformLevels[SQUARE] +
                        (uint16_t)waveformLevels[TRIANGLE] +
                        (uint16_t)waveformLevels[SAWTOOTH];

  uint8_t sample = 128;

  if (totalLevel > 0) {
    int32_t weighted =
      (int32_t)sSine * waveformLevels[SINE] +
      (int32_t)sSquare * waveformLevels[SQUARE] +
      (int32_t)sTriangle * waveformLevels[TRIANGLE] +
      (int32_t)sSaw * waveformLevels[SAWTOOTH];

    int16_t mixed = (int16_t)(weighted / (int32_t)totalLevel);
    int16_t shifted = 128 + mixed;

    if (shifted < 0) {
      shifted = 0;
    } else if (shifted > 255) {
      shifted = 255;
    }

    sample = (uint8_t)shifted;
  }

  // Output to PWM (depends on which pin is selected)
  if (PWM_PIN == 25) {
    OCR1A = sample;  // Timer1 channel A
  } else if (PWM_PIN == 14) {
    OCR1B = sample;  // Timer1 channel B
  } else if (PWM_PIN == 15) {
    OCR1C = sample;  // Timer1 channel C
  }
}
