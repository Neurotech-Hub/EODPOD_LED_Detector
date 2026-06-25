/*
 * Pulse Generator
 * Independent pulse outputs on pins 9 and 10 (same defaults, per-pin timing).
 * Serial commands:
 *   pulse_ms,delay_ms           set both pins (e.g. 20,50)
 *   pin,pulse_ms,delay_ms       set one pin (e.g. 9,20,20 or 10,20,50)
 * Defaults: 20 ms pulse, 50 ms delay on each pin.
 */

const unsigned long BAUD = 115200;
const unsigned long DEFAULT_PULSE_MS = 20;
const unsigned long DEFAULT_DELAY_MS = 50;

enum PulseState { PULSE_HIGH, PULSE_LOW_WAIT };

struct PulseChannel {
  uint8_t pin;
  unsigned long pulseWidthMs;
  unsigned long delayPeriodMs;
  PulseState state;
  unsigned long stateStartMs;
};

PulseChannel channels[] = {
  {9, DEFAULT_PULSE_MS, DEFAULT_DELAY_MS, PULSE_HIGH, 0},
  {10, DEFAULT_PULSE_MS, DEFAULT_DELAY_MS, PULSE_HIGH, 0},
};
const uint8_t NUM_CHANNELS = sizeof(channels) / sizeof(channels[0]);

char serialLine[32];
uint8_t serialLineLen = 0;

PulseChannel *findChannel(uint8_t pin) {
  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    if (channels[i].pin == pin) {
      return &channels[i];
    }
  }
  return nullptr;
}

void applyChannelTiming(PulseChannel &ch, unsigned long pulseMs, unsigned long delayMs) {
  ch.pulseWidthMs = pulseMs;
  ch.delayPeriodMs = delayMs;
  ch.state = PULSE_LOW_WAIT;
  digitalWrite(ch.pin, LOW);
  ch.stateStartMs = millis();

  Serial.print(F("OK pin "));
  Serial.print(ch.pin);
  Serial.print(F(" pulse="));
  Serial.print(ch.pulseWidthMs);
  Serial.print(F("ms delay="));
  Serial.print(ch.delayPeriodMs);
  Serial.println(F("ms"));
}

void printChannelStatus(const PulseChannel &ch) {
  Serial.print(F("  pin "));
  Serial.print(ch.pin);
  Serial.print(F(": "));
  Serial.print(ch.pulseWidthMs);
  Serial.print(F("ms pulse, "));
  Serial.print(ch.delayPeriodMs);
  Serial.println(F("ms delay"));
}

bool parseTimingCommand(const char *line) {
  const char *comma1 = strchr(line, ',');
  if (comma1 == nullptr) {
    return false;
  }

  const char *comma2 = strchr(comma1 + 1, ',');
  unsigned long pulseMs = 0;
  unsigned long delayMs = 0;

  if (comma2 == nullptr) {
    pulseMs = strtoul(line, nullptr, 10);
    delayMs = strtoul(comma1 + 1, nullptr, 10);

    if (pulseMs < 1 || delayMs < 1) {
      return false;
    }

    for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
      applyChannelTiming(channels[i], pulseMs, delayMs);
    }
    return true;
  }

  unsigned long pin = strtoul(line, nullptr, 10);
  pulseMs = strtoul(comma1 + 1, nullptr, 10);
  delayMs = strtoul(comma2 + 1, nullptr, 10);

  if (pulseMs < 1 || delayMs < 1) {
    return false;
  }

  PulseChannel *ch = findChannel((uint8_t)pin);
  if (ch == nullptr) {
    return false;
  }

  applyChannelTiming(*ch, pulseMs, delayMs);
  return true;
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      serialLine[serialLineLen] = '\0';

      if (serialLineLen > 0 && !parseTimingCommand(serialLine)) {
        Serial.println(F("ERR use: pulse_ms,delay_ms  or  pin,pulse_ms,delay_ms"));
        Serial.println(F("     e.g. 20,50  or  9,20,20  or  10,20,50"));
      }

      serialLineLen = 0;
      continue;
    }

    if (serialLineLen < sizeof(serialLine) - 1) {
      serialLine[serialLineLen++] = c;
    }
  }
}

void updateChannel(PulseChannel &ch) {
  unsigned long now = millis();
  unsigned long elapsed = now - ch.stateStartMs;

  if (ch.state == PULSE_LOW_WAIT) {
    if (elapsed >= ch.delayPeriodMs) {
      digitalWrite(ch.pin, HIGH);
      ch.state = PULSE_HIGH;
      ch.stateStartMs = now;
    }
    return;
  }

  if (elapsed >= ch.pulseWidthMs) {
    digitalWrite(ch.pin, LOW);
    ch.state = PULSE_LOW_WAIT;
    ch.stateStartMs = now;
  }
}

void setup() {
  unsigned long now = millis();

  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    pinMode(channels[i].pin, OUTPUT);
    digitalWrite(channels[i].pin, HIGH);
    channels[i].state = PULSE_HIGH;
    channels[i].stateStartMs = now;
  }

  Serial.begin(BAUD);
  while (!Serial && millis() < 3000) {
    // Wait briefly for USB serial on boards that need it
  }

  Serial.println(F("Pulse generator ready"));
  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    printChannelStatus(channels[i]);
  }
  Serial.println(F("Send: pulse_ms,delay_ms  or  pin,pulse_ms,delay_ms"));
  Serial.println(F("     e.g. 20,50  or  9,20,20"));
}

void loop() {
  handleSerialInput();

  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    updateChannel(channels[i]);
  }
}
