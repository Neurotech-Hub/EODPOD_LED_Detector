/*
 * 1ms Pulse Generator
 * Generates a 1ms HIGH pulse on pin 9, repeated every 10ms.
 * Adjust the repetition period or pin as needed.
 */

const int PULSE_PIN = 9;       // Output pin for the pulse
const int PULSE_WIDTH_US = 2000; // 1 ms = 1000 microseconds

void setup() {
  pinMode(PULSE_PIN, OUTPUT);
  digitalWrite(PULSE_PIN, LOW); // Ensure pin starts LOW
}

void loop() {
  // Generate 1ms HIGH pulse
  digitalWrite(PULSE_PIN, HIGH);
  delay(50);
  digitalWrite(PULSE_PIN, LOW);

  // Wait before next pulse (10ms period = 100Hz repetition rate)
  delay(50); // 9ms LOW + 1ms HIGH = 10ms total period
}