/*
  EOD Pulse Simulator

  Generates EOD-like pulse bursts:
  - HIGH signal is fixed at 1 ms for every pulse
  - LOW time inside bursts is randomized from 200 us to 1500 us
  - Rest periods between bursts are intentionally uneven for a more biological feel

  Serial commands at 115200 baud:
  0 = continuous uniform random spacing
  1 = burst clusters with uneven rests
  2 = accelerating burst with uneven rests
  3 = irregular natural-like pattern with uneven rests
  4 = biological burst timing with uneven rests
*/

const int pulsePin = 9;

const unsigned long highTimeUs = 1000;
const unsigned long minLowUs = 200;
const unsigned long maxLowUs = 1500;

int mode = 1;

bool pulseHigh = false;
unsigned long lastChangeUs = 0;
unsigned long nextIntervalUs = highTimeUs;

int pulsesLeftInBurst = 0;
int burstSize = 0;

void setup() {
  pinMode(pulsePin, OUTPUT);
  digitalWrite(pulsePin, LOW);

  Serial.begin(115200);
  randomSeed(analogRead(A0));

  Serial.println("EOD pulse simulator ready.");
  Serial.println("Modes:");
  Serial.println("0 = uniform random");
  Serial.println("1 = burst clusters with uneven rests");
  Serial.println("2 = accelerating burst with uneven rests");
  Serial.println("3 = irregular natural-like with uneven rests");
  Serial.println("4 = biological burst timing with uneven rests");
}

void loop() {
  handleSerial();

  unsigned long now = micros();

  if (now - lastChangeUs >= nextIntervalUs) {
    lastChangeUs = now;

    if (pulseHigh) {
      digitalWrite(pulsePin, LOW);
      pulseHigh = false;
      nextIntervalUs = getLowTimeUs();
    } else {
      digitalWrite(pulsePin, HIGH);
      pulseHigh = true;
      nextIntervalUs = highTimeUs;
    }
  }
}

void handleSerial() {
  if (!Serial.available()) {
    return;
  }

  char command = Serial.read();

  if (command >= '0' && command <= '4') {
    mode = command - '0';
    pulsesLeftInBurst = 0;
    burstSize = 0;

    Serial.print("Mode changed to ");
    Serial.println(mode);
  }
}

unsigned long getLowTimeUs() {
  switch (mode) {
    case 0:
      return uniformRandomLow();

    case 1:
      return burstClusterLow();

    case 2:
      return acceleratingBurstLow();

    case 3:
      return irregularNaturalLow();

    case 4:
      return biologicalLowTime();

    default:
      return burstClusterLow();
  }
}

unsigned long uniformRandomLow() {
  return random(minLowUs, maxLowUs + 1);
}

unsigned long burstClusterLow() {
  if (pulsesLeftInBurst <= 0) {
    startNewBurst(random(5, 25));
  }

  pulsesLeftInBurst--;

  if (pulsesLeftInBurst <= 0) {
    return unevenRestLow();
  }

  return random(minLowUs, maxLowUs + 1);
}

unsigned long acceleratingBurstLow() {
  if (pulsesLeftInBurst <= 0) {
    startNewBurst(random(8, 28));
  }

  int pulseIndex = burstSize - pulsesLeftInBurst;
  pulsesLeftInBurst--;

  unsigned long lowTime = map(pulseIndex, 0, burstSize - 1, maxLowUs, minLowUs);

  if (pulsesLeftInBurst <= 0) {
    return unevenRestLow();
  }

  return lowTime;
}

unsigned long irregularNaturalLow() {
  if (pulsesLeftInBurst <= 0) {
    startNewBurst(random(4, 30));
  }

  pulsesLeftInBurst--;

  if (pulsesLeftInBurst <= 0) {
    return unevenRestLow();
  }

  int chance = random(100);

  if (chance < 65) {
    return random(300, 900);
  }

  if (chance < 90) {
    return random(900, maxLowUs + 1);
  }

  return random(minLowUs, 350);
}

unsigned long biologicalLowTime() {
  if (pulsesLeftInBurst <= 0) {
    startNewBurst(random(5, 25));
  }

  pulsesLeftInBurst--;

  if (pulsesLeftInBurst <= 0) {
    return unevenRestLow();
  }

  int chance = random(100);

  if (chance < 70) {
    return random(300, 900);           // common spacing inside a burst
  }

  if (chance < 90) {
    return random(900, maxLowUs + 1);  // slower within-burst spacing
  }

  return random(minLowUs, 350);        // quick doublet-like spacing
}

void startNewBurst(int pulseCount) {
  burstSize = pulseCount;
  pulsesLeftInBurst = pulseCount;
}

unsigned long unevenRestLow() {
  int chance = random(100);

  if (chance < 70) {
    return random(5000, 20000);       // common short rest: 5 ms to 20 ms
  }

  if (chance < 95) {
    return random(20000, 80000);      // occasional longer rest: 20 ms to 80 ms
  }

  return random(80000, 200000);       // rare long pause: 80 ms to 200 ms
}
