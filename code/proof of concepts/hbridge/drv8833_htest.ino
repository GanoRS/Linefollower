/*
  DRV8833 H-brug test - Arduino Nano
  -----------------------------------
  Test ENKEL de H-brug en de 2 motoren.

  Bedrading (volgens schema):
    AIN1 -> D5     AIN2 -> D6      (motor M1: M1+ op AO1, M1- op AO2)
    BIN1 -> D9     BIN2 -> D10     (motor M2: M2+ op BO2, M2- op BO1)
    VM + STBY -> +5V Nano, GND -> GND Nano

  Gebruik:
    - Zet de robot op zijn rug of zorg dat de wielen vrij kunnen draaien.
    - Upload, open de Serial Monitor (115200 baud) en kijk mee.
    - De test doorloopt 8 stappen en herhaalt daarna.
    - Bij het optrekken zie je de PWM-waarde: noteer vanaf welke waarde
      de motor begint te draaien (minimale snelheid voor je lijnvolger).

  Draait een motor de verkeerde kant op bij "vooruit"?
    Zet INVERT_M1 of INVERT_M2 op true (of wissel de 2 motordraden om).

  DRV8833 logica per motor:
    IN1 = PWM, IN2 = LOW  -> vooruit
    IN1 = LOW, IN2 = PWM  -> achteruit
    IN1 = LOW, IN2 = LOW  -> uitlopen (vrij)
    IN1 = HIGH, IN2 = HIGH -> remmen
*/

const uint8_t AIN1 = 5;
const uint8_t AIN2 = 6;
const uint8_t BIN1 = 9;
const uint8_t BIN2 = 10;

const bool INVERT_M1 = false;
const bool INVERT_M2 = false;

const uint8_t RAMP_STEP = 5;       // PWM-stap bij optrekken
const uint16_t RAMP_DELAY = 40;    // ms per stap
const uint16_t HOLD_TIME = 1000;   // ms op volle snelheid
const uint16_t PAUSE_TIME = 1000;  // ms stilstand tussen testen

// ---------- Motorfuncties ----------

// pinFwd krijgt PWM voor vooruit, pinRev voor achteruit
void driveRaw(uint8_t pinFwd, uint8_t pinRev, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(pinRev, LOW);
    analogWrite(pinFwd, speed);
  } else if (speed < 0) {
    digitalWrite(pinFwd, LOW);
    analogWrite(pinRev, -speed);
  } else {
    digitalWrite(pinFwd, LOW);
    digitalWrite(pinRev, LOW);
  }
}

// M1: M1+ op AO1 -> vooruit = PWM op AIN1
void setM1(int speed) {
  if (INVERT_M1) speed = -speed;
  driveRaw(AIN1, AIN2, speed);
}

// M2: M2+ op BO2 -> vooruit = PWM op BIN2
void setM2(int speed) {
  if (INVERT_M2) speed = -speed;
  driveRaw(BIN2, BIN1, speed);
}

void coastAll() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

void brakeAll() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
}

// ---------- Testhulpen ----------

// dirM1 / dirM2: +1 vooruit, -1 achteruit, 0 stil
void rampTest(int8_t dirM1, int8_t dirM2) {
  Serial.print(F("  PWM: "));
  for (int s = 0; s <= 255; s += RAMP_STEP) {
    setM1(dirM1 * s);
    setM2(dirM2 * s);
    if (s % 50 == 0) {
      Serial.print(s);
      Serial.print(' ');
    }
    delay(RAMP_DELAY);
  }
  setM1(dirM1 * 255);
  setM2(dirM2 * 255);
  Serial.print(F("255 (vol) "));
  delay(HOLD_TIME);

  for (int s = 255; s >= 0; s -= RAMP_STEP) {
    setM1(dirM1 * s);
    setM2(dirM2 * s);
    delay(RAMP_DELAY / 2);
  }
  coastAll();
  Serial.println(F("-> stop"));
  delay(PAUSE_TIME);
}

void header(uint8_t nr, const __FlashStringHelper *text) {
  Serial.print(F("Test "));
  Serial.print(nr);
  Serial.print(F("/8: "));
  Serial.println(text);
}

// ---------- Setup & loop ----------

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  coastAll();

  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  Serial.println(F("=== DRV8833 H-brug test ==="));
  Serial.println(F("Zorg dat de wielen vrij kunnen draaien. Start over 3 s..."));
  delay(3000);
}

void loop() {
  digitalWrite(LED_BUILTIN, HIGH);

  header(1, F("M1 vooruit"));
  rampTest(1, 0);

  header(2, F("M1 achteruit"));
  rampTest(-1, 0);

  header(3, F("M2 vooruit"));
  rampTest(0, 1);

  header(4, F("M2 achteruit"));
  rampTest(0, -1);

  header(5, F("Beide vooruit"));
  rampTest(1, 1);

  header(6, F("Beide achteruit"));
  rampTest(-1, -1);

  header(7, F("Draaien op de plaats (M1 vooruit, M2 achteruit)"));
  rampTest(1, -1);

  header(8, F("Remmen vs uitlopen"));
  Serial.println(F("  Vol vooruit -> REMMEN (moet snel stoppen)"));
  setM1(255);
  setM2(255);
  delay(HOLD_TIME);
  brakeAll();
  delay(PAUSE_TIME);
  coastAll();

  Serial.println(F("  Vol vooruit -> UITLOPEN (stopt trager)"));
  setM1(255);
  setM2(255);
  delay(HOLD_TIME);
  coastAll();
  delay(PAUSE_TIME * 2);

  digitalWrite(LED_BUILTIN, LOW);
  Serial.println(F("Alle testen klaar. Herhalen over 5 s..."));
  Serial.println();
  delay(5000);
}