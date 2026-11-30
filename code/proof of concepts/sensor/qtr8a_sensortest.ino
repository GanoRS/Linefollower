/*
  QTR-8A sensortest - Arduino Nano
  ---------------------------------
  Bedrading (volgens schema):
    Sensor 1 -> A7    Sensor 5 -> A3
    Sensor 2 -> A6    Sensor 6 -> A2
    Sensor 3 -> A5    Sensor 7 -> A1
    Sensor 4 -> A4    Sensor 8 -> A0
    VCC -> 5V, GND -> GND, LEDON niet aangesloten (IR-leds altijd aan)

  Werking:
    1. Na het opstarten heb je 2 s om de sensor klaar te houden.
    2. Daarna 10 s kalibreren (ingebouwde led D13 brandt):
       beweeg de sensorbalk heen en weer over de zwarte lijn EN de witte ondergrond.
    3. Daarna toont de Serial Monitor (115200 baud) elke 100 ms:
       - de ruwe waarden (0-1023)
       - de gekalibreerde waarden (0 = wit, 1000 = zwart)
       - een balkje waar de lijn ligt
       - de lijnpositie (0 = onder sensor 1, 3500 = midden, 7000 = onder sensor 8)

  Zet PLOTTER op 1 om de ruwe waarden in de Serial Plotter te bekijken.

  Let op: bij de QTR-8A geeft wit (veel reflectie) een LAGE waarde
  en zwart (weinig reflectie) een HOGE waarde.
*/

#define PLOTTER 0   // 0 = Serial Monitor (tekst), 1 = Serial Plotter (grafiek)

const uint8_t NUM_SENSORS = 8;
// Index 0 = sensor 1 ... index 7 = sensor 8
const uint8_t sensorPins[NUM_SENSORS] = {A7, A6, A5, A4, A3, A2, A1, A0};

const unsigned long CAL_TIME_MS = 10000;  // kalibratieduur
const uint8_t SAMPLES = 4;                // metingen per sensor (uitmiddelen)
const uint16_t MIN_RANGE = 100;           // minder verschil = verdachte sensor
const uint16_t LINE_THRESHOLD = 500;      // vanaf hier "zwart" in het balkje

uint16_t raw[NUM_SENSORS];
uint16_t calMin[NUM_SENSORS];
uint16_t calMax[NUM_SENSORS];
uint16_t cal[NUM_SENSORS];

// ---------- Hulpfuncties ----------

void readRaw() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint16_t sum = 0;
    for (uint8_t s = 0; s < SAMPLES; s++) {
      sum += analogRead(sensorPins[i]);
    }
    raw[i] = sum / SAMPLES;
  }
}

void printPadded(long value, uint8_t width) {
  char buf[8];
  ltoa(value, buf, 10);
  for (uint8_t n = strlen(buf); n < width; n++) Serial.print(' ');
  Serial.print(buf);
}

void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }

  Serial.println(F("Kalibratie start over 2 seconden..."));
  delay(2000);
  Serial.println(F("Kalibreren: beweeg de sensor 10 s over de lijn en de ondergrond."));
  digitalWrite(LED_BUILTIN, HIGH);

  unsigned long start = millis();
  while (millis() - start < CAL_TIME_MS) {
    readRaw();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < calMin[i]) calMin[i] = raw[i];
      if (raw[i] > calMax[i]) calMax[i] = raw[i];
    }
    delay(5);
  }
  digitalWrite(LED_BUILTIN, LOW);

  // Resultaat tonen en sensoren controleren
  Serial.println(F("Kalibratie klaar."));
  Serial.println(F("Sensor   min   max  verschil"));
  bool allOk = true;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint16_t range = calMax[i] - calMin[i];
    Serial.print(F("  S"));
    Serial.print(i + 1);
    Serial.print(F("  "));
    printPadded(calMin[i], 5);
    printPadded(calMax[i], 6);
    printPadded(range, 10);
    if (range < MIN_RANGE) {
      Serial.print(F("  <-- reageert nauwelijks! Check bedrading/hoogte"));
      allOk = false;
    }
    Serial.println();
  }
  if (allOk) Serial.println(F("Alle sensoren reageren. Test start."));
  Serial.println();
}

// ---------- Setup & loop ----------

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

#if PLOTTER
  // Geen kalibratie nodig voor de plotter
#else
  Serial.println(F("=== QTR-8A sensortest ==="));
  calibrate();
#endif
}

void loop() {
  readRaw();

#if PLOTTER
  // Ruwe waarden naast elkaar voor de Serial Plotter
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("S"));
    Serial.print(i + 1);
    Serial.print(':');
    Serial.print(raw[i]);
    Serial.print(i < NUM_SENSORS - 1 ? ',' : '\n');
  }
  delay(20);

#else
  // Gekalibreerde waarden (0-1000) en lijnpositie berekenen
  uint32_t weighted = 0;
  uint32_t total = 0;
  bool lineSeen = false;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint16_t range = calMax[i] - calMin[i];
    long v = 0;
    if (range > 0) v = ((long)raw[i] - calMin[i]) * 1000L / range;
    v = constrain(v, 0, 1000);
    cal[i] = v;

    if (v > 200) lineSeen = true;
    if (v > 50) {                       // ruis negeren
      weighted += (uint32_t)v * i * 1000UL;
      total += v;
    }
  }

  Serial.print(F("Ruw:"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) printPadded(raw[i], 5);

  Serial.print(F(" | Kal:"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) printPadded(cal[i], 5);

  Serial.print(F(" | ["));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(cal[i] >= LINE_THRESHOLD ? '#' : '.');
  }
  Serial.print(F("] "));

  if (lineSeen && total > 0) {
    Serial.print(F("Positie: "));
    Serial.println(weighted / total);
  } else {
    Serial.println(F("Geen lijn"));
  }

  delay(100);
#endif
}
