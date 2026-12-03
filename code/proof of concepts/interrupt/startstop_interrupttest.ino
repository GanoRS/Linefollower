/*
  Start/stop interrupt test - Arduino Nano
  -----------------------------------------
  Test ENKEL de start/stop drukknop met een hardware interrupt.

  Bedrading (volgens schema):
    Drukknop SW1 tussen D2 en GND.
    Geen externe weerstand: D2 gebruikt de interne pull-up (INPUT_PULLUP).
      knop losgelaten -> D2 = HIGH
      knop ingedrukt  -> D2 = LOW  (dalende flank = interrupt)
    Ingebouwde led D13 toont de toestand (geen extra bedrading).

  Waarom D2?
    Op de Arduino Nano kan een hardware interrupt enkel op D2 (INT0) of D3 (INT1).

  Gebruik:
    1. Upload en open de Serial Monitor (115200 baud).
    2. Druk op de knop: led D13 gaat AAN  -> "START"
       Druk opnieuw:     led D13 gaat UIT  -> "STOP"
    3. Bewijs dat het een interrupt is:
       de loop() doet telkens een lange delay van 3 s ("bezig...").
       Toch reageert de led METEEN op de knop, ook midden in die delay.
       Met gewone polling (digitalRead in de loop) zou je de druk missen
       of pas na 3 s zien.
    4. Debounce: een knop "dendert" (1 druk = meerdere korte pulsen).
       Pulsen binnen DEBOUNCE_MS na de vorige worden genegeerd.
       Het aantal genegeerde pulsen wordt getoond, zo zie je het denderen.
*/

const uint8_t BUTTON_PIN = 2;          // D2 = INT0
const uint8_t LED_PIN = LED_BUILTIN;   // D13
const unsigned long DEBOUNCE_MS = 50;  // ms tussen 2 geldige drukken
const unsigned long BUSY_MS = 3000;    // lange "bezige" taak in de loop

// Variabelen die in de ISR veranderen moeten volatile zijn
volatile bool running = false;
volatile bool changed = false;
volatile unsigned long lastPress = 0;
volatile unsigned int presses = 0;
volatile unsigned int bounces = 0;

// Interrupt Service Routine: kort houden, geen Serial of delay hierin!
void startStopISR() {
  unsigned long now = millis();
  if (now - lastPress < DEBOUNCE_MS) {
    bounces++;               // dender genegeerd
    return;
  }
  lastPress = now;
  running = !running;        // start <-> stop
  digitalWrite(LED_PIN, running ? HIGH : LOW);  // meteen zichtbaar
  presses++;
  changed = true;            // loop() meldt het in de Serial Monitor
}

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  Serial.println(F("Start/stop interrupt test"));
  Serial.println(F("Druk op de knop (D2) om te starten/stoppen."));

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), startStopISR, FALLING);
}

void loop() {
  // Gegevens veilig kopieren (interrupts even uit)
  noInterrupts();
  bool isRunning = running;
  bool wasChanged = changed;
  unsigned int p = presses;
  unsigned int b = bounces;
  changed = false;
  interrupts();

  if (wasChanged) {
    Serial.print(isRunning ? F(">>> START") : F(">>> STOP"));
    Serial.print(F("   (drukken: "));
    Serial.print(p);
    Serial.print(F(", genegeerde dender: "));
    Serial.print(b);
    Serial.println(F(")"));
  }

  // Lange bezige taak: de knop werkt hier toch meteen dankzij de interrupt
  Serial.print(F("bezig... toestand = "));
  Serial.println(isRunning ? F("RIJDEN") : F("STIL"));
  delay(BUSY_MS);
}
