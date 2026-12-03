/*
  HC-06 Bluetooth test - Arduino Nano
  ------------------------------------
  Test ENKEL de draadloze communicatie in twee richtingen (duplex)
  tussen de Nano en een smartphone.

  Bedrading (volgens schema):
    HC-06 TX  -> D0/RX Nano
    HC-06 RX  -> D1/TX Nano via spanningsdeler (R1 = 1k naar D1, R2 = 2k naar GND)
                 5 V van de Nano wordt zo ongeveer 3,3 V voor de HC-06
    HC-06 VCC -> +5V Nano,  HC-06 GND -> GND Nano

  LET OP:
    - De HC-06 hangt op dezelfde pinnen als de USB-verbinding (D0/D1).
      Koppel de HC-06 los (of minstens de draad op D0) tijdens het UPLOADEN,
      anders mislukt het uploaden. Daarna terug aansluiten.
    - Standaard baudrate van de HC-06 is 9600. Standaard pincode is 1234.

  Gebruik:
    1. Upload de code (HC-06 los), sluit de HC-06 terug aan.
       De led van de HC-06 knippert snel = nog niet verbonden.
    2. Koppel je gsm via de Bluetooth-instellingen met "HC-06" (pincode 1234).
    3. Open de app "Serial Bluetooth Terminal" en verbind met HC-06.
       De led van de HC-06 brandt nu continu = verbonden.
    4. Typ een commando en verstuur het:
         ping     -> Nano antwoordt "pong"
         led on   -> ingebouwde led (D13) gaat aan
         led off  -> ingebouwde led gaat uit
         status   -> toont led-toestand en tijd sinds opstarten
         help     -> toont deze lijst
       Elke andere tekst wordt teruggestuurd (echo).
    5. Elke 5 s stuurt de Nano zelf een bericht, zo zie je dat
       communicatie Nano -> gsm ook werkt zonder dat je iets stuurt.

  Werkt het?
    - Ontvangen werkt  -> de led gaat aan/uit met "led on"/"led off".
    - Versturen werkt  -> je ziet "pong", de echo en de berichten elke 5 s.
*/

const long BAUDRATE = 9600;              // standaard HC-06
const uint8_t LED_PIN = LED_BUILTIN;     // D13
const unsigned long HEARTBEAT_MS = 5000; // interval automatisch bericht

String buffer = "";
bool ledOn = false;
unsigned long lastHeartbeat = 0;
unsigned long counter = 0;

void printHelp() {
  Serial.println(F("Commando's: ping | led on | led off | status | help"));
}

void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "ping") {
    Serial.println(F("pong"));
  } else if (cmd == "led on") {
    ledOn = true;
    digitalWrite(LED_PIN, HIGH);
    Serial.println(F("led staat AAN"));
  } else if (cmd == "led off") {
    ledOn = false;
    digitalWrite(LED_PIN, LOW);
    Serial.println(F("led staat UIT"));
  } else if (cmd == "status") {
    Serial.print(F("led: "));
    Serial.print(ledOn ? F("aan") : F("uit"));
    Serial.print(F(" | tijd sinds opstarten: "));
    Serial.print(millis() / 1000);
    Serial.println(F(" s"));
  } else if (cmd == "help") {
    printHelp();
  } else {
    Serial.print(F("echo: "));
    Serial.println(cmd);
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(BAUDRATE);
  delay(500);
  Serial.println(F("HC-06 test gestart"));
  printHelp();
}

void loop() {
  // Ontvangen: tekens verzamelen tot einde regel (\n of \r)
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(buffer);
      buffer = "";
    } else if (buffer.length() < 40) {
      buffer += c;
    }
  }

  // Versturen: elke 5 s een bericht vanuit de Nano
  if (millis() - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = millis();
    counter++;
    Serial.print(F("Nano leeft - bericht "));
    Serial.println(counter);
  }
}
