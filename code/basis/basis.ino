/*
  Basisprogramma linefollower - Arduino Nano
  -------------------------------------------
  Volgende zaken werken samen:
    - instelbare parameters met SerialCommands (cyclustijd, debug on/off, start/stop)
    - parameters worden opgeslagen in het EEPROM-geheugen
    - start/stop ook met een drukknop via een externe (hardware) interrupt
    - draadloze communicatie via de HC-06 (Bluetooth)

  Bedrading:
    HC-06 TX -> D0/RX, HC-06 RX -> D1/TX via spanningsdeler 1k/2k,
    HC-06 VCC -> +5V, GND -> GND
    Drukknop tussen D2 en GND (interne pull-up)
    Ingebouwde led D13: knippert als de robot "rijdt"

  LET OP: koppel de HC-06 los (minstens de draad op D0) tijdens het uploaden.

  Commando's (via de app Serial Bluetooth Terminal of de Serial Monitor, 9600 baud):
    on                 starten
    off                stoppen
    set cycle [us]     cyclustijd in microseconden (bv. set cycle 5000)
    debug              alle waardes 1 keer bekijken
    debug on           elke seconde de waardes tonen
    debug off          stoppen met elke seconde tonen
    help               lijst met commando's

  Cyclustijd:
    De code in "cycle()" wordt exact om de cyclustijd uitgevoerd.
    Hier laten we er een led mee knipperen, later komt hier de lijnvolger-code
    (sensoren lezen -> PID -> motoren sturen).
*/

#include <EEPROM.h>

#define SerialPort Serial

// ---------- SerialCommand: eenvoudige commando-parser ----------
// Leest tekst tot einde regel, splitst op spaties en roept de juiste functie op.
// Voorbeeld "set cycle 5000": functie van "set" wordt opgeroepen,
// sCmd.next() geeft "cycle", nog eens sCmd.next() geeft "5000".
#define SERIALCOMMAND_BUFFER    32   // max lengte van 1 commando-regel
#define SERIALCOMMAND_MAXLENGTH 8    // max lengte van een commandonaam
#define SERIALCOMMAND_MAXCMDS   10   // max aantal commando's

class SerialCommand {
  public:
    SerialCommand(Stream &p) : port(p), commandCount(0), defaultHandler(NULL), bufPos(0), last(NULL) {
      buffer[0] = '\0';
    }

    void addCommand(const char *command, void (*function)()) {
      if (commandCount >= SERIALCOMMAND_MAXCMDS) return;
      strncpy(commandList[commandCount].command, command, SERIALCOMMAND_MAXLENGTH);
      commandList[commandCount].command[SERIALCOMMAND_MAXLENGTH] = '\0';
      commandList[commandCount].function = function;
      commandCount++;
    }

    void setDefaultHandler(void (*function)(const char *)) {
      defaultHandler = function;
    }

    void readSerial() {  // in loop() oproepen
      while (port.available() > 0) {
        char c = port.read();
        if (c == '\n' || c == '\r') {  // einde regel (CR, LF of CR+LF)
          if (bufPos > 0) processBuffer();
          buffer[0] = '\0';
          bufPos = 0;
        } else if (bufPos < SERIALCOMMAND_BUFFER) {
          buffer[bufPos++] = c;
          buffer[bufPos] = '\0';
        }
      }
    }

    char *next() {  // volgend argument, of NULL als er geen meer is
      return strtok_r(NULL, " ", &last);
    }

  private:
    struct CommandInfo {
      char command[SERIALCOMMAND_MAXLENGTH + 1];
      void (*function)();
    };
    Stream &port;
    CommandInfo commandList[SERIALCOMMAND_MAXCMDS];
    uint8_t commandCount;
    void (*defaultHandler)(const char *);
    char buffer[SERIALCOMMAND_BUFFER + 1];
    uint8_t bufPos;
    char *last;

    void processBuffer() {
      char *command = strtok_r(buffer, " ", &last);
      if (command == NULL) return;
      for (uint8_t i = 0; i < commandCount; i++) {
        if (strcmp(command, commandList[i].command) == 0) {
          commandList[i].function();
          return;
        }
      }
      if (defaultHandler != NULL) defaultHandler(command);
    }
};


const long BAUDRATE = 9600;            // standaard HC-06
const uint8_t BUTTON_PIN = 2;          // D2 = INT0
const uint8_t LED_PIN = LED_BUILTIN;   // D13
const unsigned long DEBOUNCE_MS = 50;
const unsigned long DEBUG_INTERVAL_MS = 1000;
const unsigned long BLINK_US = 500000; // led wisselt elke 0,5 s (bij rijden)

SerialCommand sCmd(SerialPort);

// ---------- parameters (opgeslagen in EEPROM) ----------
const uint16_t PARAMS_VERSION = 0xB001;  // wijzig dit als je de struct aanpast
const int EEPROM_ADDRESS = 0;

struct Params {
  uint16_t version;         // om te controleren of EEPROM geldige data bevat
  unsigned long cycleTime;  // microseconden
  bool debug;               // elke seconde debug-info tonen
} params;

void loadDefaults() {
  params.version = PARAMS_VERSION;
  params.cycleTime = 1000;  // 1 ms
  params.debug = false;
}

void saveParams() {
  EEPROM.put(EEPROM_ADDRESS, params);  // schrijft enkel bytes die veranderd zijn
}

void loadParams() {
  EEPROM.get(EEPROM_ADDRESS, params);
  if (params.version != PARAMS_VERSION) {  // eerste keer of lege EEPROM
    loadDefaults();
    saveParams();
    SerialPort.println(F("EEPROM leeg: standaardwaarden opgeslagen"));
  }
}

// ---------- start/stop ----------
// running wordt NIET in EEPROM bewaard: na opstarten staat de robot altijd stil.
volatile bool running = false;
volatile bool buttonChanged = false;
volatile unsigned long lastPress = 0;

void startStopISR() {  // kort houden: geen Serial of delay hierin
  unsigned long now = millis();
  if (now - lastPress < DEBOUNCE_MS) return;  // dender negeren
  lastPress = now;
  running = !running;
  buttonChanged = true;
}

// ---------- cyclus ----------
unsigned long previousCycle = 0;
unsigned long calculationTime = 0;
unsigned long blinkTimer = 0;
bool ledState = false;
unsigned long lastDebug = 0;

void cycle() {
  // ===== hier komt later de lijnvolger-code =====
  if (running) {
    blinkTimer += params.cycleTime;
    if (blinkTimer >= BLINK_US) {
      blinkTimer = 0;
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState);
    }
  } else if (ledState) {
    ledState = false;
    blinkTimer = 0;
    digitalWrite(LED_PIN, LOW);
  }
}

// ---------- commando's ----------
void onHelp() {
  SerialPort.println(F("Commando's:"));
  SerialPort.println(F("  on | off"));
  SerialPort.println(F("  set cycle [us]"));
  SerialPort.println(F("  debug | debug on | debug off"));
  SerialPort.println(F("  help"));
}

void onOn() {
  running = true;
  SerialPort.println(F("START"));
}

void onOff() {
  running = false;
  SerialPort.println(F("STOP"));
}

void onSet() {
  char *param = sCmd.next();
  char *value = sCmd.next();
  if (param == NULL || value == NULL) {
    SerialPort.println(F("Gebruik: set cycle [us]"));
    return;
  }
  if (strcmp(param, "cycle") == 0) {
    long v = atol(value);
    if (v < 100 || v > 1000000) {
      SerialPort.println(F("Fout: cycle moet tussen 100 en 1000000 us liggen"));
      return;
    }
    params.cycleTime = (unsigned long)v;
    saveParams();
    SerialPort.print(F("cycle = "));
    SerialPort.print(params.cycleTime);
    SerialPort.println(F(" us (opgeslagen)"));
  } else {
    SerialPort.print(F("Onbekende parameter: "));
    SerialPort.println(param);
  }
}

void printDebug() {
  SerialPort.print(F("running: "));
  SerialPort.print(running ? F("ja") : F("nee"));
  SerialPort.print(F(" | cycle: "));
  SerialPort.print(params.cycleTime);
  SerialPort.print(F(" us | rekentijd: "));
  SerialPort.print(calculationTime);
  SerialPort.print(F(" us | debug: "));
  SerialPort.print(params.debug ? F("on") : F("off"));
  SerialPort.print(F(" | uptime: "));
  SerialPort.print(millis() / 1000);
  SerialPort.println(F(" s"));
}

void onDebug() {
  char *arg = sCmd.next();
  if (arg == NULL) {
    printDebug();
  } else if (strcmp(arg, "on") == 0) {
    params.debug = true;
    saveParams();
    SerialPort.println(F("debug on (opgeslagen)"));
  } else if (strcmp(arg, "off") == 0) {
    params.debug = false;
    saveParams();
    SerialPort.println(F("debug off (opgeslagen)"));
  } else {
    SerialPort.println(F("Gebruik: debug | debug on | debug off"));
  }
}

void onUnknownCommand(const char *command) {
  SerialPort.print(F("Onbekend commando: "));
  SerialPort.println(command);
  SerialPort.println(F("Typ 'help' voor de lijst."));
}

// ---------- setup & loop ----------
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  SerialPort.begin(BAUDRATE);
  SerialPort.println(F("Linefollower basisprogramma gestart"));

  loadParams();

  sCmd.addCommand("on", onOn);
  sCmd.addCommand("off", onOff);
  sCmd.addCommand("set", onSet);
  sCmd.addCommand("debug", onDebug);
  sCmd.addCommand("help", onHelp);
  sCmd.setDefaultHandler(onUnknownCommand);

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), startStopISR, FALLING);

  printDebug();
  onHelp();
  previousCycle = micros();
}

void loop() {
  sCmd.readSerial();

  // melding als de knop gebruikt werd
  if (buttonChanged) {
    buttonChanged = false;
    SerialPort.println(running ? F("START (knop)") : F("STOP (knop)"));
  }

  // cyclus: elke params.cycleTime microseconden
  unsigned long current = micros();
  if (current - previousCycle >= params.cycleTime) {
    previousCycle = current;
    cycle();
    calculationTime = micros() - current;
  }

  // debug-info elke seconde (als debug on)
  if (params.debug && millis() - lastDebug >= DEBUG_INTERVAL_MS) {
    lastDebug = millis();
    printDebug();
  }
}
