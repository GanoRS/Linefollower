/*
  Finaal programma linefollower - Arduino Nano
  ---------------------------------------------
  Alles samen:
    - QTR-8A sensor (8 analoge sensoren) + kalibratie zwart/wit
    - lijnpositie berekenen + PID-regeling
    - DRV8833 H-brug met 2 motoren
    - instelbare parameters met SerialCommands via Bluetooth (HC-06)
    - parameters + kalibratie opgeslagen in het EEPROM-geheugen
    - start/stop met drukknop via een hardware interrupt (D2) of via Bluetooth

  Bedrading:
    QTR-8A:  sensor 1..8 -> A7, A6, A5, A4, A3, A2, A1, A0
             VCC -> 5V, GND -> GND, LEDON niet aangesloten (IR-leds altijd aan)
    DRV8833: AIN1 -> D5, AIN2 -> D6 (motor M1 = links)
             BIN1 -> D9, BIN2 -> D10 (motor M2 = rechts)
    HC-06:   TX -> D0/RX, RX -> D1/TX via spanningsdeler 1k/2k, VCC -> 5V, GND -> GND
    Knop:    tussen D2 en GND (interne pull-up)
    Led D13 (ingebouwd): brandt als de robot rijdt

  LET OP: koppel de HC-06 los (minstens de draad op D0) tijdens het uploaden.

  Commando's (app Serial Bluetooth Terminal, 9600 baud):
    on / off                starten / stoppen
    set cycle [us]          cyclustijd in microseconden
    set power [0..255]      basissnelheid
    set diff [0..1]         deel van de correctie dat de buitenste motor versnelt
    set kp [0..]            P-factor
    set ki [0..]            I-factor
    set kd [0..]            D-factor
    calibrate black         sensoren boven zwart houden en dit commando sturen
    calibrate white         sensoren boven wit houden en dit commando sturen
    debug                   alle waardes 1 keer bekijken
    debug on / debug off    elke seconde de waardes tonen / stoppen
    help                    lijst met commando's

  Eerste keer:
    1. calibrate black (sensoren boven de zwarte lijn)
    2. calibrate white (sensoren boven de witte ondergrond)
    3. robot op de lijn zetten, "on" of op de knop drukken.

  Stuurt de robot weg van de lijn i.p.v. ernaartoe? Zet REVERSE_STEERING op true.
  Rijdt een motor achteruit bij "vooruit"? Zet INVERT_M1 of INVERT_M2 op true.
*/

#include <EEPROM.h>

#define SerialPort Serial

// ================= SerialCommand: eenvoudige commando-parser =================
// Leest tekst tot einde regel, splitst op spaties en roept de juiste functie op.
// Voorbeeld "set kp 40": functie van "set" wordt opgeroepen,
// sCmd.next() geeft "kp", nog eens sCmd.next() geeft "40".
#define SERIALCOMMAND_BUFFER    32   // max lengte van 1 commando-regel
#define SERIALCOMMAND_MAXLENGTH 10   // max lengte van een commandonaam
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

SerialCommand sCmd(SerialPort);

// ================= instellingen hardware =================
const long BAUDRATE = 9600;            // standaard HC-06
const uint8_t BUTTON_PIN = 2;          // D2 = INT0
const uint8_t LED_PIN = LED_BUILTIN;   // D13
const unsigned long DEBOUNCE_MS = 50;
const unsigned long DEBUG_INTERVAL_MS = 1000;

// DRV8833
const uint8_t AIN1 = 5;
const uint8_t AIN2 = 6;
const uint8_t BIN1 = 9;
const uint8_t BIN2 = 10;
const bool INVERT_M1 = false;          // motor links andere draairichting
const bool INVERT_M2 = false;          // motor rechts andere draairichting
const bool REVERSE_STEERING = false;   // robot stuurt de verkeerde kant op

// QTR-8A: index 0 = sensor 1 ... index 7 = sensor 8
const uint8_t NUM_SENSORS = 8;
const uint8_t sensorPins[NUM_SENSORS] = {A7, A6, A5, A4, A3, A2, A1, A0};
const uint8_t CAL_SAMPLES = 20;        // metingen per sensor bij kalibratie
const int MIN_RANGE = 100;             // min. verschil zwart-wit per sensor
const int NOISE_LEVEL = 50;            // genormaliseerde waarde < 50 = ruis
const int LINE_LEVEL = 200;            // genormaliseerde waarde > 200 = lijn gezien
const float MAX_ERROR = 3.5;           // lijn helemaal onder sensor 1 of 8

// ================= parameters (opgeslagen in EEPROM) =================
const uint16_t PARAMS_VERSION = 0xF001;  // wijzig dit als je de struct aanpast
const int EEPROM_ADDRESS = 0;

struct Params {
  uint16_t version;
  unsigned long cycleTime;   // microseconden
  bool debug;
  int power;                 // 0..255
  float diff;                // 0..1
  float kp;
  float ki;
  float kd;
  int black[NUM_SENSORS];    // ruwe waarde boven zwart
  int white[NUM_SENSORS];    // ruwe waarde boven wit
} params;

void loadDefaults() {
  params.version = PARAMS_VERSION;
  params.cycleTime = 2000;   // 2 ms (8 sensoren lezen duurt ong. 1 ms)
  params.debug = false;
  params.power = 130;
  params.diff = 0.5;
  params.kp = 40;
  params.ki = 0;
  params.kd = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    params.black[i] = 0;     // 0/0 = nog niet gekalibreerd
    params.white[i] = 0;
  }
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

bool isCalibrated() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (params.black[i] - params.white[i] < MIN_RANGE) return false;
  }
  return true;
}

// ================= start/stop (interrupt) =================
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

// ================= motoren (DRV8833) =================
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

void setMotorLeft(int speed) {   // M1: vooruit = PWM op AIN1
  if (INVERT_M1) speed = -speed;
  driveRaw(AIN1, AIN2, speed);
}

void setMotorRight(int speed) {  // M2: vooruit = PWM op BIN2
  if (INVERT_M2) speed = -speed;
  driveRaw(BIN2, BIN1, speed);
}

void stopMotors() {  // uitlopen
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

// ================= sensoren (QTR-8A) =================
int raw[NUM_SENSORS];         // 0..1023 (wit = laag, zwart = hoog)
int normalised[NUM_SENSORS];  // 0 = wit, 1000 = zwart
float position = 0;           // -3.5 (sensor 1) .. 0 (midden) .. +3.5 (sensor 8)
bool lineSeen = false;

void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    raw[i] = analogRead(sensorPins[i]);
  }
}

// lijnpositie = gewogen gemiddelde van de genormaliseerde waarden
void calculatePosition() {
  long weighted = 0;
  long total = 0;
  lineSeen = false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    long range = params.black[i] - params.white[i];
    long v = 0;
    if (range > 0) v = ((long)raw[i] - params.white[i]) * 1000L / range;
    v = constrain(v, 0, 1000);
    normalised[i] = v;
    if (v > LINE_LEVEL) lineSeen = true;
    if (v > NOISE_LEVEL) {
      weighted += v * (long)i * 1000L;
      total += v;
    }
  }
  if (lineSeen && total > 0) {
    position = (weighted / (float)total) / 1000.0 - MAX_ERROR;  // -3.5 .. +3.5
  }
  // lijn kwijt: position behoudt zijn vorige waarde (zie cycle)
}

// ================= PID-regeling =================
float error = 0;
float lastError = 0;
float iTerm = 0;
float output = 0;
int powerLeft = 0;
int powerRight = 0;

void resetPID() {
  error = 0;
  lastError = 0;
  iTerm = 0;
  output = 0;
}

// ================= cyclus =================
unsigned long previousCycle = 0;
unsigned long calculationTime = 0;
unsigned long lastDebug = 0;
bool wasRunning = false;
bool notCalibratedMsg = false;

void cycle() {
  readSensors();
  calculatePosition();

  bool isRunning = running;  // kopie (kan door interrupt veranderen)

  if (isRunning && !isCalibrated()) {  // niet rijden zonder kalibratie
    running = false;
    isRunning = false;
    notCalibratedMsg = true;
  }

  if (!isRunning) {
    if (wasRunning) stopMotors();
    wasRunning = false;
    digitalWrite(LED_PIN, LOW);
    powerLeft = 0;
    powerRight = 0;
    return;
  }

  if (!wasRunning) {  // net gestart
    resetPID();
    wasRunning = true;
    digitalWrite(LED_PIN, HIGH);
  }

  // fout berekenen
  if (lineSeen) {
    error = position;
  } else {
    // lijn kwijt: hard draaien naar de kant waar de lijn het laatst was
    // (position bevat nog de laatst geziene positie)
    error = (position >= 0) ? MAX_ERROR : -MAX_ERROR;
  }
  if (REVERSE_STEERING) error = -error;

  // PID
  float dt = params.cycleTime / 1000000.0;  // seconden
  float pTerm = params.kp * error;
  iTerm += params.ki * error * dt;
  iTerm = constrain(iTerm, -510, 510);      // anti-windup
  float dTerm = params.kd * (error - lastError) / dt;
  lastError = error;

  output = constrain(pTerm + iTerm + dTerm, -510, 510);

  // correctie verdelen over de motoren (diff = deel voor de buitenste motor)
  if (output >= 0) {
    powerLeft = constrain(params.power + params.diff * output, -255, 255);
    powerRight = constrain(powerLeft - output, -255, 255);
    powerLeft = powerRight + output;
  } else {
    powerRight = constrain(params.power - params.diff * output, -255, 255);
    powerLeft = constrain(powerRight + output, -255, 255);
    powerRight = powerLeft - output;
  }

  setMotorLeft(powerLeft);
  setMotorRight(powerRight);
}

// ================= commando's =================
void onHelp() {
  SerialPort.println(F("Commando's:"));
  SerialPort.println(F("  on | off"));
  SerialPort.println(F("  set cycle|power|diff|kp|ki|kd [waarde]"));
  SerialPort.println(F("  calibrate black | calibrate white"));
  SerialPort.println(F("  debug | debug on | debug off"));
  SerialPort.println(F("  help"));
}

void onOn() {
  if (!isCalibrated()) {
    SerialPort.println(F("Niet gekalibreerd! Eerst: calibrate black, calibrate white"));
    return;
  }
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
    SerialPort.println(F("Gebruik: set cycle|power|diff|kp|ki|kd [waarde]"));
    return;
  }

  if (strcmp(param, "cycle") == 0) {
    long v = atol(value);
    if (v < 1000 || v > 1000000) {
      SerialPort.println(F("Fout: cycle tussen 1000 en 1000000 us"));
      return;
    }
    params.cycleTime = v;
  } else if (strcmp(param, "power") == 0) {
    int v = atoi(value);
    if (v < 0 || v > 255) {
      SerialPort.println(F("Fout: power tussen 0 en 255"));
      return;
    }
    params.power = v;
  } else if (strcmp(param, "diff") == 0) {
    float v = atof(value);
    if (v < 0 || v > 1) {
      SerialPort.println(F("Fout: diff tussen 0 en 1"));
      return;
    }
    params.diff = v;
  } else if (strcmp(param, "kp") == 0) {
    params.kp = max(0.0, atof(value));
  } else if (strcmp(param, "ki") == 0) {
    params.ki = max(0.0, atof(value));
    iTerm = 0;
  } else if (strcmp(param, "kd") == 0) {
    params.kd = max(0.0, atof(value));
  } else {
    SerialPort.print(F("Onbekende parameter: "));
    SerialPort.println(param);
    return;
  }
  saveParams();
  SerialPort.print(param);
  SerialPort.print(F(" = "));
  SerialPort.print(value);
  SerialPort.println(F(" (opgeslagen)"));
}

// gemiddelde van meerdere metingen per sensor
void averageSensors(int *dest) {
  long sum[NUM_SENSORS] = {0};
  for (uint8_t s = 0; s < CAL_SAMPLES; s++) {
    readSensors();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) sum[i] += raw[i];
    delay(2);
  }
  for (uint8_t i = 0; i < NUM_SENSORS; i++) dest[i] = sum[i] / CAL_SAMPLES;
}

void printArray(const int *a) {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    SerialPort.print(a[i]);
    SerialPort.print(i < NUM_SENSORS - 1 ? F(" ") : F("\n"));
  }
}

void onCalibrate() {
  char *arg = sCmd.next();
  if (running) {
    SerialPort.println(F("Eerst stoppen (off) voor je kalibreert"));
    return;
  }
  if (arg != NULL && strcmp(arg, "black") == 0) {
    averageSensors(params.black);
    SerialPort.print(F("zwart: "));
    printArray(params.black);
  } else if (arg != NULL && strcmp(arg, "white") == 0) {
    averageSensors(params.white);
    SerialPort.print(F("wit:   "));
    printArray(params.white);
  } else {
    SerialPort.println(F("Gebruik: calibrate black | calibrate white"));
    return;
  }
  saveParams();

  // controle: elke sensor moet genoeg verschil tussen zwart en wit zien
  bool ok = true;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (params.black[i] - params.white[i] < MIN_RANGE) ok = false;
  }
  if (ok) {
    SerialPort.println(F("Kalibratie OK (opgeslagen)"));
  } else {
    SerialPort.println(F("Opgeslagen. Nog niet OK: doe zowel black als white,"));
    SerialPort.println(F("en controleer de hoogte van de sensor als dit blijft."));
  }
}

void printDebug() {
  SerialPort.println(F("--- debug ---"));
  SerialPort.print(F("running: "));
  SerialPort.print(running ? F("ja") : F("nee"));
  SerialPort.print(F(" | gekalibreerd: "));
  SerialPort.println(isCalibrated() ? F("ja") : F("nee"));
  SerialPort.print(F("cycle: "));
  SerialPort.print(params.cycleTime);
  SerialPort.print(F(" us | rekentijd: "));
  SerialPort.print(calculationTime);
  SerialPort.println(F(" us"));
  SerialPort.print(F("power: "));
  SerialPort.print(params.power);
  SerialPort.print(F(" | diff: "));
  SerialPort.print(params.diff, 2);
  SerialPort.print(F(" | kp: "));
  SerialPort.print(params.kp, 3);
  SerialPort.print(F(" | ki: "));
  SerialPort.print(params.ki, 3);
  SerialPort.print(F(" | kd: "));
  SerialPort.println(params.kd, 4);
  SerialPort.print(F("zwart: "));
  printArray(params.black);
  SerialPort.print(F("wit:   "));
  printArray(params.white);
  SerialPort.print(F("ruw:   "));
  printArray(raw);
  SerialPort.print(F("norm:  "));
  printArray(normalised);
  SerialPort.print(F("positie: "));
  if (lineSeen) SerialPort.print(position, 2);
  else SerialPort.print(F("geen lijn"));
  SerialPort.print(F(" | output: "));
  SerialPort.print(output, 1);
  SerialPort.print(F(" | links: "));
  SerialPort.print(powerLeft);
  SerialPort.print(F(" | rechts: "));
  SerialPort.println(powerRight);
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

// ================= setup & loop =================
void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  stopMotors();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  SerialPort.begin(BAUDRATE);
  SerialPort.println(F("Linefollower gestart"));

  loadParams();

  sCmd.addCommand("on", onOn);
  sCmd.addCommand("off", onOff);
  sCmd.addCommand("set", onSet);
  sCmd.addCommand("calibrate", onCalibrate);
  sCmd.addCommand("debug", onDebug);
  sCmd.addCommand("help", onHelp);
  sCmd.setDefaultHandler(onUnknownCommand);

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), startStopISR, FALLING);

  if (!isCalibrated()) {
    SerialPort.println(F("Nog niet gekalibreerd: calibrate black, calibrate white"));
  }
  onHelp();
  previousCycle = micros();
}

void loop() {
  sCmd.readSerial();

  // meldingen (Serial mag niet in de interrupt of midden in de cyclus)
  if (buttonChanged) {
    buttonChanged = false;
    SerialPort.println(running ? F("START (knop)") : F("STOP (knop)"));
  }
  if (notCalibratedMsg) {
    notCalibratedMsg = false;
    SerialPort.println(F("Niet gekalibreerd! Eerst: calibrate black, calibrate white"));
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
