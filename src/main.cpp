/*
  ===========================================================
  SMART HOME SECURITY SYSTEM - ESP32
  Non-blocking, state-machine architecture
  (Env sensor: DHT11)
  ===========================================================
  Modules run independently every loop() using millis()-based
  timers instead of delay(), so RFID / ultrasonic / IR / env
  sensing / display / servos never block each other.

  Libraries required (Library Manager):
    - MFRC522        (RFID)
    - Adafruit GFX
    - Adafruit ILI9341
    - ESP32Servo
    - DHT sensor library (Adafruit) + Adafruit Unified Sensor

  NOTE: RC522 and ILI9341 share SPI. Adjust RFID_SS_PIN /
  TFT_CS / TFT_DC / TFT_RST below to match your actual wiring
  ("existing SPI" in your table didn't specify exact CS/DC/RST
  pins, so placeholders are used - change them to your board).
  ===========================================================
*/

#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <DHT.h>
#include <ESP32Servo.h>
#include <MFRC522.h>
#include <SPI.h>

#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <WiFi.h>

const char *ssid = "OPPO A78 PRO 5G";
const char *password = "12345678";
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
// -------------------- FORWARD DECLARATIONS --------------------
void handleJoystick();
void handleRFID();
void updateMainDoorServo();
void handleUltrasonic();
void handleIR();
void updateVisitorDoorServo();
void handleDHT();
void handleMQ135();
void handleAlarms();
void updateDisplay();
void selectOrBack();
void moveMenu(int dir);
bool checkUID(byte *buffer, byte size);
float readDistanceCM();
void checkEnvironmentThresholds();
void drawMainMenu();
void drawRFIDScreen();
void drawUltrasonicScreen();
void drawVisitorScreen();
void drawEnvScreen();
void drawStatusScreen();
void header(const char *title);
void footer();

// ------------------------- PIN MAP -------------------------
#define RFID_SS_PIN 5   // RC522 SDA/SS pin
#define RFID_RST_PIN 22 // CHANGE to your RC522 RST pin

#define TFT_CS 15 // CHANGE to your TFT CS pin
#define TFT_DC 2  // CHANGE to your TFT DC pin
#define TFT_RST 4 // CHANGE to your TFT RST pin

#define SERVO1_PIN 13 // RFID main door lock
#define SERVO2_PIN 12 // Automatic visitor door

#define TRIG_PIN 26
#define ECHO_PIN 27

#define IR_PIN 33
#define DHT_PIN 25
#define DHT_TYPE DHT11 // module in use is a DHT11 (not DHT22)
#define MQ135_PIN 34   // ADC1 channel

#define BUZZER_PIN 14
#define LED_PIN 32

#define JOY_VRX 35 // ADC only, no VRy used per your spec
#define JOY_SW 16

// ------------------------- OBJECTS -------------------------
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
Servo doorServo;    // Servo 1 - main door
Servo visitorServo; // Servo 2 - visitor door
DHT dht(DHT_PIN, DHT_TYPE);

// Authorized card UID
byte authorizedUID[4] = {0x45, 0x86, 0x66, 0x06};

// ------------------------- MENU STATE -------------------------
enum MenuScreen {
  SCR_MAIN,
  SCR_RFID,
  SCR_ULTRASONIC,
  SCR_VISITOR,
  SCR_ENV,
  SCR_STATUS
};
MenuScreen currentScreen = SCR_MAIN;
int menuIndex = 0;
const char *menuItems[] = {"RFID STATUS", "Ultrasonic", "Visitor Sensor",
                           "Environment", "System Status"};
const int menuCount = 5;
bool screenDirty = true; // force redraw when true

// ------------------------- DOOR STATE MACHINES -------------------------
enum DoorState { DOOR_IDLE, DOOR_OPENING, DOOR_HOLD, DOOR_CLOSING };

DoorState mainDoorState = DOOR_IDLE;
unsigned long mainDoorTimer = 0;
const unsigned long DOOR_HOLD_TIME = 3500; // main (RFID) door stays open 3-4s

DoorState visitorDoorState = DOOR_IDLE;
unsigned long visitorDoorTimer = 0;
const unsigned long VISITOR_DOOR_HOLD_TIME = 3000;

String rfidStatusText = "Locked";

// ------------------------- ULTRASONIC / INTRUSION -------------------------
float lastDistanceCM = 999;
unsigned long lastUltrasonicRead = 0;
const unsigned long ULTRASONIC_INTERVAL = 300;
const float INTRUSION_DISTANCE_CM = 70.0;

bool personEntered = false; // set true by successful RFID unlock
bool roomOccupied = false;

bool intruderAlarmActive = false;
unsigned long intruderAlarmStart = 0;
const unsigned long INTRUDER_ALARM_DURATION = 10000; // 10 sec buzzer
bool intruderLedBlink = false; // LED keeps blinking until room empty

unsigned long lastLedBlinkToggle = 0;
const unsigned long LED_BLINK_INTERVAL = 300;
bool ledBlinkPhase = false;

// ------------------------- IR / VISITOR -------------------------
bool visitorDetected = false;
unsigned long lastIRCheck = 0;
const unsigned long IR_CHECK_INTERVAL = 150;

// ------------------------- ENVIRONMENT -------------------------
float temperature = NAN, humidity = NAN;
int co2ppm = 0;
unsigned long lastDHTRead = 0;
const unsigned long DHT_INTERVAL = 2000;
unsigned long lastMQ135Read = 0;
const unsigned long MQ135_INTERVAL = 1000;

const float TEMP_THRESHOLD = 35.0;
const float HUMIDITY_THRESHOLD = 80.0;
const int CO2_THRESHOLD = 600;

bool envWarningActive = false;
String envWarningText = "";

// ------------------------- JOYSTICK -------------------------
// Edge-triggered: a move only fires once per push, and only after the
// stick has returned to the center deadzone. This stops drift/noise on
// the analog pin from causing the screen to "auto-scroll" on its own.
const int JOY_CENTER_LOW = 2500;  // below this = pushed one way (idle is ~3024)
const int JOY_CENTER_HIGH = 3500; // above this = pushed the other way
enum JoyState { JOY_CENTER, JOY_LOW, JOY_HIGH };
JoyState joyState = JOY_CENTER;

// Button: also edge-triggered (fires once on press, must be released
// before it can fire again), plus a short debounce to ignore contact
// bounce / electrical noise.
bool joyBtnPrevReading = HIGH;
bool joyBtnStable = HIGH;
unsigned long lastJoyBtnChange = 0;
const unsigned long JOY_BTN_DEBOUNCE = 50;

// ------------------------- DISPLAY TIMER -------------------------
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 400;

// ------------------------- WEB SERVER / WEBSOCKETS -------------------------
void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len &&
      info->opcode == WS_TEXT) {
    data[len] = 0;
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, (char *)data);
    if (!error) {
      if (doc.containsKey("command")) {
        String cmd = doc["command"].as<String>();
        if (cmd == "open_mdoor") {
          mainDoorState = DOOR_OPENING;
          mainDoorTimer = millis();
          doorServo.write(90);
        } else if (cmd == "open_vdoor") {
          visitorDoorState = DOOR_OPENING;
          visitorDoorTimer = millis();
          visitorServo.write(90);
        } else if (cmd == "toggle_buzzer") {
          envWarningActive = !envWarningActive;
        } else if (cmd == "trigger_alarm") {
          intruderAlarmActive = true;
          intruderAlarmStart = millis();
        }
      }
    }
  }
}

void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
             AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

unsigned long lastWebUpdate = 0;
void updateWebClients() {
  if (millis() - lastWebUpdate > 500) {
    lastWebUpdate = millis();
    if (ws.count() > 0) {
      JsonDocument doc;
      doc["co2"] = co2ppm;
      doc["temp"] = temperature;
      doc["hum"] = humidity;
      doc["buzzer"] = intruderAlarmActive || envWarningActive;
      doc["ultra"] = lastDistanceCM;
      doc["led"] = intruderLedBlink;
      doc["vdoor"] = (visitorDoorState != DOOR_IDLE);
      doc["ir"] = visitorDetected;
      doc["mdoor"] = (mainDoorState != DOOR_IDLE);
      doc["rfid"] = rfidStatusText;
      switch (currentScreen) {
      case SCR_MAIN:
        doc["tft"] = "Main Menu";
        break;
      case SCR_RFID:
        doc["tft"] = "RFID Status";
        break;
      case SCR_ULTRASONIC:
        doc["tft"] = "Ultrasonic";
        break;
      case SCR_VISITOR:
        doc["tft"] = "Visitor";
        break;
      case SCR_ENV:
        doc["tft"] = "Environment";
        break;
      case SCR_STATUS:
        doc["tft"] = "System Status";
        break;
      }

      String jsonString;
      serializeJson(doc, jsonString);
      ws.textAll(jsonString);
    }
  }
}

// ===========================================================
//                          SETUP
// ===========================================================
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(JOY_SW, INPUT_PULLUP);

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  SPI.begin();
  rfid.PCD_Init();
  delay(50);
  Serial.println("---- RC522 self-test ----");
  rfid.PCD_DumpVersionToSerial();
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (v == 0x00 || v == 0xFF) {
    Serial.println("RC522 NOT responding! Check wiring (SDA/SS, RST, SCK, "
                   "MOSI, MISO) and that it's powered from 3.3V.");
  } else {
    Serial.print("RC522 OK, version reg = 0x");
    Serial.println(v, HEX);
  }
  Serial.println("--------------------------");

  dht.begin();

  doorServo.setPeriodHertz(50);
  doorServo.attach(SERVO1_PIN, 500, 2400);
  visitorServo.setPeriodHertz(50);
  visitorServo.attach(SERVO2_PIN, 500, 2400);
  doorServo.write(0);
  visitorServo.write(0);

  tft.begin();
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);

  drawMainMenu();

  // --- Initialize File System ---
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS Mount Failed");
  } else {
    Serial.println("LittleFS Mounted Successfully");
  }

  // --- Connect to Wi-Fi ---
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  // --- Start Web Server & WebSockets ---
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  ws.onEvent(onEvent);
  server.addHandler(&ws);
  server.begin();
}

// ===========================================================
//                          MAIN LOOP
// ===========================================================
void loop() {
  handleJoystick();
  handleRFID();
  updateMainDoorServo();
  handleUltrasonic();
  handleIR();
  updateVisitorDoorServo();
  handleDHT();
  handleMQ135();
  handleAlarms();
  updateDisplay();
  updateWebClients();
}

// ===========================================================
//                     1. JOYSTICK / MENU NAV
// ===========================================================
void handleJoystick() {
  unsigned long now = millis();

  // ---- DEBUG: print raw values every 500ms ----
  static unsigned long lastJoyDebug = 0;
  int vrx = analogRead(JOY_VRX); // 0-4095, center ~2048
  bool btnRaw = digitalRead(JOY_SW);
  if (now - lastJoyDebug >= 500) {
    lastJoyDebug = now;
    Serial.print("JOY VRx=");
    Serial.print(vrx);
    Serial.print("  BTN=");
    Serial.print(btnRaw);
    Serial.print("  state=");
    Serial.print(joyState == JOY_CENTER
                     ? "CENTER"
                     : (joyState == JOY_LOW ? "LOW" : "HIGH"));
    Serial.print("  menu=");
    Serial.println(menuIndex);
  }

  // ---- Axis: edge-triggered move, one step per push, with cooldown ----
  static unsigned long lastJoyMove = 0;
  if (vrx < JOY_CENTER_LOW) {
    if (joyState != JOY_LOW && (now - lastJoyMove > 300)) {
      joyState = JOY_LOW;
      lastJoyMove = now;
      moveMenu(-1);
      Serial.println(">> MENU UP");
    }
  } else if (vrx > JOY_CENTER_HIGH) {
    if (joyState != JOY_HIGH && (now - lastJoyMove > 300)) {
      joyState = JOY_HIGH;
      lastJoyMove = now;
      moveMenu(1);
      Serial.println(">> MENU DOWN");
    }
  } else {
    // Need a tiny debounce for returning to center to avoid noise resetting the
    // state
    if (now - lastJoyMove > 50) {
      joyState = JOY_CENTER;
    }
  }

  // ---- Button: debounced + edge-triggered select/back ----
  bool reading = btnRaw;
  if (reading != joyBtnPrevReading) {
    lastJoyBtnChange = now;
  }
  if ((now - lastJoyBtnChange) > JOY_BTN_DEBOUNCE) {
    if (reading != joyBtnStable) {
      joyBtnStable = reading;
      if (joyBtnStable == LOW) { // fires once, on the press (not while held)
        Serial.println(">> BTN PRESSED");
        selectOrBack();
      }
    }
  }
  joyBtnPrevReading = reading;
}

void selectOrBack() {
  if (currentScreen == SCR_MAIN) {
    // Select -> enter sub-screen
    switch (menuIndex) {
    case 0:
      currentScreen = SCR_RFID;
      break;
    case 1:
      currentScreen = SCR_ULTRASONIC;
      break;
    case 2:
      currentScreen = SCR_VISITOR;
      break;
    case 3:
      currentScreen = SCR_ENV;
      break;
    case 4:
      currentScreen = SCR_STATUS;
      break;
    }
  } else {
    // Back -> return to main menu
    currentScreen = SCR_MAIN;
  }
  screenDirty = true;
}

void moveMenu(int dir) {
  if (currentScreen != SCR_MAIN)
    return; // only navigate on main menu
  menuIndex = (menuIndex + dir + menuCount) % menuCount;
  screenDirty = true;
}

// ===========================================================
//                     2. RFID MAIN DOOR
// ===========================================================
void handleRFID() {
  if (mainDoorState != DOOR_IDLE)
    return; // busy with a cycle

  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial())
    return;

  bool authorized = checkUID(rfid.uid.uidByte, rfid.uid.size);

  Serial.print("Card detected, UID:");
  for (byte i = 0; i < rfid.uid.size; i++) {
    Serial.print(" 0x");
    if (rfid.uid.uidByte[i] < 0x10)
      Serial.print("0");
    Serial.print(rfid.uid.uidByte[i], HEX);
  }
  Serial.println(authorized ? "  -> AUTHORIZED" : "  -> DENIED");

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  if (authorized) {
    rfidStatusText = "Door Opening...";
    mainDoorState = DOOR_OPENING;
    personEntered = true;
    screenDirty = true;
  } else {
    rfidStatusText = "ACCESS DENIED";
    screenDirty = true;
  }
}

bool checkUID(byte *buffer, byte size) {
  if (size != 4)
    return false;
  for (byte i = 0; i < 4; i++) {
    if (buffer[i] != authorizedUID[i])
      return false;
  }
  return true;
}

void updateMainDoorServo() {
  unsigned long now = millis();
  switch (mainDoorState) {
  case DOOR_OPENING:
    doorServo.write(90);
    mainDoorTimer = now;
    mainDoorState = DOOR_HOLD;
    break;
  case DOOR_HOLD:
    if (now - mainDoorTimer >= DOOR_HOLD_TIME) {
      mainDoorState = DOOR_CLOSING;
    }
    break;
  case DOOR_CLOSING:
    doorServo.write(0);
    rfidStatusText = "Locked";
    mainDoorState = DOOR_IDLE;
    screenDirty = true;
    break;
  case DOOR_IDLE:
  default:
    break;
  }
}

// ===========================================================
//                 3. ULTRASONIC INTRUSION DETECTION
// ===========================================================
void handleUltrasonic() {
  unsigned long now = millis();
  if (now - lastUltrasonicRead < ULTRASONIC_INTERVAL)
    return;
  lastUltrasonicRead = now;

  lastDistanceCM = readDistanceCM();
  roomOccupied = (lastDistanceCM > 0 && lastDistanceCM < INTRUSION_DISTANCE_CM);

  if (roomOccupied) {
    if (personEntered) {
      // Legal occupant
      intruderAlarmActive = false;
      intruderLedBlink = false;
      digitalWrite(LED_PIN, HIGH); // steady ON = occupied, authorized
    } else {
      // Someone present without RFID unlock -> intruder
      if (!intruderAlarmActive && !intruderLedBlink) {
        intruderAlarmActive = true;
        intruderAlarmStart = now;
        intruderLedBlink = true;
      }
    }
  } else {
    // Room now empty
    personEntered = false;
    
    // Do not cancel the alarm or the blinking LED just because they stepped away!
    // The alarm will naturally time out in handleAlarms() after 10s.
    if (!intruderLedBlink) {
        digitalWrite(LED_PIN, LOW);
    }
  }
  screenDirty = true;
}

float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout (~5m)
  if (duration == 0)
    return -1; // no echo
  return duration * 0.0343 / 2.0;
}

// ===========================================================
//                     4. IR VISITOR DETECTION
// ===========================================================
void handleIR() {
  unsigned long now = millis();
  if (now - lastIRCheck < IR_CHECK_INTERVAL)
    return;
  lastIRCheck = now;

  bool irActive = (digitalRead(IR_PIN) ==
                   LOW); // most IR modules pull LOW on detect; invert if needed

  if (irActive && visitorDoorState == DOOR_IDLE) {
    visitorDetected = true;
    visitorDoorState = DOOR_OPENING;
    screenDirty = true;
  } else if (!irActive && visitorDoorState == DOOR_IDLE) {
    visitorDetected = false;
  }
}

void updateVisitorDoorServo() {
  unsigned long now = millis();
  switch (visitorDoorState) {
  case DOOR_OPENING:
    visitorServo.write(90);
    visitorDoorTimer = now;
    visitorDoorState = DOOR_HOLD;
    break;
  case DOOR_HOLD:
    if (now - visitorDoorTimer >= VISITOR_DOOR_HOLD_TIME) {
      visitorDoorState = DOOR_CLOSING;
    }
    break;
  case DOOR_CLOSING:
    visitorServo.write(0);
    visitorDetected = false;
    visitorDoorState = DOOR_IDLE;
    screenDirty = true;
    break;
  case DOOR_IDLE:
  default:
    break;
  }
}

// ===========================================================
//                 5. ENVIRONMENT (DHT11 + MQ135)
// ===========================================================
void handleDHT() {
  unsigned long now = millis();
  if (now - lastDHTRead < DHT_INTERVAL)
    return;
  lastDHTRead = now;

  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (!isnan(h) && !isnan(t)) {
    humidity = h;
    temperature = t;
    screenDirty = true;
  }
}

void handleMQ135() {
  unsigned long now = millis();
  if (now - lastMQ135Read < MQ135_INTERVAL)
    return;
  lastMQ135Read = now;

  int raw = analogRead(MQ135_PIN); // 0-4095
  // Rough linear placeholder mapping - calibrate MQ135 properly for real ppm
  co2ppm = map(raw, 0, 4095, 400, 2000);
  screenDirty = true;
}

void checkEnvironmentThresholds() {
  envWarningActive = false;
  envWarningText = "";

  if (temperature > TEMP_THRESHOLD) {
    envWarningActive = true;
    envWarningText = "Temperature High!";
  } else if (humidity > HUMIDITY_THRESHOLD) {
    envWarningActive = true;
    envWarningText = "Humidity High!";
  } else if (co2ppm > CO2_THRESHOLD) {
    envWarningActive = true;
    envWarningText = "CO2 LEVEL HIGH - OPEN WINDOWS";
  }
}

// ===========================================================
//                     6. ALARM COORDINATOR
// ===========================================================
void handleAlarms() {
  unsigned long now = millis();
  checkEnvironmentThresholds();

  bool buzzerShouldBeOn = false;

  // --- Intruder Alarm (Solid Tone) ---
  if (intruderAlarmActive) {
    if (now - intruderAlarmStart >= INTRUDER_ALARM_DURATION) {
      intruderAlarmActive = false; // buzzer times out, LED keeps blinking
    } else {
      buzzerShouldBeOn = true;
    }
  }

  // --- Door Open while Occupied (Solid Tone) ---
  bool mainDoorOpen = (mainDoorState != DOOR_IDLE);
  bool visitorDoorOpen = (visitorDoorState != DOOR_IDLE);
  if (roomOccupied && (mainDoorOpen || visitorDoorOpen)) {
    buzzerShouldBeOn = true;
  }

  // --- Environment Warning (SOS Pattern Tone) ---
  // If the buzzer isn't already ON for an intruder, play the SOS pattern
  if (envWarningActive && !buzzerShouldBeOn) {
    // SOS pattern in Morse Code: ... --- ...
    // S: 3 short (200ms ON, 200ms OFF) = 1200ms
    // O: 3 long (600ms ON, 200ms OFF) = 2400ms
    // S: 3 short (200ms ON, 200ms OFF) = 1200ms
    // Gap: 1400ms OFF
    // Total loop time: 6200ms

    unsigned long cycle = now % 6200;

    if (cycle < 1200) {
      // First 'S'
      buzzerShouldBeOn = (cycle % 400) < 200;
    } else if (cycle < 3600) {
      // 'O'
      unsigned long oCycle = cycle - 1200;
      buzzerShouldBeOn = (oCycle % 800) < 600;
    } else if (cycle < 4800) {
      // Second 'S'
      unsigned long sCycle = cycle - 3600;
      buzzerShouldBeOn = (sCycle % 400) < 200;
    } else {
      // Gap between SOS repetitions
      buzzerShouldBeOn = false;
    }
  }

  digitalWrite(BUZZER_PIN, buzzerShouldBeOn ? HIGH : LOW);

  // --- LED: blinks while an unresolved intrusion exists (room still occupied)
  // ---
  if (intruderLedBlink) {
    if (now - lastLedBlinkToggle >= LED_BLINK_INTERVAL) {
      lastLedBlinkToggle = now;
      ledBlinkPhase = !ledBlinkPhase;
      digitalWrite(LED_PIN, ledBlinkPhase ? HIGH : LOW);
    }
  }
}

// ===========================================================
//                        7. DISPLAY (TFT)
// ===========================================================
void updateDisplay() {
  unsigned long now = millis();
  if (now - lastDisplayUpdate < DISPLAY_INTERVAL)
    return;
  lastDisplayUpdate = now;

  if (!screenDirty) {
    // Still refresh live screens (status/env/ultrasonic) even if not "dirty",
    // since their values change continuously.
    if (currentScreen == SCR_STATUS || currentScreen == SCR_ENV ||
        currentScreen == SCR_ULTRASONIC) {
      // fallthrough to redraw
    } else {
      return;
    }
  }
  screenDirty = false;

  switch (currentScreen) {
  case SCR_MAIN:
    drawMainMenu();
    break;
  case SCR_RFID:
    drawRFIDScreen();
    break;
  case SCR_ULTRASONIC:
    drawUltrasonicScreen();
    break;
  case SCR_VISITOR:
    drawVisitorScreen();
    break;
  case SCR_ENV:
    drawEnvScreen();
    break;
  case SCR_STATUS:
    drawStatusScreen();
    break;
  }
}

void drawMainMenu() {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_CYAN);
  tft.setCursor(10, 10);
  tft.println("SMART HOUSE SECURITY");
  tft.drawFastHLine(0, 35, 320, ILI9341_WHITE);

  tft.setTextSize(2);
  for (int i = 0; i < menuCount; i++) {
    int y = 50 + i * 25;
    if (i == menuIndex) {
      tft.setTextColor(ILI9341_GREEN);
      tft.setCursor(10, y);
      tft.print("> ");
    } else {
      tft.setTextColor(ILI9341_WHITE);
      tft.setCursor(10, y);
      tft.print("  ");
    }
    tft.println(menuItems[i]);
  }
}

void drawRFIDScreen() {
  tft.fillScreen(ILI9341_BLACK);
  header("RFID DOOR");
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(10, 50);
  tft.println("Status:");
  tft.setTextColor(
      rfidStatusText == "Locked"
          ? ILI9341_GREEN
          : (rfidStatusText == "ACCESS DENIED" ? ILI9341_RED : ILI9341_YELLOW));
  tft.setCursor(10, 80);
  tft.println(rfidStatusText);
  footer();
}

void drawUltrasonicScreen() {
  tft.fillScreen(ILI9341_BLACK);
  header("ULTRASONIC");
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(10, 50);
  tft.print("Distance: ");
  tft.print(lastDistanceCM, 1);
  tft.println(" cm");

  tft.setCursor(10, 80);
  if (roomOccupied && personEntered) {
    tft.setTextColor(ILI9341_GREEN);
    tft.println("Room Occupied");
  } else if (roomOccupied && !personEntered) {
    tft.setTextColor(ILI9341_RED);
    tft.println("INTRUDER DETECTED");
  } else {
    tft.setTextColor(ILI9341_WHITE);
    tft.println("Room Empty");
  }
  footer();
}

void drawVisitorScreen() {
  tft.fillScreen(ILI9341_BLACK);
  header("VISITOR SENSOR");
  tft.setTextSize(2);
  tft.setCursor(10, 50);
  if (visitorDetected) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.println("Visitor Detected");
    tft.setCursor(10, 80);
    tft.println("Opening Door...");
  } else {
    tft.setTextColor(ILI9341_WHITE);
    tft.println("No Visitor");
  }
  footer();
}

void drawEnvScreen() {
  tft.fillScreen(ILI9341_BLACK);
  header("ENVIRONMENT");
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(10, 45);
  tft.print("Temp    : ");
  tft.print(isnan(temperature) ? 0 : temperature, 1);
  tft.println(" C");

  tft.setCursor(10, 70);
  tft.print("Humidity: ");
  tft.print(isnan(humidity) ? 0 : humidity, 1);
  tft.println(" %");

  tft.setCursor(10, 95);
  tft.print("CO2     : ");
  tft.print(co2ppm);
  tft.println(" ppm");

  tft.setCursor(10, 125);
  if (envWarningActive) {
    tft.setTextColor(ILI9341_RED);
    tft.println("WARNING!");
    tft.setCursor(10, 150);
    tft.println(envWarningText);
  } else {
    tft.setTextColor(ILI9341_GREEN);
    tft.println("Status: SAFE");
  }
  footer();
}

void drawStatusScreen() {
  tft.fillScreen(ILI9341_BLACK);
  header("SECURITY STATUS");
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);

  int y = 45;
  tft.setCursor(10, y);
  tft.print("RFID Door: ");
  tft.println(rfidStatusText);
  y += 22;
  tft.setCursor(10, y);
  tft.print("Room     : ");
  tft.println(roomOccupied ? "Occupied" : "Empty");
  y += 22;
  tft.setCursor(10, y);
  tft.print("Visitor  : ");
  tft.println(visitorDetected ? "Yes" : "No");
  y += 22;
  tft.setCursor(10, y);
  tft.print("Temp     : ");
  tft.print(isnan(temperature) ? 0 : temperature, 1);
  tft.println(" C");
  y += 22;
  tft.setCursor(10, y);
  tft.print("Humidity : ");
  tft.print(isnan(humidity) ? 0 : humidity, 1);
  tft.println(" %");
  y += 22;
  tft.setCursor(10, y);
  tft.print("CO2      : ");
  tft.print(co2ppm);
  tft.println(" ppm");
  y += 22;

  tft.setCursor(10, y);
  tft.print("System   : ");
  tft.setTextColor((envWarningActive || intruderAlarmActive) ? ILI9341_RED
                                                             : ILI9341_GREEN);
  tft.println((envWarningActive || intruderAlarmActive) ? "ALERT" : "SAFE");

  footer();
}

void header(const char *title) {
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_CYAN);
  tft.setCursor(10, 10);
  tft.println(title);
  tft.drawFastHLine(0, 32, 320, ILI9341_WHITE);
}

void footer() {
  tft.setTextSize(1);
  tft.setTextColor(ILI9341_DARKGREY);
  tft.setCursor(10, 220);
  tft.println("Press joystick to go Back");
}
