/*
  Barrel Smoker Controller - ESP32
  - 1.54" 240x240 ST7789
  - Pit Boss PT1000 pit probe (GPIO36, 1k pull-up to 3.3V)
  - 2x Pit Boss PT1000 meat probes (resistance table, 1k pull-up to 3.3V)
  - ULN2003 stepper
  - PWM fan + damper
  - Rotary encoder + button (F/C toggle)
  - BLE support
*/

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <AccelStepper.h>
#include <ESP32Encoder.h>

// -------------------- PINS --------------------
#define TFT_CS        5
#define TFT_DC        2
#define TFT_RST      4
#define TFT_BL        15

#define PIT_PIN      36   // PT1000 pit probe (input-only ADC pin, VP)

#define FAN_PIN      25

#define IN1          26
#define IN2          27
#define IN3          14
#define IN4          21

#define HOME_SWITCH  13

#define MEAT1_PIN    34
#define MEAT2_PIN    35

#define ENC_A        32
#define ENC_B        33
#define ENC_SW        22

// -------------------- BLE UUIDs --------------------
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_PIT_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a1"
#define CHAR_M1_UUID        "beb5483e-36e1-4688-b7f5-ea07361b26a2"
#define CHAR_M2_UUID        "beb5483e-36e1-4688-b7f5-ea07361b26a3"
#define CHAR_SET_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a4"
#define CHAR_FAN_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a5"   // notify: fan percent, e.g. "37"
#define CHAR_GATE_UUID     "beb5483e-36e1-4688-b7f5-ea07361b26a6"   // notify: "OPEN" or "CLOSED"

// -------------------- OBJECTS --------------------
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
AccelStepper stepper(AccelStepper::HALF4WIRE, IN1, IN3, IN2, IN4);
ESP32Encoder encoder;

BLEServer* pServer = nullptr;
BLECharacteristic* pPitChar = nullptr;
BLECharacteristic* pM1Char  = nullptr;
BLECharacteristic* pM2Char  = nullptr;
BLECharacteristic* pSetChar = nullptr;
BLECharacteristic* pFanChar = nullptr;
BLECharacteristic* pGateChar = nullptr;
bool deviceConnected = false;

// -------------------- CONFIG --------------------
const float STEPS_PER_REV  = 2048.0;
const float OPEN_ANGLE_DEG = 90.0;
const long  OPEN_STEPS    = (long)(STEPS_PER_REV * OPEN_ANGLE_DEG / 360.0);

// Screen rotation: 0, 1, 2 or 3 (90 degree steps; the display cannot do 45).
// It was 2 (upside down 180). Try 1, and if it is the wrong way use 3.
const int SCREEN_ROTATION = 3;

// Rotary encoder direction: set to false to flip it back
const bool ENCODER_REVERSE = true;

// Pit probe calibration offset (F), added to the pit reading only
const float PIT_OFFSET_F = -42.0;

// Stepper speeds (steps per second). Lower these if the motor stalls.
const float STEPPER_MAX_SPEED  = 250.0;
const float STEPPER_ACCEL      = 80.0;
const float STEPPER_HOME_SPEED = 200.0;

// Fan scaling (all temperatures in F, relative to the setpoint)
const float FAN_SLOW_BAND      = 20.0;  // full speed until the pit is this far below setpoint, then slow down
const float FAN_AT_SET_PCT     = 15.0;  // fan speed (percent) when the pit reaches the setpoint
const float FAN_SHUTOFF_ABOVE  = 10.0;  // fan off and gate closed this far ABOVE setpoint
const float GATE_REOPEN_ABOVE  = 5.0;   // gate reopens once the pit falls back below setpoint + this
const int   FAN_MAX_PWM        = 255;

// -------------------- STATE --------------------
float setTemp    = 225.0;    // stored in F
float pitTemp    = 0;
float meat1Temp  = 0;
float meat2Temp  = 0;
bool  damperOpen = false;
bool  homed      = false;
int  currentFanPwm = 0;
String fanStatus = "OFF";

bool useCelsius = false;

// Button debounce
bool lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;

unsigned long lastTempRead = 0;
const unsigned long TEMP_INTERVAL = 1000;

// Display tracking
float lastPit = -999, lastSet = -999, lastM1 = -999, lastM2 = -999;
bool lastDamper = true;
bool lastConnected = false;
String lastFan = "";
bool forceRedraw = true;

// Meat probe display smoothing: only update the shown value when the real
// reading has moved at least DISPLAY_STEP_F away from what is on screen.
const float DISPLAY_STEP_F = 5.0;
float shownPit = -999, shownM1 = -999, shownM2 = -999;

float stabilize(float shown, float actual) {
  if (actual < -100) return actual;               // probe error: show "---" right away
  if (shown < -100)  return actual;               // first good reading
  if (fabs(actual - shown) >= DISPLAY_STEP_F) return actual;
  return shown;                                   // within the dead band: hold
}

// -------------------- BLE Callbacks --------------------
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) { deviceConnected = true; Serial.println("BLE connected"); }
  void onDisconnect(BLEServer* s) {
    deviceConnected = false;
    Serial.println("BLE disconnected");
    delay(300);
    s->startAdvertising();
  }
};

class SetpointCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) {
    String v = c->getValue().c_str();
    v.trim();
    float n = v.toFloat();
    if (n >= 100.0 && n <= 400.0) {
      setTemp = n;
      Serial.printf("Setpoint from app: %.0f F\n", setTemp);
    }
  }
};

// -------------------- HELPERS --------------------
float toDisplay(float tempF) {
  if (tempF < -100) return tempF;
  return useCelsius ? (tempF - 32.0) * 5.0 / 9.0 : tempF;
}

const char* unitSymbol() {
  return useCelsius ? " C" : " F";
}

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);
  Serial.println("\nSmoker Controller starting...");

  pinMode(FAN_PIN, OUTPUT);
  pinMode(HOME_SWITCH, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  stepper.setMaxSpeed(STEPPER_MAX_SPEED);
  stepper.setAcceleration(STEPPER_ACCEL);

  encoder.attachHalfQuad(ENC_A, ENC_B);
  encoder.setCount(0);

  // Display
  tft.init(240, 240);
  tft.setRotation(SCREEN_ROTATION);
  tft.invertDisplay(true);
  tft.fillScreen(ST77XX_BLACK);

  // Splash
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(3);
  tft.setCursor(45, 90);
  tft.print("SMOKER");
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(50, 140);
  tft.print("Controller");
  delay(1500);

  drawStaticLabels();

  // BLE
  BLEDevice::init("Smoker-Controller");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(BLEUUID(SERVICE_UUID), 30, 0);   // 30 handles: six characteristics

  pPitChar = pService->createCharacteristic(CHAR_PIT_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pM1Char  = pService->createCharacteristic(CHAR_M1_UUID,  BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pM2Char  = pService->createCharacteristic(CHAR_M2_UUID,  BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pSetChar = pService->createCharacteristic(CHAR_SET_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  pFanChar = pService->createCharacteristic(CHAR_FAN_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pGateChar = pService->createCharacteristic(CHAR_GATE_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);

  pPitChar->addDescriptor(new BLE2902());
  pM1Char->addDescriptor(new BLE2902());
  pM2Char->addDescriptor(new BLE2902());
  pFanChar->addDescriptor(new BLE2902());
  pGateChar->addDescriptor(new BLE2902());

  pSetChar->setCallbacks(new SetpointCallbacks());
  pSetChar->setValue(String((int)setTemp).c_str());

  pService->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE advertising started");

  homeDamper();
}

// -------------------- LOOP --------------------
void loop() {
  // Encoder rotation
  static long lastEnc = 0;
  long newEnc = encoder.getCount();
  if (newEnc != lastEnc) {
    int delta = (newEnc - lastEnc) / 2;
    if (ENCODER_REVERSE) delta = -delta;
    if (delta != 0) {
      setTemp = constrain(setTemp + delta * 5.0, 100.0, 400.0);
      lastEnc = newEnc;
      if (pSetChar) pSetChar->setValue(String((int)setTemp).c_str());
    }
  }

  // Encoder button (F / C toggle)
  bool reading = digitalRead(ENC_SW);
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (reading == LOW && lastButtonState == HIGH) {
      useCelsius = !useCelsius;
      forceRedraw = true;
      Serial.println(useCelsius ? "Switched to Celsius" : "Switched to Fahrenheit");
    }
  }
  lastButtonState = reading;

  // Temperature & control
  if (millis() - lastTempRead >= TEMP_INTERVAL) {
    lastTempRead = millis();

    pitTemp = readThermistorF(PIT_PIN);
    if (pitTemp > -100) pitTemp += PIT_OFFSET_F;      // calibration offset (valid readings only)

    meat1Temp = readThermistorF(MEAT1_PIN);
    meat2Temp = readThermistorF(MEAT2_PIN);

    Serial.printf("PIT mv=%u temp=%.1f F | M1 mv=%u temp=%.1f F | M2 mv=%u temp=%.1f F\n",
                  analogReadMilliVolts(PIT_PIN), pitTemp,
                  analogReadMilliVolts(MEAT1_PIN), meat1Temp,
                  analogReadMilliVolts(MEAT2_PIN), meat2Temp);

    controlLoop();
    updateDisplay();
    notifyBLE();
  }

  stepper.run();
}

// -------------------- CONTROL --------------------
void controlLoop() {
  // Fail-safe: bad pit reading -> fan off and gate closed
  if (pitTemp < 0) {
    analogWrite(FAN_PIN, 0);
    currentFanPwm = 0;
    fanStatus = "OFF";
    closeDamper();
    return;
  }

  float error = setTemp - pitTemp;       // positive = pit is below setpoint

  // Gate: close this far above setpoint, reopen with a little hysteresis
  if (error <= -FAN_SHUTOFF_ABOVE)       closeDamper();
  else if (error > -GATE_REOPEN_ABOVE)   openDamper();

  if (!damperOpen || error <= -FAN_SHUTOFF_ABOVE) {
    analogWrite(FAN_PIN, 0);
    currentFanPwm = 0;
    fanStatus = "OFF";
    return;
  }

  // Fan speed as a percentage:
  //   error >= FAN_SLOW_BAND      -> 100%
  //   0 < error < FAN_SLOW_BAND   -> scales from FAN_AT_SET_PCT up to 100%
  //   at/above setpoint (up to +FAN_SHUTOFF_ABOVE) -> FAN_AT_SET_PCT
  float pct;
  if (error >= FAN_SLOW_BAND)  pct = 100.0;
  else if (error <= 0.0)       pct = FAN_AT_SET_PCT;
  else                         pct = FAN_AT_SET_PCT + (100.0 - FAN_AT_SET_PCT) * (error / FAN_SLOW_BAND);

  currentFanPwm = constrain((int)(pct * FAN_MAX_PWM / 100.0 + 0.5), 0, 255);
  analogWrite(FAN_PIN, currentFanPwm);
  fanStatus = currentFanPwm > 0 ? "ON" : "OFF";
}

// -------------------- DAMPER --------------------
void homeDamper() {
  Serial.println("Homing...");
  tft.setTextColor(ST77XX_YELLOW);
  tft.setTextSize(2);
  tft.setCursor(60, 110);
  tft.print("Homing...");

  stepper.setSpeed(-STEPPER_HOME_SPEED);
  unsigned long t0 = millis();
  while (digitalRead(HOME_SWITCH) == HIGH && millis() - t0 < 15000) {
    stepper.runSpeed();
  }
  stepper.setCurrentPosition(0);
  damperOpen = false;
  homed = true;
  Serial.println("Homed");
  drawStaticLabels();
  forceRedraw = true;
}

void openDamper()  { if (homed && !damperOpen) { stepper.moveTo(OPEN_STEPS); damperOpen = true;  } }
void closeDamper() { if (homed &&  damperOpen) { stepper.moveTo(0);          damperOpen = false; } }

// -------------------- BLE --------------------
void notifyBLE() {
  if (!deviceConnected) return;

  auto send = [](BLECharacteristic* ch, float v) {
    if (v < -100) ch->setValue("nan");
    else {
      char buf[10];
      snprintf(buf, sizeof(buf), "%.1f", v);
      ch->setValue(buf);
    }
    ch->notify();
  };

  send(pPitChar, pitTemp);
  send(pM1Char, meat1Temp);
  send(pM2Char, meat2Temp);
  char fanBuf[8];
  snprintf(fanBuf, sizeof(fanBuf), "%d", (int)(currentFanPwm * 100.0 / 255.0 + 0.5));   // fan percent
  pFanChar->setValue(fanBuf);
  pFanChar->notify();
  pGateChar->setValue(damperOpen ? "OPEN" : "CLOSED");
  pGateChar->notify();
  pSetChar->setValue(String((int)setTemp).c_str());
}

// -------------------- DISPLAY --------------------
void drawStaticLabels() {
  tft.fillScreen(ST77XX_BLACK);

  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(95, 12);
  tft.print("PIT");

  tft.setTextColor(ST77XX_ORANGE);
  tft.setTextSize(2);
  tft.setCursor(25, 150);
  tft.print("MEAT 1");

  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(2);
  tft.setCursor(145, 150);
  tft.print("MEAT 2");

  tft.drawFastHLine(20, 135, 200, 0x7BEF);
}

// Bluetooth rune, about 12 x 20 pixels, top-left corner at (x, y)
void drawBtIcon(int x, int y, uint16_t color) {
  tft.drawLine(x + 6, y,      x + 6,  y + 19, color);   // vertical stem
  tft.drawLine(x + 6, y,      x + 11, y + 5,  color);   // upper right
  tft.drawLine(x + 11, y + 5, x + 1,  y + 14, color);   // down to lower left
  tft.drawLine(x + 6, y + 19, x + 11, y + 14, color);   // lower right
  tft.drawLine(x + 11, y + 14, x + 1, y + 5,  color);   // up to upper left
  // thicken slightly
  tft.drawLine(x + 7, y,      x + 7,  y + 19, color);
}

void updateDisplay() {
  shownPit = stabilize(shownPit, pitTemp);
  shownM1 = stabilize(shownM1, meat1Temp);
  shownM2 = stabilize(shownM2, meat2Temp);

  bool needUpdate = forceRedraw ||
                    (shownPit != lastPit) || (setTemp != lastSet) ||
                    (shownM1 != lastM1) || (shownM2 != lastM2) ||
                    (damperOpen != lastDamper) || (deviceConnected != lastConnected) || (fanStatus != lastFan);

  if (!needUpdate) return;
  forceRedraw = false;

  // PIT
  tft.fillRect(20, 40, 200, 55, ST77XX_BLACK);
  if (shownPit > 0) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(5);
    tft.setCursor(35, 45);
    tft.print((int)toDisplay(shownPit));
    tft.setTextSize(3);
    tft.print(unitSymbol());
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.setTextSize(4);
    tft.setCursor(80, 50);
    tft.print("---");
  }
  lastPit = shownPit;

  // Target
  tft.fillRect(10, 98, 220, 32, ST77XX_BLACK);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setTextSize(3);                 // was 2 (50% larger)
  tft.setCursor(30, 103);
  tft.print("Set: ");
  tft.print((int)toDisplay(setTemp));
  tft.print(unitSymbol());
  lastSet = setTemp;

  // Meat 1
  tft.fillRect(20, 175, 95, 35, ST77XX_BLACK);
  if (shownM1 > 0) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(3);
    tft.setCursor(30, 180);
    tft.print((int)toDisplay(shownM1));
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.setTextSize(3);
    tft.setCursor(35, 180);
    tft.print("---");
  }
  lastM1 = shownM1;

  // Meat 2
  tft.fillRect(140, 175, 95, 35, ST77XX_BLACK);
  if (shownM2 > 0) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(3);
    tft.setCursor(155, 180);
    tft.print((int)toDisplay(shownM2));
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.setTextSize(3);
    tft.setCursor(160, 180);
    tft.print("---");
  }
  lastM2 = shownM2;

  // Status bar
  tft.fillRect(0, 220, 240, 20, ST77XX_BLACK);
  tft.setTextColor(0xC618);
  tft.setTextSize(1);
  tft.setCursor(10, 225);
  tft.print(damperOpen ? "OPEN" : "CLOSED");
  tft.print("  Fan:");
  tft.print(fanStatus);
  tft.print(useCelsius ? "  [C]" : "  [F]");

  // Bluetooth connected icon (top right corner)
  tft.fillRect(205, 2, 30, 28, ST77XX_BLACK);
  if (deviceConnected) drawBtIcon(215, 6, 0x041F);
  lastConnected = deviceConnected;

  lastDamper = damperOpen;
  lastFan = fanStatus;
}


// -------------------- PT1000 MEAT PROBES (resistance table) --------------------
// Wiring: 3.3V -> 1k resistor -> GPIO34/35 -> probe -> GND, plus 0.1uF from GPIO to GND
const float PULLUP_R      = 1000.0;  // measure your resistor and enter the real value
const float SUPPLY_MV     = 3300.0;  // measure your 3.3V rail and enter the real value
const float MEAT_OFFSET_F = 0.0;     // trim after an ice-water check

// PT1000 table (degC, ohms), every 10 C; linear interpolation between rows
struct RtdPoint { int tC; float ohms; };
const RtdPoint RTD_TABLE[] = {
  {-70, 723.3},
  {-60, 763.3},
  {-50, 803.1},
  {-40, 842.7},
  {-30, 882.2},
  {-20, 921.6},
  {-10, 960.9},
  {0, 1000.0},
  {10, 1039.0},
  {20, 1077.9},
  {30, 1116.7},
  {40, 1155.4},
  {50, 1194.0},
  {60, 1232.4},
  {70, 1270.8},
  {80, 1309.0},
  {90, 1347.1},
  {100, 1385.1},
  {110, 1422.9},
  {120, 1460.7},
  {130, 1498.3},
  {140, 1535.8},
  {150, 1573.3},
  {160, 1610.5},
  {170, 1647.7},
  {180, 1684.8},
  {190, 1721.7},
  {200, 1758.6},
  {210, 1795.3},
  {220, 1831.9},
  {230, 1868.4},
  {240, 1904.7},
  {250, 1941.0},
  {260, 1977.1},
  {270, 2013.1},
  {280, 2049.0},
  {290, 2084.8},
  {300, 2120.5}
};
const int RTD_N = sizeof(RTD_TABLE) / sizeof(RTD_TABLE[0]);

float readThermistorF(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  float mv = sum / 16.0;
  if (mv < 50 || mv > SUPPLY_MV - 50) return -999.0;   // open or shorted probe

  float R = PULLUP_R * mv / (SUPPLY_MV - mv);           // probe resistance (ohms)

  // Out of table range -> invalid
  if (R < RTD_TABLE[0].ohms || R > RTD_TABLE[RTD_N - 1].ohms) return -999.0;

  // Table runs cold (low R) to hot (high R)
  float c = RTD_TABLE[RTD_N - 1].tC;
  for (int i = 0; i < RTD_N - 1; i++) {
    float r1 = RTD_TABLE[i].ohms, r2 = RTD_TABLE[i + 1].ohms;
    if (R >= r1 && R <= r2) {
      float f = (R - r1) / (r2 - r1);
      c = RTD_TABLE[i].tC + f * (RTD_TABLE[i + 1].tC - RTD_TABLE[i].tC);
      break;
    }
  }
  return c * 9.0 / 5.0 + 32.0 + MEAT_OFFSET_F;
}
