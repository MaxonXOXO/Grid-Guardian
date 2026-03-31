#include <WiFi.h>
#include <ThingerESP32.h>
#include <LiquidCrystal_I2C.h>

#define USERNAME          "Smart_Grid_Guardian"
#define DEVICE_ID         "GridGuard2"
#define DEVICE_CREDENTIAL "jzbaaHrWk_oJE8xs"
#define SSID              "admin"
#define SSID_PASSWORD     "admin123"

ThingerESP32 thing(USERNAME, DEVICE_ID, DEVICE_CREDENTIAL);

// --- LCD: address 0x27, 16 cols, 2 rows ---
// If display is blank try 0x3F instead of 0x27
LiquidCrystal_I2C lcd(0x27, 16, 2);

// --- Pins ---
const int RELAY_PIN = 25;
const int ACS_R_PIN = 32;
const int ACS_Y_PIN = 33;
const int ACS_B_PIN = 34;
const int LM35_PIN  = 35;
const int FLOAT_PIN = 27;

// --- Tuning ---
const float SENSITIVITY  = 122.0;
const float EXAGGERATION = 15.0;

// --- Thresholds ---
const float OVERLOAD_A    = 3.0;
const float IMBALANCE_PCT = 40.0;
const float TEMP_WARN_C   = 60.0;
const float TEMP_CRIT_C   = 80.0;
const float OIL_LOW       = 25.0;
const float OIL_CRIT      = 15.0;

// --- Add this threshold constant near the top with the others ---
const float LIVE_THRESHOLD_A = 0.30; // below this = no load / noise, not a real reading

struct SensorCal {
  float midpointMv;
  float noiseFloorA;
};

SensorCal calR, calY, calB;

float ampR = 0, ampY = 0, ampB = 0;
float tempC = 0;
float oilLevel = 0;

// --- LCD display state machine ---
enum DisplayState {
  DISP_STATUS,
  DISP_R_PHASE,
  DISP_Y_PHASE,
  DISP_B_PHASE
};

DisplayState dispState       = DISP_STATUS;
unsigned long lastDispSwitch = 0;
unsigned long lastScroll     = 0;
int scrollPos                = 0;
String lastStatus            = "";
bool alertFlashing           = false;

// ─────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────

SensorCal calibrateSensor(int pin) {
  SensorCal cal;
  long sum = 0;
  for (int i = 0; i < 1000; i++) {
    sum += analogRead(pin);
    delayMicroseconds(500);
  }
  cal.midpointMv = (sum / 1000.0 / 4095.0) * 3300.0;

  unsigned long start = millis();
  float sumSq = 0; int samples = 0;
  while (millis() - start < 500) {
    float vMv = (analogRead(pin) / 4095.0) * 3300.0;
    float c   = (vMv - cal.midpointMv) / SENSITIVITY;
    sumSq += c * c; samples++;
    delayMicroseconds(200);
  }
  float idleRms = sqrt(sumSq / samples);
  cal.noiseFloorA = idleRms * 1.20;

  Serial.printf("  Midpoint: %.1f mV | Idle RMS: %.4f A | Dead-band: %.4f A\n",
                cal.midpointMv, idleRms, cal.noiseFloorA);
  return cal;
}

float readAC(int pin, SensorCal cal) {
  unsigned long start = millis();
  float sumSq = 0; int samples = 0;
  while (millis() - start < 100) {
    float vMv = (analogRead(pin) / 4095.0) * 3300.0;
    float c   = (vMv - cal.midpointMv) / SENSITIVITY;
    sumSq += c * c; samples++;
    delayMicroseconds(200);
  }
  float rmsA = sqrt(sumSq / samples);
  if (rmsA < cal.noiseFloorA) return 0.0;
  float result = (rmsA - cal.noiseFloorA) * EXAGGERATION;
  // Anything below live threshold is treated as 0 — noise / no load
  return (result < LIVE_THRESHOLD_A) ? 0.0 : result;
}


float fakeOil() {
  float t = millis() / 1000.0;
  return (digitalRead(FLOAT_PIN) == HIGH)
    ? 70 + 10 * sin(t * 0.3)
    : 12 + 8  * sin(t * 0.3);
}

String getSystemStatus() {
  String alerts = "";
  int severity  = 0;

  bool rLive   = ampR >= LIVE_THRESHOLD_A;
  bool yLive   = ampY >= LIVE_THRESHOLD_A;
  bool bLive   = ampB >= LIVE_THRESHOLD_A;
  bool anyLive = rLive || yLive || bLive;
  bool allDead = !anyLive;

  // All three phases dead
  if (allDead) return "Line Fault: No Power";

  // Temperature
  if      (tempC >= TEMP_CRIT_C) { alerts += "CRITICAL TEMP " + String((int)tempC) + "C! "; severity = 2; }
  else if (tempC >= TEMP_WARN_C) { alerts += "High Temp " + String((int)tempC) + "C. ";      if (severity < 1) severity = 1; }

  // Oil
  if      (oilLevel <= OIL_CRIT) { alerts += "Oil Critical! "; severity = 2; }
  else if (oilLevel <= OIL_LOW)  { alerts += "Oil Low. ";       if (severity < 1) severity = 1; }

  // Overload
  if (rLive && ampR >= OVERLOAD_A) { alerts += "Overload R! "; severity = 2; }
  if (yLive && ampY >= OVERLOAD_A) { alerts += "Overload Y! "; severity = 2; }
  if (bLive && ampB >= OVERLOAD_A) { alerts += "Overload B! "; severity = 2; }

  // Line cut (some phases live, some dead)
  if (!rLive) { alerts += "Line Cut R! "; severity = 2; }
  if (!yLive) { alerts += "Line Cut Y! "; severity = 2; }
  if (!bLive) { alerts += "Line Cut B! "; severity = 2; }

  // Phase imbalance (all three must be live)
  if (rLive && yLive && bLive) {
    float avgA   = (ampR + ampY + ampB) / 3.0;
    float maxDev = max({abs(ampR - avgA), abs(ampY - avgA), abs(ampB - avgA)});
    float pct    = (maxDev / avgA) * 100.0;
    if (pct >= IMBALANCE_PCT) {
      alerts += "Imbalance " + String((int)pct) + "%! ";
      if (severity < 1) severity = 1;
    }
  }

  if (severity == 0) {
    // All live, no faults — check if any load is actually present
    bool anyLoad = (ampR > 0.1 || ampY > 0.1 || ampB > 0.1);
    return anyLoad ? "System Healthy" : "System Healthy | No Load";
  }
  if (severity == 1) return "Warning: " + alerts;
  return "ALERT: " + alerts;
}

// ─────────────────────────────────────────
// LCD utilities
// ─────────────────────────────────────────

// Flash backlight N times on alert
void flashBacklight(int times) {
  for (int i = 0; i < times; i++) {
    lcd.noBacklight(); delay(150);
    lcd.backlight();   delay(150);
  }
}

// Print a padded 16-char line (clears trailing chars)
void lcdPrint(int row, String text) {
  while (text.length() < 16) text += " ";
  lcd.setCursor(0, row);
  lcd.print(text.substring(0, 16));
}

// Scroll long text across row — call repeatedly from loop
// Returns true when one full scroll cycle is complete
bool lcdScroll(int row, String text, int &pos) {
  // Pad so text enters and exits cleanly
  String padded = "                " + text + "                ";
  String window = padded.substring(pos, pos + 16);
  lcd.setCursor(0, row);
  lcd.print(window);
  pos++;
  if (pos >= (int)(padded.length() - 16)) {
    pos = 0;
    return true; // cycle complete
  }
  return false;
}

// ─────────────────────────────────────────
// Display state machine — called from loop
// ─────────────────────────────────────────

void updateDisplay() {
  unsigned long now = millis();

  String status = getSystemStatus();
  bool isAlert  = status.startsWith("ALERT");

  if (isAlert && status != lastStatus) {
    flashBacklight(5);
  }
  lastStatus = status;

  const unsigned long PHASE_DURATION = 3000;

  // For status screen: wait for full scroll cycle if text is long, else use fixed time
  if (dispState == DISP_STATUS) {
    lcdPrint(0, "Grid Guardian");

    if (status.length() > 16) {
      // Only advance to next screen after scroll completes one full cycle
      if (now - lastScroll >= 300) {
        lastScroll = now;
        bool cycleComplete = lcdScroll(1, status, scrollPos);
        if (cycleComplete) {
          // Scroll finished one full pass — now move to next screen
          lastDispSwitch = now;
          scrollPos      = 0;
          dispState      = DISP_R_PHASE;
          lcd.clear();
        }
      }
    } else {
      // Short text — use fixed 4 second timer
      lcdPrint(1, status);
      if (now - lastDispSwitch >= 4000) {
        lastDispSwitch = now;
        dispState      = DISP_R_PHASE;
        lcd.clear();
      }
    }
    return; // don't fall through to phase handling
  }

  // Phase screens use fixed duration
  if (now - lastDispSwitch >= PHASE_DURATION) {
    lastDispSwitch = now;
    scrollPos      = 0;

    switch (dispState) {
      case DISP_R_PHASE: dispState = DISP_Y_PHASE; break;
      case DISP_Y_PHASE: dispState = DISP_B_PHASE; break;
      case DISP_B_PHASE: dispState = DISP_STATUS;  break;
      default: break;
    }
    lcd.clear();
  }

  switch (dispState) {
    case DISP_R_PHASE: {
      lcdPrint(0, "R Phase Current");
      lcdPrint(1, ampR >= LIVE_THRESHOLD_A ? String(ampR, 2) + " A" : "-- No Load");
      break;
    }
    case DISP_Y_PHASE: {
      lcdPrint(0, "Y Phase Current");
      lcdPrint(1, ampY >= LIVE_THRESHOLD_A ? String(ampY, 2) + " A" : "-- No Load");
      break;
    }
    case DISP_B_PHASE: {
      lcdPrint(0, "B Phase Current");
      lcdPrint(1, ampB >= LIVE_THRESHOLD_A ? String(ampB, 2) + " A" : "-- No Load");
      break;
    }
    default: break;
  }
}

// ─────────────────────────────────────────
// Setup
// ─────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  pinMode(FLOAT_PIN, INPUT_PULLUP);

  // LCD boot
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcdPrint(0, "Grid Guardian");
  lcdPrint(1, "Booting up...");
  delay(1500);

  // Calibration screen
  lcd.clear();
  lcdPrint(0, "Calibrating...");
  lcdPrint(1, "Keep AC OFF!");
  delay(2000);

  lcd.clear(); lcdPrint(0, "Calibrating..."); lcdPrint(1, "R Phase");
  calR = calibrateSensor(ACS_R_PIN);

  lcd.clear(); lcdPrint(0, "Calibrating..."); lcdPrint(1, "Y Phase");
  calY = calibrateSensor(ACS_Y_PIN);

  lcd.clear(); lcdPrint(0, "Calibrating..."); lcdPrint(1, "B Phase");
  calB = calibrateSensor(ACS_B_PIN);

  lcd.clear();
  lcdPrint(0, "Grid Guardian");
  lcdPrint(1, "Online!");
  delay(1500);

  Serial.println("Calibration complete — Grid Guardian online.");

  // Thinger setup
  thing.add_wifi(SSID, SSID_PASSWORD);
  thing["master_relay"] << digitalPin(RELAY_PIN);

  thing["grid_data"] >> [](pson& out) {
    ampR     = readAC(ACS_R_PIN, calR);
    ampY     = readAC(ACS_Y_PIN, calY);
    ampB     = readAC(ACS_B_PIN, calB);
    tempC    = (analogRead(LM35_PIN) / 4095.0) * 3300.0 / 10.0;
    oilLevel = fakeOil();

    out["R_Phase"]   = ampR;
    out["Y_Phase"]   = ampY;
    out["B_Phase"]   = ampB;
    out["Temp_C"]    = tempC;
    out["Oil_Level"] = oilLevel;
  };

  thing["system_status"] >> [](pson& out) {
    out = getSystemStatus();
  };

  thing["recalibrate"] = []() {
    lcd.clear();
    lcdPrint(0, "Recalibrating");
    lcdPrint(1, "Keep AC OFF!");
    delay(1000);
    calR = calibrateSensor(ACS_R_PIN);
    calY = calibrateSensor(ACS_Y_PIN);
    calB = calibrateSensor(ACS_B_PIN);
    lcd.clear();
    lcdPrint(0, "Grid Guardian");
    lcdPrint(1, "Recal Done!");
    Serial.println("Recalibration done.");
  };

  lastDispSwitch = millis();
}

// ─────────────────────────────────────────
// Loop
// ─────────────────────────────────────────

void loop() {
  thing.handle();
  updateDisplay();
}