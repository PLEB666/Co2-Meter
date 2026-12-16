/*
  SCD-41 forced recalibration (FRC) - only if the CO2 is clearly wrong in fresh air

  When and how: docs/CO2_Monitor_Documentation.html, section 10, "FRC procedure".
  In short: upload, outdoors for 5 minutes, press the button (or send "c"), then upload
  co2_monitor again. The sensor keeps the correction. The stored history stays in the flash.
  Libraries: docs 5.3.
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1327.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_BMP5xx.h>

constexpr uint8_t I2C_SDA_PIN = 23;     // J3 pin 12 (pin 1 = USB end)
constexpr uint8_t I2C_SCL_PIN = 22;     // J3 pin 11
constexpr uint8_t BUTTON_PIN = 2;       // J1 pin 5, to GND when pressed
constexpr uint8_t LED_PIN = 18;         // J3 pin 7, the 8 mm LED (only switched off here)
constexpr uint8_t OLED_ADDRESS = 0x3D;  // as in co2_monitor
constexpr uint8_t OLED_ROTATION = 3;
constexpr uint8_t OLED_SIZE = 128;      // pixels, width and height
constexpr uint8_t OLED_CONTRAST = 255;  // full brightness for daylight

// Outdoor air (2026), docs 10
constexpr uint16_t FRC_TARGET_PPM = 425;
constexpr uint16_t SENSOR_ALTITUDE_M = 0;      // only used without a BMP580
constexpr float SCD_PRESSURE_STEP_HPA = 1.0f;  // as in co2_monitor
constexpr uint32_t BMP_INTERVAL_MS = 2000;
constexpr uint32_t MIN_RUN_TIME_MS = 5UL * 60 * 1000;  // at least 3 minutes (datasheet)
constexpr uint8_t HISTORY_SIZE = 12;                   // x 5 s = the last minute

enum class FrcResult { None, Done, Failed };

Adafruit_SSD1327 display(OLED_SIZE, OLED_SIZE, &Wire, -1);
SensirionI2cScd4x scd4x;
Adafruit_BMP5xx bmp;

bool displayFound = false;
bool bmpFound = false;
float pressureHpa = NAN;
float scdPressureHpa = NAN;  // what the SCD-41 corrects for, NAN = the altitude
uint32_t measuringSince = 0;
uint16_t co2Ppm = 0;
uint16_t history[HISTORY_SIZE];
uint8_t historyCount = 0;
uint8_t historyIndex = 0;
FrcResult lastResult = FrcResult::None;
int16_t lastCorrection = 0;
bool calibrating = false;  // about 1 s

// An interrupt also notes presses, as drawing (0.2 s) can hide a quick one (as in co2_monitor)
volatile bool buttonLow = false;
volatile uint32_t buttonLowSince = 0;  // micros()
volatile bool buttonPressSeen = false;

void onButtonChange() {
  uint32_t now = micros();
  if (digitalRead(BUTTON_PIN) == LOW) {
    buttonLow = true;
    buttonLowSince = now;
  } else if (buttonLow) {
    buttonLow = false;
    if (now - buttonLowSince >= 20000) buttonPressSeen = true;
  }
}

// Debounced, true once per press
bool buttonPressed() {
  static bool stableState = HIGH;
  static bool lastReading = HIGH;
  static uint32_t lastChange = 0;

  bool reading = digitalRead(BUTTON_PIN);
  if (reading != lastReading) {
    lastReading = reading;
    lastChange = millis();
  }
  if (millis() - lastChange > 30 && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) return true;
    buttonPressSeen = false;  // seen here
    return false;
  }
  if (stableState == HIGH && reading == HIGH && buttonPressSeen && millis() - lastChange > 30) {
    buttonPressSeen = false;
    return true;
  }
  return false;
}

// LEDs keep their colour through an upload. The RMT sends the PL9823 24 zero bits, see
// pl9823Write() in co2_monitor.
void ledsOff() {
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
  if (!rmtInit(LED_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 20000000)) {
    Serial.println(F("LED: RMT start failed on LED_PIN"));
    return;
  }
  rmt_data_t bits[24];
  for (rmt_data_t &bit : bits) {
    bit.level0 = 1;
    bit.duration0 = 7;
    bit.level1 = 0;
    bit.duration1 = 27;
  }
  rmtWrite(LED_PIN, bits, RMT_SYMBOLS_OF(bits), RMT_WAIT_FOR_EVER);
}

bool readyForFrc() {
  return millis() - measuringSince >= MIN_RUN_TIME_MS;
}

// Highest minus lowest reading of the last minute
uint16_t spreadPpm() {
  uint16_t lowest = 0xFFFF;
  uint16_t highest = 0;
  for (uint8_t i = 0; i < historyCount; i++) {
    lowest = min(lowest, history[i]);
    highest = max(highest, history[i]);
  }
  return highest - lowest;
}

// Its jumper sets the address
bool initBmp580() {
  for (uint8_t address : {0x46, 0x47}) {
    if (bmp.begin(address, &Wire)) {
      Serial.printf("BMP580 found at 0x%02X\n", address);
      return true;
    }
  }
  Serial.printf("BMP580 not found - the SCD-41 uses the altitude (%u m)\n", SENSOR_ALTITUDE_M);
  return false;
}

// Docs 6, "Air pressure for the SCD-41"
void updatePressure() {
  pressureHpa = bmp.performReading() ? bmp.pressure : NAN;
  if (isnan(pressureHpa) || pressureHpa < 700 || pressureHpa > 1200) return;
  if (!isnan(scdPressureHpa) && fabsf(pressureHpa - scdPressureHpa) < SCD_PRESSURE_STEP_HPA) return;
  uint16_t hPa = (uint16_t)lroundf(pressureHpa);
  if (scd4x.setAmbientPressureRaw(hPa) == 0) {
    scdPressureHpa = hPa;
    Serial.printf("SCD-41 corrects for %u hPa (BMP580)\n", hPa);
  }
}

void startMeasuring() {
  scd4x.startPeriodicMeasurement();
  measuringSince = millis();
  co2Ppm = 0;
  historyCount = 0;
  historyIndex = 0;
}

// ---------- Display ----------

// The built-in font is 6 x 8 pixels per character at size 1
int16_t textWidth(const char *text, uint8_t size) {
  return strlen(text) * 6 * size;
}

void printAt(const char *text, uint8_t size, int16_t x, int16_t y, uint8_t colour = SSD1327_WHITE) {
  display.setTextSize(size);
  display.setTextColor(colour);
  display.setCursor(x, y);
  display.print(text);
}

void printCentred(const char *text, uint8_t size, int16_t y, uint8_t colour = SSD1327_WHITE) {
  printAt(text, size, (OLED_SIZE - textWidth(text, size)) / 2, y, colour);
}

void printRight(const char *text, uint8_t size, int16_t y) {
  printAt(text, size, OLED_SIZE - textWidth(text, size), y);
}

// One line of the table
void printLine(int16_t y, const char *name, const char *value) {
  printAt(name, 1, 0, y);
  printRight(value, 1, y);
}

/*
  128 x 128 pixels:
    y   1  "CO2 ppm"                          "calibration"
    y  10  ------------------------------------------------
    y  20               CO2 value, large
    y  64  ------------------------------------------------
    y  69  Spread 1 min                              12 ppm
    y  80  Pressure                               983.1 hPa   (without a BMP580: Altitude 0 m)
    y  91  Target                                   425 ppm
    y 102  Last FRC                                 +12 ppm   (or "failed", "none yet")
    y 113               wait 4:32, large
           once ready: "press the button", black on a white bar
*/
void drawScreen() {
  char text[24];
  display.clearDisplay();

  printAt("CO2 ppm", 1, 0, 1);
  printRight("calibration", 1, 1);
  display.drawFastHLine(0, 10, OLED_SIZE, SSD1327_WHITE);

  if (co2Ppm > 0) {
    snprintf(text, sizeof text, "%u", co2Ppm);
    if (strlen(text) <= 4) {
      printCentred(text, 5, 20);  // 30 x 40 pixels per digit
    } else {
      printCentred(text, 4, 23);  // 5 digits, from 10000 ppm
    }
  } else {
    printCentred("measuring...", 1, 34);  // the first value comes within 5 s
  }

  display.drawFastHLine(0, 64, OLED_SIZE, SSD1327_WHITE);

  if (historyCount == HISTORY_SIZE) {
    snprintf(text, sizeof text, "%u ppm", spreadPpm());
  } else {
    strcpy(text, "--");
  }
  printLine(69, "Spread 1 min", text);

  if (!bmpFound) {
    snprintf(text, sizeof text, "%u m", SENSOR_ALTITUDE_M);
    printLine(80, "Altitude", text);
  } else {
    if (isnan(pressureHpa)) {
      strcpy(text, "--");
    } else {
      snprintf(text, sizeof text, "%.1f hPa", pressureHpa);
    }
    printLine(80, "Pressure", text);  // a longer name would run into "1013.2 hPa"
  }

  snprintf(text, sizeof text, "%u ppm", FRC_TARGET_PPM);
  printLine(91, "Target", text);

  if (lastResult == FrcResult::Done) {
    snprintf(text, sizeof text, "%+d ppm", lastCorrection);
  } else if (lastResult == FrcResult::Failed) {
    strcpy(text, "failed");  // wait for the countdown, then press again
  } else {
    strcpy(text, "none yet");
  }
  printLine(102, "Last FRC", text);

  // Countdown, or a white bar when it is ready
  if (calibrating) {
    printCentred("calibrating", 1, 117);
  } else if (readyForFrc()) {
    display.fillRect(0, 112, OLED_SIZE, 16, SSD1327_WHITE);
    printCentred("press the button", 1, 116, SSD1327_BLACK);
  } else {
    uint32_t secondsLeft = (MIN_RUN_TIME_MS - (millis() - measuringSince) + 999) / 1000;
    snprintf(text, sizeof text, "wait %u:%02u", (unsigned)(secondsLeft / 60), (unsigned)(secondsLeft % 60));
    printCentred(text, 2, 113);
  }

  display.display();
}

// For errors at the start
void drawMessage(const char *line1, const char *line2) {
  display.clearDisplay();
  printCentred(line1, 1, 52);
  printCentred(line2, 1, 66);
  display.display();
}

void performFrc() {
  Serial.printf("Running forced recalibration to %u ppm ...\n", FRC_TARGET_PPM);
  calibrating = true;
  if (displayFound) drawScreen();
  scd4x.stopPeriodicMeasurement();  // waits 500 ms
  uint16_t correction = 0xFFFF;
  int16_t error = scd4x.performForcedRecalibration(FRC_TARGET_PPM, correction);
  if (error != 0 || correction == 0xFFFF) {
    lastResult = FrcResult::Failed;
    Serial.println(F("FRC FAILED - let the sensor run longer and try again"));
  } else {
    lastResult = FrcResult::Done;
    lastCorrection = (int16_t)((int32_t)correction - 0x8000);
    Serial.printf("FRC done, correction %+d ppm. It is stored in the sensor automatically.\n", lastCorrection);
  }
  calibrating = false;
  startMeasuring();
}

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && millis() - start < 2000) delay(10);
  Serial.println(F("\nSCD-41 forced recalibration tool"));

  ledsOff();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonChange, CHANGE);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  displayFound = display.begin(OLED_ADDRESS);
  if (displayFound) {
    display.setRotation(OLED_ROTATION);
    display.setTextWrap(false);  // or text that ends at the right edge would wrap
    display.setContrast(OLED_CONTRAST);
    drawMessage("FRC calibration", "starting...");
  } else {
    Serial.println(F("Display not found - check wiring and OLED_ADDRESS"));
  }

  scd4x.begin(Wire, SCD41_I2C_ADDR_62);
  scd4x.wakeUp();  // an error is fine: it was not asleep
  scd4x.stopPeriodicMeasurement();
  scd4x.reinit();

  uint64_t serialNumber = 0;
  if (scd4x.getSerialNumber(serialNumber) != 0) {
    Serial.println(F("SCD-41 not found - check wiring"));
    if (displayFound) drawMessage("SCD-41 not found", "check the wiring");
    while (true) delay(1000);
  }

  uint16_t ascEnabled = 0;
  scd4x.getAutomaticSelfCalibrationEnabled(ascEnabled);
  Serial.printf("ASC is %s\n", ascEnabled ? "enabled" : "disabled");
  scd4x.setSensorAltitude(SENSOR_ALTITUDE_M);
  bmpFound = initBmp580();
  if (bmpFound) updatePressure();  // replaces the altitude

  startMeasuring();
  Serial.printf("Put the sensor in fresh outdoor air. After 5 minutes press the button "
                "or send 'c' to calibrate to %u ppm.\n", FRC_TARGET_PPM);
}

void loop() {
  static uint32_t lastPoll = 0;
  static uint32_t lastDraw = 0;
  static uint32_t lastBmpRead = 0;

  if (bmpFound && millis() - lastBmpRead >= BMP_INTERVAL_MS) {
    lastBmpRead = millis();
    updatePressure();
  }

  if (millis() - lastPoll >= 1000) {
    lastPoll = millis();
    bool dataReady = false;
    uint16_t co2 = 0;
    float temperature = 0;
    float humidity = 0;
    if (scd4x.getDataReadyStatus(dataReady) == 0 && dataReady &&
        scd4x.readMeasurement(co2, temperature, humidity) == 0 && co2 != 0) {
      co2Ppm = co2;
      history[historyIndex] = co2;
      historyIndex = (historyIndex + 1) % HISTORY_SIZE;
      if (historyCount < HISTORY_SIZE) historyCount++;

      Serial.printf("t=%4lus  CO2 %u ppm", (millis() - measuringSince) / 1000, co2Ppm);
      if (historyCount == HISTORY_SIZE) Serial.printf("  spread(1 min) %u ppm", spreadPpm());
      if (!isnan(pressureHpa)) Serial.printf("  %.1f hPa", pressureHpa);
      Serial.println();
    }
  }

  bool trigger = buttonPressed();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' || c == 'C') trigger = true;
  }
  if (trigger) {
    if (readyForFrc()) {
      performFrc();
    } else {
      Serial.println(F("Not yet - the sensor has to run for 5 minutes first"));
    }
  }

  if (displayFound && millis() - lastDraw >= 1000) {
    lastDraw = millis();
    drawScreen();
  }
}
