/*
  I2C scanner and sensor check: every 5 s it lists the devices on the I2C bus and reads each
  sensor once. How to use it and what it should show: docs/CO2_Monitor_Documentation.html,
  section 9, step 2. Libraries: section 5.3.
*/

#include <Wire.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_SHT4x.h>
#include <Adafruit_BMP5xx.h>
#include <Adafruit_VEML7700.h>
#include <Adafruit_SGP40.h>

constexpr uint8_t I2C_SDA_PIN = 23;  // J3 pin 12 (pin 1 = USB end)
constexpr uint8_t I2C_SCL_PIN = 22;  // J3 pin 11
constexpr uint32_t SCAN_INTERVAL_MS = 5000;
constexpr uint8_t FIRST_ADDRESS = 0x08;  // the others are reserved
constexpr uint8_t LAST_ADDRESS = 0x77;

constexpr uint8_t VEML7700_ADDRESS = 0x10;
constexpr uint8_t OLED_SMALL_ADDRESS = 0x3C;  // 0.96" SSD1306 (prototype)
constexpr uint8_t OLED_ADDRESS = 0x3D;        // 1.5" SSD1327 (case)
constexpr uint8_t SHT45_ADDRESS = 0x44;
constexpr uint8_t BMP580_ADDRESS_A = 0x46;  // one of the two,
constexpr uint8_t BMP580_ADDRESS_B = 0x47;  // set by its jumper
constexpr uint8_t SGP40_ADDRESS = 0x59;
constexpr uint8_t SCD41_ADDRESS = 0x62;

struct CasePart {
  const char* name;
  uint8_t address;
  uint8_t otherAddress;  // the same if there is only one
};

const CasePart CASE_PARTS[] = {
  {"VEML7700 (0x10)", VEML7700_ADDRESS, VEML7700_ADDRESS},
  {"1.5\" OLED (0x3D)", OLED_ADDRESS, OLED_ADDRESS},
  {"SHT45 (0x44)", SHT45_ADDRESS, SHT45_ADDRESS},
  {"BMP580 (0x46 or 0x47)", BMP580_ADDRESS_A, BMP580_ADDRESS_B},
  {"SGP40 (0x59)", SGP40_ADDRESS, SGP40_ADDRESS},
  {"SCD-41 (0x62)", SCD41_ADDRESS, SCD41_ADDRESS},
};

SensirionI2cScd4x scd4x;
Adafruit_SHT4x sht4;
Adafruit_BMP5xx bmp;
Adafruit_VEML7700 veml;
Adafruit_SGP40 sgp;

bool found[128];

// Cleared when a sensor drops off the bus, so it is set up again when it is back
bool veml7700Started = false;
bool sht45Started = false;
bool bmp580Started = false;
bool sgp40Started = false;
bool scd41Started = false;

// From this scan, for the SGP40
bool shtValid = false;
float shtTemperature = 25;
float shtHumidity = 50;

// ------------------------------------------------------------------- sensors

void readVeml7700() {
  if (!veml7700Started) {
    if (!veml.begin(&Wire)) {
      Serial.print(F("start failed"));
      return;
    }
    veml.setGain(VEML7700_GAIN_1);  // finer steps for dim rooms
    veml7700Started = true;
  }
  const float lux = veml.readLux(VEML_LUX_CORRECTED);  // waits 100 ms for a new one
  if (veml.readALS() == 0xFFFF) {                      // the same reading, raw
    Serial.print(F("over 3700 lux (too bright for this setting)"));
  } else {
    Serial.printf("%.1f lux", lux);
  }
}

void readSht45() {
  shtValid = false;
  if (!sht45Started) {
    if (!sht4.begin(&Wire)) {
      Serial.print(F("start failed"));
      return;
    }
    sht4.setPrecision(SHT4X_HIGH_PRECISION);
    sht4.setHeater(SHT4X_NO_HEATER);
    sht45Started = true;
  }
  sensors_event_t humidity, temperature;
  if (!sht4.getEvent(&humidity, &temperature)) {
    Serial.print(F("read failed"));
    sht45Started = false;
    return;
  }
  shtTemperature = temperature.temperature;
  shtHumidity = humidity.relative_humidity;
  shtValid = true;
  Serial.printf("%.1f C  %.1f %%RH", shtTemperature, shtHumidity);
}

void readBmp580(uint8_t address) {
  if (!bmp580Started) {
    if (!bmp.begin(address, &Wire)) {
      Serial.print(F("start failed"));
      return;
    }
    bmp580Started = true;
    delay(50);  // first measurement
  }
  if (!bmp.performReading()) {
    Serial.print(F("read failed"));
    bmp580Started = false;
    return;
  }
  Serial.printf("%.2f hPa  %.1f C", bmp.pressure, bmp.temperature);
}

void readSgp40() {
  if (!sgp40Started) {
    // With self-test
    if (!sgp.begin(&Wire)) {
      Serial.print(F("start failed or self-test FAILED"));
      return;
    }
    Serial.print(F("self-test passed, "));
    sgp40Started = true;
  }
  // 25 C and 50 %RH without the SHT45
  const uint16_t raw = sgp.measureRaw(shtTemperature, shtHumidity);
  if (raw == 0) {
    Serial.print(F("read failed"));
    sgp40Started = false;
    return;
  }
  Serial.printf("raw signal %u", raw);
  if (!shtValid) Serial.print(F(" (no SHT45 values)"));
}

void readScd41() {
  if (!scd41Started) {
    // The main sketch may have left it measuring
    scd4x.stopPeriodicMeasurement();  // waits 500 ms
    if (scd4x.startPeriodicMeasurement() != 0) {
      Serial.print(F("no answer"));
      return;
    }
    scd41Started = true;
    Serial.print(F("started, first value in the next scan"));
    return;
  }
  // A new value comes every 5 s, wait up to 1 s for it
  bool ready = false;
  for (uint8_t i = 0; i < 10 && !ready; i++) {
    if (scd4x.getDataReadyStatus(ready) != 0) break;
    if (!ready) delay(100);
  }
  if (!ready) {
    Serial.print(F("no new value"));
    return;
  }
  uint16_t co2;
  float temperature, humidity;
  if (scd4x.readMeasurement(co2, temperature, humidity) != 0) {
    Serial.print(F("read failed"));
    scd41Started = false;
    return;
  }
  Serial.printf("%u ppm  %.1f C  %.1f %%RH", co2, temperature, humidity);
}

// ---------------------------------------------------------------- the scan

const char* deviceName(uint8_t address) {
  switch (address) {
    case VEML7700_ADDRESS: return "VEML7700 light";
    case OLED_SMALL_ADDRESS: return "OLED 0.96\" (SSD1306)";
    case OLED_ADDRESS: return "OLED 1.5\" (SSD1327)";
    case SHT45_ADDRESS: return "SHT45 temperature / humidity";
    case BMP580_ADDRESS_A:
    case BMP580_ADDRESS_B: return "BMP580 air pressure";
    case SGP40_ADDRESS: return "SGP40 air quality (VOC)";
    case SCD41_ADDRESS: return "SCD-41 CO2";
    default: return "unknown device";
  }
}

void readDevice(uint8_t address) {
  switch (address) {
    case VEML7700_ADDRESS: readVeml7700(); break;
    case SHT45_ADDRESS: readSht45(); break;
    case BMP580_ADDRESS_A:
    case BMP580_ADDRESS_B: readBmp580(address); break;
    case SGP40_ADDRESS: readSgp40(); break;
    case SCD41_ADDRESS: readScd41(); break;
    default: break;  // only listed
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && millis() - start < 2000) delay(10);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  scd4x.begin(Wire, SCD41_ADDRESS);
  scd4x.wakeUp();  // in case it sleeps, an error is fine
}

void loop() {
  Serial.println(F("Scanning I2C bus (SDA = GPIO23, SCL = GPIO22) ..."));
  uint8_t count = 0;
  for (uint8_t address = FIRST_ADDRESS; address <= LAST_ADDRESS; address++) {
    Wire.beginTransmission(address);
    found[address] = Wire.endTransmission() == 0;
    if (found[address]) count++;
  }
  if (!found[VEML7700_ADDRESS]) veml7700Started = false;
  if (!found[SHT45_ADDRESS]) sht45Started = false;
  if (!found[BMP580_ADDRESS_A] && !found[BMP580_ADDRESS_B]) bmp580Started = false;
  if (!found[SGP40_ADDRESS]) sgp40Started = false;
  if (!found[SCD41_ADDRESS]) scd41Started = false;
  shtValid = false;
  shtTemperature = 25;
  shtHumidity = 50;

  // In address order, so the SHT45 comes before the SGP40
  for (uint8_t address = FIRST_ADDRESS; address <= LAST_ADDRESS; address++) {
    if (!found[address]) continue;
    Serial.printf("  0x%02X  %-29s ", address, deviceName(address));
    readDevice(address);
    Serial.println();
  }

  Serial.printf("%u device(s) found. ", count);
  uint8_t missing = 0;
  for (const CasePart& part : CASE_PARTS) {
    if (found[part.address] || found[part.otherAddress]) continue;
    Serial.print(missing == 0 ? F("Not found: ") : F(", "));
    Serial.print(part.name);
    missing++;
  }
  if (missing == 0) Serial.print(F("All 6 parts of the case are there."));
  Serial.println();
  Serial.println();
  delay(SCAN_INTERVAL_MS);
}
