/*
  CO2 Monitor - case version

  Waveshare ESP32-C6-DEV-KIT-N16 with SCD-41 (CO2), SHT45 (temperature, humidity), BMP580
  (air pressure), SGP40 (VOC index), VEML7700 (light), 1.5" OLED (SSD1327), 8 mm LED
  (PL9823-F8), button and speaker.

  How it works is explained in docs/CO2_Monitor_Documentation.html (or .pdf). "docs 6" in a
  comment means section 6 there:
    docs 3   pins and wiring
    docs 5   libraries, board settings, Wi-Fi name and password (secrets.h)
    docs 6   what this sketch does and what its settings mean
    docs 7   history in the flash (history.h) and the Serial Monitor commands
    docs 8   web page (web.h)
    docs 10  CO2 calibration
*/

#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1327.h>
#include <Adafruit_SHT4x.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_BMP5xx.h>
#include <Adafruit_VEML7700.h>
#include <Adafruit_SGP40.h>  // with Sensirion's VOC index algorithm
#include "history.h"
#include "web.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "secrets.h is missing: copy secrets_example.h to secrets.h and enter your Wi-Fi name and password"
#endif

// ---------- Pins (docs 3) ----------
constexpr uint8_t I2C_SDA_PIN = 23;       // J3 pin 12 (pin 1 = USB end)
constexpr uint8_t I2C_SCL_PIN = 22;       // J3 pin 11
constexpr uint8_t BUTTON_PIN = 2;         // J1 pin 5, to GND when pressed
constexpr uint8_t LED_PIN = 18;           // J3 pin 7, DIN of the 8 mm LED
constexpr uint8_t SPEAKER_PIN = 3;        // J1 pin 4, SIG of the speaker
constexpr int8_t SPEAKER_POWER_PIN = 11;  // J1 pin 6, speaker's power switch, high = on; -1 = none

// ---------- Settings ----------
// What each one does: docs 6, "Settings at the top of the sketch". *_MS = milliseconds.

// ---------- Display ----------
constexpr uint8_t OLED_ADDRESS = 0x3D;  // 0x3C if the A0 jumper on its back is closed
constexpr uint8_t OLED_ROTATION = 3;    // quarter turns clockwise, 3 = as in the case
constexpr uint8_t OLED_SIZE = 128;      // pixels, width and height
// On time after a press, on a new monitor: one of DISPLAY_TIMES_S (web.h)
constexpr uint32_t DISPLAY_ON_TIME_MS = 30000;
// A lambda, because the Arduino IDE would put its function list in front of a function here,
// before the types it needs
constexpr auto isDisplayTime = [](uint32_t seconds) {
  for (uint8_t s : DISPLAY_TIMES_S) {
    if (s == seconds) return true;
  }
  return false;
};
static_assert(isDisplayTime(DISPLAY_ON_TIME_MS / 1000) && DISPLAY_ON_TIME_MS % 1000 == 0,
              "DISPLAY_ON_TIME_MS must be one of DISPLAY_TIMES_S (in web.h), in whole seconds");
constexpr uint32_t DISPLAY_REDRAW_MS = 1000;  // shortest time between two redraws
constexpr uint32_t DISPLAY_FADE_IN_MS = 500;
constexpr bool SCREEN_SLIDE = true;  // a short press slides the other screen in

// ---------- Sensors ----------
// Docs 6, "Air pressure for the SCD-41"
constexpr float SCD_PRESSURE_STEP_HPA = 1.0f;  // sent again when it has moved by this much
constexpr uint16_t SENSOR_ALTITUDE_M = 0;      // metres above sea level, only used without a BMP580
constexpr uint16_t ASC_TARGET_PPM = 425;       // self-calibration: fresh outdoor air (docs 10)
// The case is warmer than the room (docs 6, "Temperature and humidity in the case"): this much is
// taken off the SHT45's temperature, and its humidity is worked out for air this much cooler.
// Two values, because each was matched to the room on its own. 0 = the SHT45's own value.
constexpr float SHT_TEMPERATURE_OFFSET_C = 3.0f;
constexpr float SHT_HUMIDITY_OFFSET_C = 2.0f;
constexpr uint32_t WARMUP_TIME_MS = 120000;  // nothing is shown, printed or saved before
constexpr uint32_t SHT_INTERVAL_MS = 2000;
constexpr uint32_t SCD_POLL_INTERVAL_MS = 1000;
constexpr uint32_t BMP_INTERVAL_MS = 2000;
constexpr uint32_t VEML_INTERVAL_MS = 1000;
constexpr uint32_t SGP_INTERVAL_MS = 1000;  // the VOC algorithm needs exactly 1 s
constexpr uint32_t SGP_MEASURE_MS = 30;     // longest time for one reading
// The VOC algorithm's learned state, saved for a restart (docs 6, "VOC index"), in seconds
constexpr uint32_t VOC_LEARNING_S = 3 * 3600;
constexpr uint32_t VOC_STATE_SAVE_S = 300;
constexpr uint32_t VOC_STATE_MAX_AGE_S = 600;
constexpr uint32_t VOC_CLOCK_WAIT_MS = 60000;  // longest wait for the time, to check the state's age

constexpr uint8_t BMP580_ADDRESS_A = 0x46;  // one of the two,
constexpr uint8_t BMP580_ADDRESS_B = 0x47;  // set by its jumper
constexpr uint8_t SGP40_ADDRESS = 0x59;

// Where each rating ends: CO2 in ppm (docs 6, "CO2 rating") and VOC index, 100 = the room's
// usual air (docs 6, "VOC index")
constexpr uint16_t CO2_GOOD_BELOW = 600;
constexpr uint16_t CO2_OK_BELOW = 1000;
constexpr uint16_t CO2_VENTILATE_BELOW = 1500;

constexpr uint16_t VOC_GOOD_BELOW = 150;
constexpr uint16_t VOC_OK_BELOW = 250;
constexpr uint16_t VOC_VENTILATE_BELOW = 400;

constexpr uint16_t CO2_LIMITS[3] = {CO2_GOOD_BELOW, CO2_OK_BELOW, CO2_VENTILATE_BELOW};
constexpr uint16_t VOC_LIMITS[3] = {VOC_GOOD_BELOW, VOC_OK_BELOW, VOC_VENTILATE_BELOW};

// ---------- LED ----------
// Docs 6, "CO2 rating", "VOC index" (breathing) and "Fading" (dithering)
constexpr bool LED_SHOWS_VOC = false;  // true = colour of the worse of CO2 and VOC index
constexpr uint16_t LED_BREATH_FROM_VOC = VOC_OK_BELOW;  // breathes from this VOC index on, 0 = never
constexpr uint16_t LED_BREATH_FROM_CO2 = 2000;  // and from this CO2 value on (ppm), 0 = never
constexpr uint32_t LED_BREATH_TIME_MS = 3000;  // one breath
constexpr float LED_BREATH_DEPTH = 40;  // how far a breath dims, in % steps of the brightness
constexpr uint32_t LED_BREATH_HOLD_MS = 60000;  // goes on this long below both limits
constexpr bool LED_DITHER = true;  // flicks between two steps to show levels in between
constexpr uint8_t LED_STILL_DITHER_STEPS = 8;  // rounds a still light to 1/8 steps, so it doesn't flicker
constexpr uint32_t LED_FRAME_MS = 3;  // a new LED value this often while the light moves
static_assert(LED_FRAME_MS >= 1, "LED_FRAME_MS must be at least 1 ms");
constexpr bool BOARD_LED_TOO = false;  // the board's own LED (GPIO8) shows the colour too

struct LedColour {
  uint8_t r, g, b;
};
// One for each rating, at full brightness
constexpr LedColour LED_COLOURS[4] = {
    {0, 255, 0},    // dark green (GOOD)
    {100, 255, 0},  // light green (OK): yellowish green
    {255, 60, 0},   // orange (VENTILATE)
    {255, 0, 0},    // red (BAD AIR)
};
// Where each colour is pure, blended in between. Move these with the limits.
constexpr uint16_t CO2_COLOUR_AT[4] = {500, 800, 1250, 1750};  // 400-600, 600-1000, 1000-1500, 1500-2000
constexpr uint16_t VOC_COLOUR_AT[4] = {125, 200, 325, 450};    // 100-150, 150-250, 250-400, 400-500

// ---------- Brightness (docs 6, "Brightness") ----------
// Room light (lux) for 0 % and for 100 % on Auto
constexpr float LUX_DARK = 1;      // a dark room
constexpr float LUX_BRIGHT = 400;  // a bright room
// Display (contrast, 0-255) and LED (1-255) at 0 % and at 100 %
constexpr uint8_t OLED_BRIGHTNESS_MIN = 6;
constexpr uint8_t OLED_BRIGHTNESS_MAX = 255;
constexpr uint8_t LED_BRIGHTNESS_MIN = 1;
constexpr uint8_t LED_BRIGHTNESS_MAX = 25;
constexpr float AUTO_BRIGHTNESS_SPEED = 0.3;         // share of the way to the new light per reading
constexpr uint8_t BRIGHTNESS_START = 50;             // %, before the first or without a light reading
constexpr uint32_t BRIGHTNESS_SAVE_DELAY_MS = 3000;  // saved this long after the last change

// ---------- Fading (docs 6, "Fading") ----------
constexpr uint32_t FADE_TIME_MS = 1000;  // every change of the light, 0 = no fading
constexpr float LED_FADE_EASE = 2;       // the LED comes on from true dark; higher = later, 0 = off

// ---------- Sleep mode (docs 6, "Sleep mode") ----------
constexpr uint32_t LONG_PRESS_MS = 2000;     // hold the button this long to switch it
constexpr uint32_t SLEEP_MESSAGE_MS = 2500;  // the big moon or sun

// ---------- Speaker (docs 3 and docs 6, "Sound and the CO2 alarm") ----------
constexpr uint16_t ALARM_FROM_PPM = 1250;                          // the alarm's first step, 0 = no alarm
constexpr uint16_t ALARM_STEP_PPM = 250;                           // each next step is this much higher
constexpr uint8_t ALARM_STEPS = 4;                                 // step n beeps n times
constexpr uint8_t ALARM_REPEAT_MIN[ALARM_STEPS] = {15, 12, 8, 5};  // minutes, for each step
constexpr uint16_t ALARM_HYSTERESIS_PPM = 100;                     // a step ends this much below its start
static_assert(ALARM_STEPS >= 1 && ALARM_HYSTERESIS_PPM < ALARM_STEP_PPM && ALARM_HYSTERESIS_PPM <= ALARM_FROM_PPM,
              "ALARM_*: at least one step, and the hysteresis smaller than a step");
constexpr uint16_t BEEP_HZ = 2000;  // pitch
constexpr uint16_t BEEP_MS = 150;
constexpr uint16_t BEEP_PAUSE_MS = 120;          // between two beeps
constexpr uint16_t BEEP_RAMP_MS = 6;             // each beep swells in and dies away, so it doesn't click
constexpr uint8_t VOLUME_START = 50;             // %, on a new monitor
constexpr float VOLUME_RANGE_DB = 36;            // 1 % is this much quieter than 100 %
constexpr uint32_t SOUND_SAVE_DELAY_MS = 3000;   // saved this long after the last change
constexpr uint8_t SPEAKER_PWM_BITS = 12;         // 4096 steps per period, works up to 9.7 kHz
constexpr uint16_t SPEAKER_POWER_ON_MS = 100;    // amplifier on this long before the first beep
constexpr uint16_t SPEAKER_POWER_OFF_MS = 2000;  // and this long after the last sound

// ---------- Wi-Fi and clock ----------
constexpr char WIFI_HOSTNAME[] = "co2-monitor";  // in the router's device list
// Docs 8.2. false = the router gives the address (DHCP)
constexpr bool USE_FIXED_IP = true;
const IPAddress FIXED_IP(192, 168, 178, 40);
const IPAddress ROUTER_IP(192, 168, 178, 1);  // also asked for names (DNS)
const IPAddress SUBNET_MASK(255, 255, 255, 0);
constexpr char NTP_SERVER_1[] = "pool.ntp.org";
constexpr char NTP_SERVER_2[] = "time.google.com";
// Local time for the sleep schedule: Central Europe with summer time
constexpr char TIME_ZONE[] = "CET-1CEST,M3.5.0,M10.5.0/3";
constexpr uint32_t WIFI_ICON_DELAY_MS = 10000;  // no Wi-Fi icon after this long without it
// Low, because the speaker's amplifier picks up each burst as a tick. With a weak connection go
// up: WIFI_POWER_11dBm, _13dBm, _15dBm, _17dBm.
constexpr wifi_power_t WIFI_TX_POWER = WIFI_POWER_8_5dBm;

Adafruit_SSD1327 display(OLED_SIZE, OLED_SIZE, &Wire, -1);
Adafruit_SHT4x sht4;
SensirionI2cScd4x scd4x;
Adafruit_BMP5xx bmp;
Adafruit_VEML7700 veml;
Adafruit_SGP40 sgp;
VocAlgorithmParams vocAlgorithm;  // the VOC index algorithm and what it has learned
Preferences settings;             // kept through a restart (docs 6, "Saved settings")

// Icons in the display's top line, 8 pixels high. The moon's last column is empty.
const uint8_t MOON_ICON[] PROGMEM = {0x30, 0x60, 0xE0, 0xE0, 0xE0, 0xF8, 0x7E, 0x3C};
constexpr int16_t MOON_WIDTH = 7;
// No Wi-Fi: a fan with a small x, two bytes per row
constexpr int16_t NO_WIFI_WIDTH = 11;
const uint8_t NO_WIFI_ICON[] PROGMEM = {
  0x3E, 0x00,  // ..#####....
  0x41, 0x00,  // .#.....#...
  0x9C, 0x80,  // #..###..#..
  0x22, 0x00,  // ..#...#....
  0x00, 0x00,  // ...........
  0x08, 0xA0,  // ....#...#.#
  0x1C, 0x40,  // ...###...#.
  0x00, 0xA0,  // ........#.#
};
constexpr int16_t STATUS_ICON_GAP = 4;  // between the moon and the no Wi-Fi icon

// A value that glides to each new target. A new target during a fade starts from the current
// value, so it never jumps.
struct Fade {
  float from = 0;
  float to = 0;
  uint32_t start = 0;     // millis()
  uint32_t duration = 0;  // ms

  float value() const {
    uint32_t elapsed = millis() - start;
    if (elapsed >= duration) return to;
    return from + (to - from) * elapsed / duration;
  }
  bool done() const {
    return millis() - start >= duration;
  }
  void fadeTo(float target, uint32_t time = FADE_TIME_MS) {
    if (target == to) return;
    from = value();
    to = target;
    start = millis();
    duration = time;
  }
  void jumpTo(float target) {
    from = to = target;
    start = millis();
    duration = 0;
  }
};

// The display's fade takes a step this often (the LED has LED_FRAME_MS)
constexpr uint32_t FADE_STEP_MS = 20;
// "Off" in % of the brightness: a light fades down to here, then it is switched off
constexpr float FADE_OFF_LEVEL = -40;

bool displayFound = false;
bool shtFound = false;
bool scdFound = false;
bool bmpFound = false;
uint8_t bmpAddress = 0;
bool vemlFound = false;
bool sgpFound = false;

bool displayOn = false;       // shows the values; false = fading out or off
bool displayPanelOn = false;  // the SSD1327 is on, also while it fades out
uint32_t displayOnSince = 0;
uint8_t displayOnTimeS = DISPLAY_ON_TIME_MS / 1000;  // one of DISPLAY_TIMES_S
bool screenChanged = false;                          // redraw needed
uint32_t lastDraw = 0;
enum class Screen { Main, Sensors };
Screen screen = Screen::Main;
bool pressedWhileShowing = false;  // the display showed a screen when the button went down
Fade displayLevel;                 // %, FADE_OFF_LEVEL = off
uint8_t oledContrast = 0;          // what it is set to

bool sleepMode = false;
SleepSchedule schedule = {false, 22 * 60, 7 * 60, 0x1F};  // off until set on the web page
uint32_t scheduleDone = 0;                                // last start or wake time acted on (UTC seconds)
bool wifiLost = false;                                    // shows the no Wi-Fi icon
bool sleepMessageShown = false;                           // the big moon or sun
uint32_t sleepMessageSince = 0;

bool autoBrightness = true;             // false = a fixed level
uint8_t brightness = BRIGHTNESS_START;  // 0-100 %, what the display and the LED fade to
float autoLevel = NAN;                  // 0-100 %, from the light sensor, smoothed
bool brightnessUnsaved = false;
uint32_t brightnessChangedAt = 0;

bool speakerReady = false;      // the PWM can drive SPEAKER_PIN
uint8_t volume = VOLUME_START;  // 0-100 %
bool muted = false;
bool soundUnsaved = false;
uint32_t soundChangedAt = 0;
QueueHandle_t soundQueue = nullptr;  // number of beeps to play, for soundTask()
uint8_t alarmStep = 0;               // 0 = no alarm
uint32_t alarmBeepAt = 0;            // millis() when beeps were last due

Fade ledLevel;                   // %, FADE_OFF_LEVEL = off
Fade ledRed, ledGreen, ledBlue;  // at full brightness, 0-255
LedColour ledSent = {0, 0, 0};   // last sent to the LED
bool ledResend = true;           // send it even if unchanged
bool ledBreathing = false;       // see ledBreathDip()
// Colour of the Serial command "led" (0xRRGGBB). One value, so the LED task never reads half of it
constexpr uint32_t NO_LED_TEST = 0xFFFFFFFF;
volatile uint32_t ledTestColour = NO_LED_TEST;
uint32_t lastLightsUpdate = 0;

bool warmingUp = true;
uint32_t warmupStart = 0;  // millis()

// The room's values: shown, printed, stored and on the web page
float temperatureC = NAN;
float humidityPct = NAN;
// The SHT45's own values, in the warmer air of the case
float shtTemperatureC = NAN;
float shtHumidityPct = NAN;
uint16_t co2Ppm = 0;  // 0 = none yet
float pressureHpa = NAN;
float scdPressureHpa = NAN;     // what the SCD-41 corrects for, NAN = the altitude
uint16_t pressureFixedHpa = 0;  // test value (Serial "pressure"), 0 = none
float lightLux = NAN;
bool lightTooBright = false;  // at the top of the sensor's range
uint16_t vocIndex = 0;        // 0 = none yet (first 45 s)
uint16_t vocRaw = 0;          // the SGP40's raw signal

// The VOC algorithm's state as saved
struct VocState {
  int32_t mean;  // from VocAlgorithm_get_states()
  int32_t std;
  uint32_t savedAt;  // UTC seconds
};
bool vocStarted = false;      // see startVocAlgorithm()
bool vocRestored = false;     // carries on from a saved state
uint32_t vocStartedAtS = 0;   // seconds since start-up
uint32_t vocLastReading = 0;  // millis()
uint32_t vocLastSave = 0;     // millis()
uint32_t vocSavedAt = 0;      // UTC seconds, 0 = none since start-up

uint32_t lastShtRead = 0;
uint32_t lastScdPoll = 0;
uint32_t lastBmpRead = 0;
uint32_t lastVemlRead = 0;
uint32_t lastSgpStart = 0;
bool sgpMeasuring = false;  // started, not fetched yet

enum class ButtonEvent { None, Press, Click, LongPress };

// An interrupt also notes presses, as drawing (0.2 s) can hide a quick one from readButton()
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
    if (now - buttonLowSince >= 20000) buttonPressSeen = true;  // shorter = bounce
  }
}

// Debounced. Press as it goes down, then Click when let go or LongPress after LONG_PRESS_MS.
ButtonEvent readButton() {
  static bool stableState = HIGH;
  static bool lastReading = HIGH;
  static uint32_t lastChange = 0;
  static uint32_t pressedSince = 0;
  static bool longPressReported = false;
  static bool clickDue = false;  // a press only the interrupt saw: Click comes next

  if (clickDue) {
    clickDue = false;
    return ButtonEvent::Click;
  }
  bool reading = digitalRead(BUTTON_PIN);
  if (reading != lastReading) {
    lastReading = reading;
    lastChange = millis();
  }
  if (millis() - lastChange > 30 && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) {
      pressedSince = millis();
      longPressReported = false;
      return ButtonEvent::Press;
    }
    buttonPressSeen = false;  // seen here
    return longPressReported ? ButtonEvent::None : ButtonEvent::Click;
  }
  if (stableState == LOW && !longPressReported && millis() - pressedSince >= LONG_PRESS_MS) {
    longPressReported = true;
    return ButtonEvent::LongPress;
  }
  // A whole press while the program was busy: Press now, Click with the next call
  if (stableState == HIGH && reading == HIGH && buttonPressSeen && millis() - lastChange > 30) {
    buttonPressSeen = false;
    clickDue = true;
    return ButtonEvent::Press;
  }
  return ButtonEvent::None;
}

// For CO2 and the VOC index
const char *const RATING_NAMES[] = {"GOOD", "OK", "VENTILATE", "BAD AIR"};

// 0-3, the place in RATING_NAMES
uint8_t ratingLevel(uint16_t value, const uint16_t limits[3]) {
  uint8_t level = 0;
  while (level < 3 && value >= limits[level]) level++;
  return level;
}

const char *co2Rating(uint16_t ppm) {
  return ppm == 0 ? "" : RATING_NAMES[ratingLevel(ppm, CO2_LIMITS)];
}

const char *vocRating(uint16_t index) {
  return index == 0 ? "" : RATING_NAMES[ratingLevel(index, VOC_LIMITS)];
}

// ---------- LED ----------

// share 0 = from, 1 = to
LedColour blendColour(LedColour from, LedColour to, float share) {
  return {(uint8_t)lroundf(from.r + (to.r - from.r) * share), (uint8_t)lroundf(from.g + (to.g - from.g) * share),
          (uint8_t)lroundf(from.b + (to.b - from.b) * share)};
}

// Place in LED_COLOURS with a fraction, 0-3. colourAt: where each colour is pure.
float colourPosition(uint16_t value, const uint16_t colourAt[4]) {
  if (value <= colourAt[0]) return 0;
  for (uint8_t i = 1; i < 4; i++) {
    if (value < colourAt[i]) return i - 1 + (float)(value - colourAt[i - 1]) / (colourAt[i] - colourAt[i - 1]);
  }
  return 3;
}

LedColour airColour() {
  float position = co2Ppm > 0 ? colourPosition(co2Ppm, CO2_COLOUR_AT) : 0;
  if (LED_SHOWS_VOC && vocIndex > 0) position = max(position, colourPosition(vocIndex, VOC_COLOUR_AT));
  uint8_t from = min((uint8_t)position, (uint8_t)2);  // the colour below it
  return blendColour(LED_COLOURS[from], LED_COLOURS[from + 1], position - from);
}

// One colour as a whole step. Dithering keeps the rest in "error" for the next frame, so a few
// frames together show the exact value. fineness: first round to 1/fineness of a step.
uint8_t ledStep(float value, float &error, bool dither, uint8_t fineness = 0) {
  if (dither && fineness > 0) value = roundf(value * fineness) / fineness;
  if (!dither || value <= 0) {
    error = 0;
    return (uint8_t)lroundf(max(value, 0.0f));
  }
  float sum = value + error;
  uint8_t step = (uint8_t)lroundf(constrain(sum, 0.0f, 255.0f));
  error = sum - step;
  return step;
}

// 24 bits, red first: 1 = 1.35 us high + 0.35 us low, 0 = the other way round. rgbLedWrite() is
// too fast for the PL9823, so the RMT sends them at 20 MHz (one tick = 0.05 us).
void pl9823Write(uint8_t r, uint8_t g, uint8_t b) {
  static bool ready = false;
  if (!ready) {
    ready = rmtInit(LED_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 20000000);
    if (!ready) {
      Serial.println(F("LED: RMT start failed on LED_PIN"));
      return;
    }
  }
  uint32_t colour = (uint32_t)r << 16 | (uint32_t)g << 8 | b;
  rmt_data_t bits[24];
  for (uint8_t i = 0; i < 24; i++) {
    bool one = colour & (1UL << (23 - i));
    bits[i].level0 = 1;
    bits[i].duration0 = one ? 27 : 7;
    bits[i].level1 = 0;
    bits[i].duration1 = one ? 7 : 27;
  }
  rmtWrite(LED_PIN, bits, RMT_SYMBOLS_OF(bits), RMT_WAIT_FOR_EVER);
}

float brightnessBetween(uint8_t min, uint8_t max, float level);  // below

// How much the breathing dims the LED right now, in % (docs 6, "Fading"). A breath is a cosine
// that starts and ends at 0, so it never jumps.
float ledBreathDip() {
  static uint32_t breathStart = 0;  // millis()
  static uint32_t lastPhase = 0;    // ms into the breath at the last call
  static uint32_t highAt = 0;       // millis() when a value was last over its limit
  uint32_t now = millis();
  bool high = (LED_BREATH_FROM_VOC > 0 && vocIndex >= LED_BREATH_FROM_VOC) ||
              (LED_BREATH_FROM_CO2 > 0 && co2Ppm >= LED_BREATH_FROM_CO2);
  if (high) highAt = now;
  if (!ledBreathing) {
    if (!high) return 0;
    ledBreathing = true;
    breathStart = now;
    lastPhase = 0;
  }
  uint32_t phase = (now - breathStart) % LED_BREATH_TIME_MS;
  bool breathEnded = phase < lastPhase;
  lastPhase = phase;
  if (breathEnded && !high && now - highAt >= LED_BREATH_HOLD_MS) {
    ledBreathing = false;
    return 0;
  }
  return LED_BREATH_DEPTH * (1 - cosf(2 * PI * phase / LED_BREATH_TIME_MS)) / 2;
}

// Every LED_FRAME_MS in ledTask(): fades to the air's colour, or to off without a value and in
// sleep mode with the display off. Sends only changes.
void updateLed() {
  bool withDisplay = sleepMode && displayOn;
  bool on = (co2Ppm > 0 || (LED_SHOWS_VOC && vocIndex > 0)) && (!sleepMode || withDisplay);
  if (on) {
    LedColour target = airColour();
    if (ledLevel.value() <= FADE_OFF_LEVEL) {
      // Dark: take the new colour at once, then fade in
      ledRed.jumpTo(target.r);
      ledGreen.jumpTo(target.g);
      ledBlue.jumpTo(target.b);
    } else {
      ledRed.fadeTo(target.r);
      ledGreen.fadeTo(target.g);
      ledBlue.fadeTo(target.b);
    }
  }
  // With the display, it comes on as fast as the display
  bool comingOn = withDisplay && ledLevel.to <= FADE_OFF_LEVEL;
  ledLevel.fadeTo(on ? brightness : FADE_OFF_LEVEL, comingOn ? DISPLAY_FADE_IN_MS : FADE_TIME_MS);

  float onLevel = ledLevel.value();
  float level = onLevel - ledBreathDip();
  // What 255 is dimmed to, as a share
  float scale = level > FADE_OFF_LEVEL ? brightnessBetween(LED_BRIGHTNESS_MIN, LED_BRIGHTNESS_MAX, level) / 255 : 0;
  // Coming on from true dark (LED_FADE_EASE)
  if (onLevel < 0 && ledLevel.to > onLevel) {
    scale *= powf(constrain(1 - onLevel / FADE_OFF_LEVEL, 0.0f, 1.0f), LED_FADE_EASE);
  }
  bool moving = ledBreathing || !ledLevel.done() || !ledRed.done() || !ledGreen.done() || !ledBlue.done();
  bool dither = LED_DITHER && (moving || LED_STILL_DITHER_STEPS > 0);
  uint8_t fineness = moving ? 0 : LED_STILL_DITHER_STEPS;
  static float error[3] = {0, 0, 0};  // carried over to the next frame
  LedColour shown = {ledStep(ledRed.value() * scale, error[0], dither, fineness),
                     ledStep(ledGreen.value() * scale, error[1], dither, fineness),
                     ledStep(ledBlue.value() * scale, error[2], dither, fineness)};
  uint32_t test = ledTestColour;
  if (test != NO_LED_TEST) shown = {(uint8_t)(test >> 16), (uint8_t)(test >> 8), (uint8_t)test};
  if (!ledResend && shown.r == ledSent.r && shown.g == ledSent.g && shown.b == ledSent.b) return;
  pl9823Write(shown.r, shown.g, shown.b);
  if (BOARD_LED_TOO) rgbLedWrite(RGB_BUILTIN, shown.r, shown.g, shown.b);
  ledSent = shown;
  ledResend = false;
}

// Above loop() (priority 1), so the LED keeps going while loop() draws or serves the web page
constexpr UBaseType_t LED_TASK_PRIORITY = 2;

void ledTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    updateLed();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LED_FRAME_MS));
  }
}

// Serial "led": shows each colour for 1 s, to check the wiring (docs 7.6)
void testLed() {
  const uint32_t steps[] = {0x280000, 0x002800, 0x000028};  // 40 of 255
  const char *names[] = {"red", "green", "blue"};
  for (uint8_t i = 0; i < 3; i++) {
    Serial.printf("LED test: %s\n", names[i]);
    ledTestColour = steps[i];
    delay(1000);
  }
  ledTestColour = NO_LED_TEST;
  Serial.println(F("LED test done"));
}

// ---------- Display ----------

// Rounded up, 0 = over
uint8_t warmupSecondsLeft() {
  uint32_t elapsed = millis() - warmupStart;
  return elapsed >= WARMUP_TIME_MS ? 0 : (WARMUP_TIME_MS - elapsed + 999) / 1000;
}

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

void printCentred(const char *text, uint8_t size, int16_t y) {
  printAt(text, size, (OLED_SIZE - textWidth(text, size)) / 2, y);
}

void printRight(const char *text, uint8_t size, int16_t y) {
  printAt(text, size, OLED_SIZE - textWidth(text, size), y);
}

// Big moon or sun with the new mode
void drawSleepMessage() {
  display.clearDisplay();
  if (sleepMode) {
    display.fillCircle(64, 36, 22, SSD1327_WHITE);
    display.fillCircle(77, 25, 20, SSD1327_BLACK);
  } else {
    display.fillCircle(64, 36, 11, SSD1327_WHITE);
    for (uint8_t i = 0; i < 8; i++) {
      float angle = i * PI / 4;
      display.drawLine(64 + lroundf(cosf(angle) * 16), 36 + lroundf(sinf(angle) * 16), 64 + lroundf(cosf(angle) * 23),
                       36 + lroundf(sinf(angle) * 23), SSD1327_WHITE);
    }
  }
  printCentred("Sleep mode", 2, 72);
  printCentred(sleepMode ? "on" : "off", 2, 94);
  display.display();
}

uint32_t vocLearnSecondsLeft();  // below

// At the right edge; inverted = black on white
void printRating(const char *rating, bool inverted, int16_t y) {
  if (!inverted) {
    printRight(rating, 1, y);
    return;
  }
  int16_t x = OLED_SIZE - textWidth(rating, 1);
  display.fillRect(x - 2, y - 1, OLED_SIZE - x + 2, 10, SSD1327_WHITE);
  printAt(rating, 1, x, y, SSD1327_BLACK);
}

// The moon and the no Wi-Fi icon together, 0 = none
int16_t statusIconsWidth() {
  int16_t width = sleepMode ? MOON_WIDTH : 0;
  if (wifiLost) width += (width > 0 ? STATUS_ICON_GAP : 0) + NO_WIFI_WIDTH;
  return width;
}

void drawStatusIcons(int16_t x) {
  if (sleepMode) {
    display.drawBitmap(x, 1, MOON_ICON, 8, 8, SSD1327_WHITE);
    x += MOON_WIDTH + STATUS_ICON_GAP;
  }
  if (wifiLost) display.drawBitmap(x, 1, NO_WIFI_ICON, NO_WIFI_WIDTH, 8, SSD1327_WHITE);
}

/*
  Main screen (docs 6, Figure 5):
    y   1  "CO2 ppm"   (moon, no Wi-Fi icon)       rating
    y  28            CO2 value, large
    y  80  ------------------------------------------------
    y  88  temperature                             humidity
    y 114  "VOC" index                  rating or "learning"
*/
void drawMainScreen() {
  char text[22];
  display.clearDisplay();

  // Icons centred between the label and the widest rating
  printAt("CO2 ppm", 1, 0, 1);
  int16_t freeLeft = textWidth("CO2 ppm", 1);
  int16_t freeRight = OLED_SIZE - textWidth("VENTILATE", 1) - 2;  // its inverted box starts 2 earlier
  drawStatusIcons((freeLeft + freeRight - statusIconsWidth()) / 2);
  printRating(co2Rating(co2Ppm), co2Ppm >= CO2_OK_BELOW, 1);

  if (!scdFound) {
    printCentred("SCD-41 missing", 1, 41);
  } else if (warmingUp) {
    printCentred("warming up", 1, 26);
    snprintf(text, sizeof text, "%u s", warmupSecondsLeft());
    printCentred(text, 3, 42);
  } else if (co2Ppm > 0) {
    snprintf(text, sizeof text, "%u", co2Ppm);
    if (strlen(text) <= 4) {
      printCentred(text, 5, 28);  // 30 x 40 pixels per digit
    } else {
      printCentred(text, 4, 31);  // 5 digits, from 10000 ppm
    }
  } else {
    printCentred("measuring...", 1, 41);  // the first value comes within 5 s
  }

  display.drawFastHLine(0, 80, OLED_SIZE, SSD1327_WHITE);

  if (isnan(temperatureC)) {
    strcpy(text, "--.-");
  } else {
    snprintf(text, sizeof text, "%.1f", temperatureC);
  }
  printAt(text, 2, 0, 88);
  int16_t unitX = display.getCursorX() + 3;
  display.drawCircle(unitX, 89, 1, SSD1327_WHITE);  // degree sign
  printAt("C", 1, unitX + 3, 88);

  if (isnan(humidityPct)) {
    strcpy(text, "--%");
  } else {
    snprintf(text, sizeof text, "%d%%", (int)lroundf(humidityPct));
  }
  printRight(text, 2, 88);

  // While the index is still learning: "learning" instead of GOOD or OK
  if (!sgpFound) {
    printAt("VOC: SGP40 missing", 1, 0, 114);
  } else if (vocIndex == 0) {
    printAt("VOC --", 1, 0, 114);  // in the first 45 s
  } else {
    snprintf(text, sizeof text, "VOC %u", vocIndex);
    printAt(text, 1, 0, 114);
    uint8_t level = ratingLevel(vocIndex, VOC_LIMITS);
    printRating(level < 2 && vocLearnSecondsLeft() > 0 ? "learning" : RATING_NAMES[level], level >= 2, 114);
  }
  // drawScreen() sends it
}

// Sensor screen: right edge of the values, left edge of the units
constexpr int16_t SENSOR_VALUE_RIGHT = 110;
constexpr int16_t SENSOR_UNIT_X = 111;

// value nullptr = the sensor is missing. degrees: a degree sign before the unit.
void printSensorLine(int16_t y, const char *name, const char *value, const char *unit, bool degrees = false) {
  printAt(name, 1, 0, y + 7);
  if (!value) {
    printAt("missing", 1, SENSOR_VALUE_RIGHT - textWidth("missing", 1), y + 7);
    return;
  }
  printAt(value, 2, SENSOR_VALUE_RIGHT - textWidth(value, 2), y);
  int16_t unitX = SENSOR_UNIT_X;
  if (degrees) {
    display.drawCircle(unitX + 1, y + 8, 1, SSD1327_WHITE);  // the font has no degree sign
    unitX += 4;
  }
  printAt(unit, 1, unitX, y + 7);
}

// nullptr = sensor missing, "--" = no value or warm-up
const char *sensorText(char *text, size_t size, bool found, float value, const char *format) {
  if (!found) return nullptr;
  if (warmingUp || isnan(value)) return "--";
  snprintf(text, size, format, value);
  return text;
}

/*
  Sensor screen (docs 6, Figure 5):
    y   1  "Sensors"  (moon, no Wi-Fi icon)  "warm-up 87s"
    y  10  ------------------------------------------------
    y  14  CO2                                   612 ppm
    y  33  Temp                                 22.4 °C
    y  52  Humid                                45.3 %
    y  71  Press                               983.1 hPa
    y  90  Light                                 154 lux
    y 109  VOC                                   105
*/
void drawSensorScreen() {
  char text[16];
  display.clearDisplay();

  printAt("Sensors", 1, 0, 1);
  drawStatusIcons(47);
  if (warmingUp) {
    // Next to the no Wi-Fi icon only the seconds fit
    snprintf(text, sizeof text, wifiLost ? "%us" : "warm-up %us", warmupSecondsLeft());
    printRight(text, 1, 1);
  }
  display.drawFastHLine(0, 10, OLED_SIZE, SSD1327_WHITE);

  printSensorLine(14, "CO2", sensorText(text, sizeof text, scdFound, co2Ppm > 0 ? co2Ppm : NAN, "%.0f"), "ppm");
  printSensorLine(33, "Temp", sensorText(text, sizeof text, shtFound, temperatureC, "%.1f"), "C", true);
  printSensorLine(52, "Humid", sensorText(text, sizeof text, shtFound, humidityPct, "%.1f"), "%");
  printSensorLine(71, "Press", sensorText(text, sizeof text, bmpFound, pressureHpa, "%.1f"), "hPa");
  // ">" = the top of the sensor's range
  const char *lightFormat = lightTooBright ? ">%.0f" : (lightLux < 100 ? "%.1f" : "%.0f");
  printSensorLine(90, "Light", sensorText(text, sizeof text, vemlFound, lightLux, lightFormat), "lux");
  printSensorLine(109, "VOC", sensorText(text, sizeof text, sgpFound, vocIndex > 0 ? vocIndex : NAN, "%.0f"), "");
  // drawScreen() sends it
}

// One I2C message. control: 0x00 = commands, 0x40 = picture bytes
bool oledSend(uint8_t control, const uint8_t *bytes, uint8_t count) {
  Wire.beginTransmission(OLED_ADDRESS);
  Wire.write(control);
  Wire.write(bytes, count);
  return Wire.endTransmission() == 0;
}

// Slides the new picture in: each step writes one memory row and moves the start line by one row
// (docs 6, "The button and the two screens"). With OLED_ROTATION 3 row 0 is the right edge.
void slideDisplay(bool fromRight) {
  constexpr uint8_t ROW_BYTES = OLED_SIZE / 2;  // 2 pixels per byte
  const uint8_t *picture = display.getBuffer();
  bool ok = true;
  Wire.setClock(400000);  // the SSD1327's maximum, as in the library

  uint8_t row = fromRight ? OLED_SIZE - 1 : 0;
  uint8_t window[] = {SSD1327_SETCOLUMN, 0, ROW_BYTES - 1, SSD1327_SETROW, row, row};
  ok &= oledSend(0x00, window, sizeof window);
  for (uint8_t step = 0; step < OLED_SIZE; step++) {
    ok &= oledSend(0x40, picture + row * ROW_BYTES, ROW_BYTES);
    // The start line is the row just written (from the right) or the one after it (from the left)
    uint8_t startLine = fromRight ? row : (row + 1) % OLED_SIZE;
    uint8_t next = fromRight ? row - 1 : row + 1;
    uint8_t commands[] = {SSD1327_SETSTARTLINE, startLine, SSD1327_SETROW, next, next};
    bool last = step == OLED_SIZE - 1;
    ok &= oledSend(0x00, commands, last ? 2 : sizeof commands);  // the last: start line 0 only
    row = next;
  }

  if (!ok) {
    // A message got lost: start line 0 and the whole picture again
    const uint8_t startAtTop[] = {SSD1327_SETSTARTLINE, 0};
    display.oled_commandList(startAtTop, sizeof startAtTop);
    display.display();
    return;
  }
  Wire.setClock(100000);  // the library's normal speed
}

// slide: the button switched the screen
void drawScreen(bool slide = false) {
  lastDraw = millis();
  screenChanged = false;
  if (sleepMessageShown) {
    drawSleepMessage();
    return;
  }
  if (screen == Screen::Sensors) {
    drawSensorScreen();
  } else {
    drawMainScreen();
  }
  if (slide && SCREEN_SLIDE) {
    slideDisplay(screen == Screen::Sensors);
  } else {
    display.display();
  }
}

// Draws and fades in. A display that was off wakes with the main screen.
void displayWake() {
  if (!displayFound) return;
  if (!displayOn) screen = Screen::Main;
  displayOnSince = millis();
  drawScreen();  // while still dark, so it fades in with the new picture
  if (!displayPanelOn) {
    display.oled_command(SSD1327_DISPLAYON);
    displayPanelOn = true;
  }
  if (!displayOn) {
    displayOn = true;
    displayLevel.fadeTo(brightness, DISPLAY_FADE_IN_MS);
  }
}

// Every press: wakes the display, or starts its time again
void buttonPressed() {
  pressedWhileShowing = displayOn && !sleepMessageShown;
  if (pressedWhileShowing) {
    displayOnSince = millis();
  } else {
    displayWake();
  }
}

// A short press switches the screen, unless it woke the display
void buttonClicked() {
  if (!pressedWhileShowing || !displayOn || sleepMessageShown) return;
  screen = screen == Screen::Main ? Screen::Sensors : Screen::Main;
  displayOnSince = millis();
  drawScreen(true);
}

// Fades out, then updateDisplayBrightness() switches the panel off
void displayOff() {
  displayOn = false;
  sleepMessageShown = false;
}

bool displayTimeUp() {
  return millis() - displayOnSince >= displayOnTimeS * 1000UL;
}

// Every FADE_STEP_MS: the next step of the display's fade
void updateDisplayBrightness() {
  if (!displayFound) return;
  displayLevel.fadeTo(displayOn ? brightness : FADE_OFF_LEVEL);
  uint8_t contrast = lroundf(brightnessBetween(OLED_BRIGHTNESS_MIN, OLED_BRIGHTNESS_MAX, displayLevel.value()));
  if (contrast != oledContrast) {
    display.setContrast(contrast);
    oledContrast = contrast;
  }
  if (displayPanelOn && !displayOn && displayLevel.done()) {
    display.oled_command(SSD1327_DISPLAYOFF);
    displayPanelOn = false;
  }
}

void printDisplayTime() {
  Serial.printf("Display: stays on %u s after a press\n", displayOnTimeS);
}

// From the web page. False = not one of DISPLAY_TIMES_S
bool setDisplayTime(uint8_t seconds) {
  if (!isDisplayTime(seconds)) return false;
  if (seconds != displayOnTimeS) {
    displayOnTimeS = seconds;
    settings.putUChar("displaytime", seconds);
  }
  printDisplayTime();
  return true;
}

// Every switch of sleep mode ends here. A display that is on confirms it with the moon or sun.
void setSleepMode(bool on) {
  if (on != sleepMode) {
    sleepMode = on;
    settings.putBool("sleep", on);
    screenChanged = true;  // for the small moon
    if (displayOn) {
      sleepMessageShown = true;
      sleepMessageSince = millis();
      drawScreen();
    }
  }
  Serial.println(on ? F("Sleep mode on: LED only with the display, speaker silent") : F("Sleep mode off: LED on"));
}

// Long press. The display time starts again.
void toggleSleepMode() {
  screen = Screen::Main;
  if (!displayOn) displayWake();  // normally the press has woken it
  setSleepMode(!sleepMode);
  displayOnSince = millis();
}

// ---------- Sleep schedule (docs 6, "Sleep schedule") ----------
// Only the start and wake times switch sleep mode. The last one acted on is saved.

// minutes after local midnight, dayOffset days after today, as UTC seconds
time_t localToUtc(const tm &today, int dayOffset, uint16_t minutes) {
  tm t = today;
  t.tm_mday += dayOffset;
  t.tm_hour = minutes / 60;
  t.tm_min = minutes % 60;
  t.tm_sec = 0;
  t.tm_isdst = -1;  // mktime finds out about summer time
  return mktime(&t);
}

// The last start (isStart) or wake time up to now, 0 = none in the last week
time_t lastScheduleChange(time_t now, bool &isStart) {
  tm today;
  localtime_r(&now, &today);
  int weekday = (today.tm_wday + 6) % 7;         // 0 = Monday
  int wakeDay = schedule.end <= schedule.start;  // 1 = wakes the next morning
  time_t latest = 0;
  isStart = false;
  for (int day = -7; day <= 0; day++) {  // days a sleep period may have started
    if (!(schedule.days & (1 << ((weekday + day + 7) % 7)))) continue;
    time_t from = localToUtc(today, day, schedule.start);
    time_t to = localToUtc(today, day + wakeDay, schedule.end);
    if (from <= now && from > latest) {
      latest = from;
      isStart = true;
    }
    if (to <= now && to > latest) {
      latest = to;
      isStart = false;
    }
  }
  return latest;
}

// Acts on a new start or wake time. justSaved: only a start counts, so saving never ends sleep mode.
void applySchedule(bool justSaved) {
  if (!schedule.on || !clockSet()) return;
  bool isStart;
  time_t change = lastScheduleChange(time(nullptr), isStart);
  if (change <= (time_t)scheduleDone) return;
  scheduleDone = change;
  settings.putUInt("scheduledone", scheduleDone);
  if (justSaved && !isStart) return;
  Serial.println(isStart ? F("Sleep schedule: start time") : F("Sleep schedule: wake time"));
  setSleepMode(isStart);
}

void updateSchedule() {
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 1000) return;
  lastCheck = millis();
  applySchedule(false);
}

void printSchedule() {
  if (!schedule.on) {
    Serial.println(F("Sleep schedule: off"));
    return;
  }
  static const char *const DAY_NAMES[] = {"Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};
  Serial.printf("Sleep schedule: %02u:%02u-%02u:%02u%s, on", schedule.start / 60, schedule.start % 60,
                schedule.end / 60, schedule.end % 60, schedule.end <= schedule.start ? " (wakes the next day)" : "");
  for (int i = 0; i < 7; i++) {
    if (schedule.days & (1 << i)) Serial.printf(" %s", DAY_NAMES[i]);
  }
  Serial.println(schedule.days ? "" : " no day");
}

// From the web page. Returns the sleep mode
bool setSchedule(const SleepSchedule &wanted) {
  schedule = wanted;
  settings.putBytes("schedule", &schedule, sizeof schedule);
  printSchedule();
  applySchedule(true);
  return sleepMode;
}

// Keeps the default if nothing valid is saved
void loadSchedule() {
  SleepSchedule saved;
  if (settings.getBytes("schedule", &saved, sizeof saved) == sizeof saved && saved.start < 1440 &&
      saved.end < 1440 && saved.start != saved.end && saved.days < 0x80) {
    schedule = saved;
  }
  scheduleDone = settings.getUInt("scheduledone", 0);
}

// ---------- Brightness ----------

// The same factor for every %, also below 0 % while fading on or off
float brightnessBetween(uint8_t min, uint8_t max, float level) {
  return min * powf((float)max / min, level / 100.0f);
}

// From loop(): the display's fade (the LED has its own task)
void updateLights() {
  if (millis() - lastLightsUpdate < FADE_STEP_MS) return;
  lastLightsUpdate = millis();
  updateDisplayBrightness();
}

// Auto only moves in whole %, so noise doesn't make the LED flicker
void updateAutoBrightness() {
  float lux = constrain(lightLux, LUX_DARK, LUX_BRIGHT);
  float target = 100 * logf(lux / LUX_DARK) / logf(LUX_BRIGHT / LUX_DARK);
  autoLevel = isnan(autoLevel) ? target : autoLevel + (target - autoLevel) * AUTO_BRIGHTNESS_SPEED;
  if (autoBrightness && fabsf(autoLevel - brightness) >= 1) brightness = lroundf(autoLevel);
}

void saveBrightnessSoon() {
  brightnessUnsaved = true;
  brightnessChangedAt = millis();
}

void saveBrightnessWhenDue() {
  if (!brightnessUnsaved || millis() - brightnessChangedAt < BRIGHTNESS_SAVE_DELAY_MS) return;
  settings.putBool("autobright", autoBrightness);
  settings.putUChar("brightness", brightness);
  brightnessUnsaved = false;
}

// BRIGHTNESS_AUTO or 0-100 %. Returns the new level
uint8_t setBrightness(int level) {
  autoBrightness = level == BRIGHTNESS_AUTO;
  if (!autoBrightness) {
    brightness = constrain(level, 0, 100);
  } else if (!isnan(autoLevel)) {
    brightness = lroundf(autoLevel);
  }  // Auto without a light reading keeps the level it has
  saveBrightnessSoon();
  return brightness;
}

void printBrightness() {
  Serial.printf("Brightness: %u %% (%s), display %ld of 255, LED %.1f of 255\n", brightness,
                autoBrightness ? (vemlFound ? "auto, from the light sensor" : "auto, but no light sensor") : "fixed",
                lroundf(brightnessBetween(OLED_BRIGHTNESS_MIN, OLED_BRIGHTNESS_MAX, brightness)),
                brightnessBetween(LED_BRIGHTNESS_MIN, LED_BRIGHTNESS_MAX, brightness));
}

// ---------- Speaker ----------

// Between sounds the pin is an input: held low it passed electrical noise on as a buzz
void releaseSpeakerPin() {
  ledcDetach(SPEAKER_PIN);
  pinMode(SPEAKER_PIN, INPUT);
}

void speakerPower(bool on) {
  if (SPEAKER_POWER_PIN >= 0) digitalWrite(SPEAKER_POWER_PIN, on ? HIGH : LOW);
}

// Checks that the PWM can take the pin, then lets it go
void startSpeaker() {
  speakerReady = ledcAttach(SPEAKER_PIN, BEEP_HZ, SPEAKER_PWM_BITS);
  if (speakerReady) releaseSpeakerPin();
  soundQueue = xQueueCreate(1, sizeof(uint8_t));
  if (!speakerReady || !soundQueue) Serial.println(F("Speaker: PWM start failed on SPEAKER_PIN"));
}

bool soundAllowed() {
  return speakerReady && !muted && !sleepMode && volume > 0;
}

// PWM steps for a volume. Loudness goes with sin(pi x width), so width = asin(loudness) / pi.
uint32_t pulseWidth(uint8_t level) {
  if (level == 0) return 0;
  float loudness = powf(10, -VOLUME_RANGE_DB * (100 - level) / 100 / 20);  // 1 at 100 %
  return max(1L, lroundf(asinf(loudness) / PI * (1 << SPEAKER_PWM_BITS)));
}

// False = the speaker may not sound
bool playTone(uint16_t hz, uint16_t ms) {
  if (!soundAllowed()) return false;
  ledcChangeFrequency(SPEAKER_PIN, hz, SPEAKER_PWM_BITS);
  uint32_t width = pulseWidth(volume);
  for (uint16_t i = 1; i <= BEEP_RAMP_MS; i++) {
    ledcWrite(SPEAKER_PIN, width * i / BEEP_RAMP_MS);
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  vTaskDelay(pdMS_TO_TICKS(ms > 2 * BEEP_RAMP_MS ? ms - 2 * BEEP_RAMP_MS : 0));
  for (uint16_t i = BEEP_RAMP_MS; i > 0; i--) {
    ledcWrite(SPEAKER_PIN, width * (i - 1) / BEEP_RAMP_MS);
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return true;
}

// Plays the beeps from the queue, so loop() never waits. Muting or sleep mode stops them.
constexpr UBaseType_t SOUND_TASK_PRIORITY = 2;

void soundTask(void *) {
  uint8_t beeps;
  bool powered = false;
  for (;;) {
    TickType_t wait = powered ? pdMS_TO_TICKS(SPEAKER_POWER_OFF_MS) : portMAX_DELAY;
    if (xQueueReceive(soundQueue, &beeps, wait) != pdTRUE) {
      speakerPower(false);
      powered = false;
      continue;
    }
    if (!soundAllowed() || !ledcAttach(SPEAKER_PIN, BEEP_HZ, SPEAKER_PWM_BITS)) continue;
    ledcWrite(SPEAKER_PIN, 0);
    if (!powered && SPEAKER_POWER_PIN >= 0) {
      speakerPower(true);
      powered = true;
      vTaskDelay(pdMS_TO_TICKS(SPEAKER_POWER_ON_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(5));  // the pin settles low first
    for (uint8_t i = 0; i < beeps; i++) {
      if (i > 0) vTaskDelay(pdMS_TO_TICKS(BEEP_PAUSE_MS));
      if (!playTone(BEEP_HZ, BEEP_MS)) break;
    }
    ledcWrite(SPEAKER_PIN, 0);
    releaseSpeakerPin();
  }
}

// Dropped if the speaker may not sound or is busy
void playBeeps(uint8_t beeps) {
  if (beeps > 0 && soundAllowed() && soundQueue) xQueueSend(soundQueue, &beeps, 0);
}

// Where a step begins, the first is 1
uint16_t alarmStepPpm(uint8_t step) {
  return ALARM_FROM_PPM + (step - 1) * ALARM_STEP_PPM;
}

// Every loop. Beeps that fall into a silent time are left out (docs 6, "Sound and the CO2 alarm").
void updateAlarm() {
  if (ALARM_FROM_PPM == 0 || warmingUp || co2Ppm == 0) return;
  // Up: a higher step beeps at once
  uint8_t reached = 0;
  while (reached < ALARM_STEPS && co2Ppm >= alarmStepPpm(reached + 1)) reached++;
  if (reached > alarmStep) {
    alarmStep = reached;
    alarmBeepAt = millis();
    Serial.printf("CO2 alarm: step %u of %u, %u ppm, %u beep%s%s\n", alarmStep, ALARM_STEPS, co2Ppm, alarmStep,
                  alarmStep == 1 ? "" : "s", soundAllowed() ? "" : " (silent: muted or sleep mode)");
    playBeeps(alarmStep);
    return;
  }
  // Down: without a sound
  uint8_t before = alarmStep;
  while (alarmStep > 0 && co2Ppm + ALARM_HYSTERESIS_PPM < alarmStepPpm(alarmStep)) alarmStep--;
  if (alarmStep < before) {
    if (alarmStep == 0) {
      Serial.printf("CO2 alarm over: %u ppm\n", co2Ppm);
    } else {
      Serial.printf("CO2 alarm: down to step %u, %u ppm\n", alarmStep, co2Ppm);
    }
  }
  // Repeats
  if (alarmStep > 0 && millis() - alarmBeepAt >= ALARM_REPEAT_MIN[alarmStep - 1] * 60000UL) {
    alarmBeepAt = millis();
    playBeeps(alarmStep);
  }
}

void saveSoundWhenDue() {
  if (!soundUnsaved || millis() - soundChangedAt < SOUND_SAVE_DELAY_MS) return;
  settings.putUChar("volume", volume);
  settings.putBool("mute", muted);
  soundUnsaved = false;
}

// volume and mute: -1 = leave it. test = one beep
void setSound(int level, int mute, bool test) {
  if (level >= 0) volume = constrain(level, 0, 100);
  if (mute >= 0) muted = mute;
  if (level >= 0 || mute >= 0) {
    soundUnsaved = true;
    soundChangedAt = millis();
  }
  if (test) playBeeps(1);
}

void printSound() {
  Serial.printf("Sound: volume %u %%, %s\n", volume, muted ? "muted" : sleepMode ? "silent in sleep mode" : "on");
  if (ALARM_FROM_PPM == 0) return;
  Serial.print(F("CO2 alarm steps:"));
  for (uint8_t step = 1; step <= ALARM_STEPS; step++) {
    Serial.printf(" %u ppm %u beep%s every %u min%s", alarmStepPpm(step), step, step == 1 ? "" : "s",
                  ALARM_REPEAT_MIN[step - 1], step < ALARM_STEPS ? "," : "\n");
  }
  if (alarmStep == 0) {
    Serial.println(F("CO2 alarm: off now"));
  } else {
    Serial.printf("CO2 alarm: step %u now\n", alarmStep);
  }
}

// ---------- Sensors ----------

bool initScd41() {
  scd4x.begin(Wire, SCD41_I2C_ADDR_62);

  // Still measuring if only the ESP32 was reset, and some commands need it idle
  scd4x.wakeUp();  // an error is fine: it was not asleep
  scd4x.stopPeriodicMeasurement();
  scd4x.reinit();

  uint64_t serialNumber = 0;
  if (scd4x.getSerialNumber(serialNumber) != 0) return false;
  Serial.printf("SCD-41 found, serial 0x%04lX%08lX\n", (unsigned long)(serialNumber >> 32),
                (unsigned long)(serialNumber & 0xFFFFFFFF));

  uint16_t ascEnabled = 0;
  if (scd4x.getAutomaticSelfCalibrationEnabled(ascEnabled) == 0) {
    Serial.printf("SCD-41 automatic self-calibration (ASC): %s\n", ascEnabled ? "enabled" : "disabled");
  }

  // Only in the sensor's RAM, so sent at every start (docs 10, "What is stored where")
  scd4x.setSensorAltitude(SENSOR_ALTITUDE_M);
  scdPressureHpa = NAN;
  uint16_t ascTarget = 0;
  if (scd4x.setAutomaticSelfCalibrationTarget(ASC_TARGET_PPM) == 0 &&
      scd4x.getAutomaticSelfCalibrationTarget(ascTarget) == 0) {
    Serial.printf("SCD-41 ASC target: %u ppm\n", ascTarget);
  } else {
    Serial.println(F("The SCD-41 did not take the ASC target"));
  }

  return scd4x.startPeriodicMeasurement() == 0;
}

bool initBmp580() {
  for (uint8_t address : {BMP580_ADDRESS_A, BMP580_ADDRESS_B}) {
    if (bmp.begin(address, &Wire)) {
      bmpAddress = address;
      return true;
    }
  }
  return false;
}

bool initVeml7700() {
  if (!veml.begin(&Wire)) return false;
  // Finer steps for dim rooms: 0.06 lux, up to about 3700 lux
  veml.setGain(VEML7700_GAIN_1);
  return true;
}

// With self-test, about 0.5 s
bool initSgp40() {
  return sgp.begin(&Wire);
}

// How much water air can hold at t C, relative (Magnus formula)
float saturationPressure(float t) {
  return expf(17.62f * t / (243.12f + t));
}

// The same water in cooler air = a higher relative humidity
float roomHumidity(float caseHumidity, float caseTemperature, float roomTemperature) {
  float rh = caseHumidity * saturationPressure(caseTemperature) / saturationPressure(roomTemperature);
  return constrain(rh, 0.0f, 100.0f);
}

void readSht45() {
  sensors_event_t humidity, temperature;
  if (sht4.getEvent(&humidity, &temperature)) {
    shtTemperatureC = temperature.temperature;
    shtHumidityPct = humidity.relative_humidity;
    temperatureC = shtTemperatureC - SHT_TEMPERATURE_OFFSET_C;
    humidityPct = roomHumidity(shtHumidityPct, shtTemperatureC, shtTemperatureC - SHT_HUMIDITY_OFFSET_C);
  } else {
    shtTemperatureC = shtHumidityPct = NAN;
    temperatureC = humidityPct = NAN;
  }
  screenChanged = true;
}

// Also during the warm-up, so the SCD-41 is right from the start
void readBmp580() {
  pressureHpa = bmp.performReading() ? bmp.pressure : NAN;
  if (screen == Screen::Sensors) screenChanged = true;
  sendPressureToScd41();
}

// Docs 6, "Air pressure for the SCD-41"
void sendPressureToScd41() {
  if (!scdFound || pressureFixedHpa != 0 || isnan(pressureHpa)) return;
  if (pressureHpa < 700 || pressureHpa > 1200) return;  // what the SCD-41 accepts
  if (!isnan(scdPressureHpa) && fabsf(pressureHpa - scdPressureHpa) < SCD_PRESSURE_STEP_HPA) return;
  uint16_t hPa = (uint16_t)lroundf(pressureHpa);
  if (scd4x.setAmbientPressureRaw(hPa) == 0) scdPressureHpa = hPa;
}

// Also during the warm-up, as it sets the brightness
void readVeml7700() {
  lightLux = veml.readLux(VEML_LUX_CORRECTED_NOWAIT);
  lightTooBright = veml.readALS() == 0xFFFF;  // the same reading, raw
  if (screen == Screen::Sensors) screenChanged = true;
  updateAutoBrightness();
}

void readScd41() {
  bool dataReady = false;
  if (scd4x.getDataReadyStatus(dataReady) != 0 || !dataReady) return;

  uint16_t co2 = 0;
  float scdTemperature = 0;  // not used, the SHT45 is better
  float scdHumidity = 0;
  if (scd4x.readMeasurement(co2, scdTemperature, scdHumidity) != 0) return;
  if (co2 == 0) return;   // invalid
  if (warmingUp) return;  // read anyway, so the next value is new

  co2Ppm = co2;
  screenChanged = true;
  // Not with a test pressure, the CO2 value is then wrong for the room
  if (pressureFixedHpa == 0) historyAddSample(co2Ppm, temperatureC, humidityPct, pressureHpa, vocIndex,
                                                vocLearnSecondsLeft() > 0);

  // Also readable by the Serial Plotter
  Serial.printf(
      "CO2_ppm:%u Temperature_C:%.2f Humidity_pct:%.1f Pressure_hPa:%.2f Light_lux:%.1f VOC_index:%u Brightness_pct:%u\n",
      co2Ppm, temperatureC, humidityPct, pressureHpa, lightLux, vocIndex, brightness);
}

// Sensirion's checksum for every 2 bytes
uint8_t sensirionCrc(const uint8_t *data, uint8_t length) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) crc = crc & 0x80 ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}

// Fetched SGP_MEASURE_MS later (the library would wait 250 ms). Compensated with the SHT45's own
// values, as the SGP40 is in the case too.
bool startSgp40Reading() {
  float t = isnan(shtTemperatureC) ? 25 : constrain(shtTemperatureC, -45.0f, 130.0f);
  float rh = isnan(shtHumidityPct) ? 50 : constrain(shtHumidityPct, 0.0f, 100.0f);
  uint16_t rhTicks = (uint16_t)(rh * 65535 / 100 + 0.5f);
  uint16_t tTicks = (uint16_t)((t + 45) * 65535 / 175 + 0.5f);
  uint8_t command[8] = {0x26, 0x0F, (uint8_t)(rhTicks >> 8), (uint8_t)rhTicks, 0, (uint8_t)(tTicks >> 8), (uint8_t)tTicks, 0};
  command[4] = sensirionCrc(command + 2, 2);
  command[7] = sensirionCrc(command + 5, 2);
  Wire.beginTransmission(SGP40_ADDRESS);
  Wire.write(command, sizeof command);
  return Wire.endTransmission() == 0;
}

bool fetchSgp40Reading(uint16_t &raw) {
  uint8_t reply[3];
  if (Wire.requestFrom(SGP40_ADDRESS, (uint8_t)sizeof reply) != sizeof reply) return false;
  for (uint8_t &b : reply) b = Wire.read();
  if (sensirionCrc(reply, 2) != reply[2]) return false;
  raw = (uint16_t)reply[0] << 8 | reply[1];
  return true;
}

// ---------- VOC index (docs 6, "VOC index") ----------

bool clockSet() {
  return time(nullptr) >= 1767225600;  // 1 Jan 2026
}

uint32_t secondsSinceStart() {
  return (uint32_t)(esp_timer_get_time() / 1000000);
}

// 0 = it has learned the room's usual air
uint32_t vocLearnSecondsLeft() {
  if (!sgpFound || vocRestored) return 0;
  if (!vocStarted) return VOC_LEARNING_S;
  uint32_t running = secondsSinceStart() - vocStartedAtS;
  return running >= VOC_LEARNING_S ? 0 : VOC_LEARNING_S - running;
}

// Waits for the internet time to check the saved state's age, at most VOC_CLOCK_WAIT_MS
void startVocAlgorithm() {
  bool timeKnown = clockSet();
  if (!timeKnown && millis() < VOC_CLOCK_WAIT_MS) return;
  VocAlgorithm_init(&vocAlgorithm);
  vocStarted = true;
  vocRestored = false;
  vocStartedAtS = secondsSinceStart();

  VocState saved;
  if (settings.getBytes("vocstate", &saved, sizeof saved) != sizeof saved) {
    Serial.println(F("VOC index: learning the room's usual air (about 3 h)"));
  } else if (!timeKnown) {
    Serial.println(F("VOC index: no internet time to check the saved state, learning the room's usual air again"));
  } else {
    uint32_t now = time(nullptr);
    uint32_t age = now - saved.savedAt;
    if (now >= saved.savedAt && age <= VOC_STATE_MAX_AGE_S) {
      VocAlgorithm_set_states(&vocAlgorithm, saved.mean, saved.std);
      vocRestored = true;
      Serial.printf("VOC index: carries on with what it had learned (saved %lu s ago)\n", (unsigned long)age);
    } else {
      Serial.printf("VOC index: the saved state is %lu min old (more than %lu), learning the room's usual air again\n",
                    (unsigned long)(age / 60), (unsigned long)(VOC_STATE_MAX_AGE_S / 60));
    }
  }
}

// Only once it has learned and while the SGP40 is read
void saveVocStateWhenDue() {
  if (!vocStarted || vocLearnSecondsLeft() > 0 || !clockSet()) return;
  if (millis() - vocLastReading > 10000) return;
  if (vocSavedAt != 0 && millis() - vocLastSave < VOC_STATE_SAVE_S * 1000) return;
  VocState state;
  VocAlgorithm_get_states(&vocAlgorithm, &state.mean, &state.std);
  state.savedAt = time(nullptr);
  if (settings.putBytes("vocstate", &state, sizeof state) == sizeof state) {
    vocSavedAt = state.savedAt;
    vocLastSave = millis();
  }
}

// Serial "voc reset"
void resetVoc() {
  settings.remove("vocstate");
  vocSavedAt = 0;
  vocIndex = 0;
  vocStarted = false;
  screenChanged = true;
  startVocAlgorithm();
}

void printVoc() {
  if (!sgpFound) {
    Serial.println(F("VOC index: no SGP40"));
    return;
  }
  if (!vocStarted) {
    Serial.println(F("VOC index: waits for the internet time to check the saved state (at most 60 s after start-up)"));
    return;
  }
  if (vocIndex > 0) {
    Serial.printf("VOC index: %u, %s (raw signal %u)\n", vocIndex, vocRating(vocIndex), vocRaw);
  } else {
    Serial.printf("VOC index: none yet, the first comes 45 s after the algorithm started (raw signal %u)\n", vocRaw);
  }
  if (ledBreathing) {
    Serial.printf("LED: breathes, the VOC index is %u or more or the CO2 %u ppm or more (now or in the last %lu s)\n",
                  LED_BREATH_FROM_VOC, LED_BREATH_FROM_CO2, (unsigned long)(LED_BREATH_HOLD_MS / 1000));
  }
  uint32_t left = vocLearnSecondsLeft();
  if (left > 0) {
    Serial.printf("VOC learning: %lu h %lu min to go, then what it learned is saved every %lu min\n",
                  (unsigned long)(left / 3600), (unsigned long)(left % 3600 / 60), (unsigned long)(VOC_STATE_SAVE_S / 60));
    return;
  }
  Serial.printf("VOC learning: done%s", vocRestored ? " (carried on from a saved state)" : "");
  if (vocSavedAt > 0) Serial.printf(", saved %lu s ago", (unsigned long)(time(nullptr) - vocSavedAt));
  Serial.println();
}

// Also during the warm-up, the algorithm learns from every reading
void updateSgp40() {
  if (!sgpFound) return;
  if (sgpMeasuring) {
    if (millis() - lastSgpStart < SGP_MEASURE_MS) return;
    sgpMeasuring = false;
    uint16_t raw;
    if (!fetchSgp40Reading(raw)) return;
    vocRaw = raw;
    if (!vocStarted) startVocAlgorithm();
    if (!vocStarted) return;
    int32_t index = 0;
    VocAlgorithm_process(&vocAlgorithm, raw, &index);
    vocLastReading = millis();
    saveVocStateWhenDue();
    if (warmingUp) return;
    if (index != vocIndex) screenChanged = true;
    vocIndex = index;
  } else if (millis() - lastSgpStart >= SGP_INTERVAL_MS) {
    lastSgpStart = millis();
    sgpMeasuring = startSgp40Reading();
  }
}

// Only the SHT45 waits for the end of the warm-up
void readSensors() {
  uint32_t now = millis();
  if (scdFound && now - lastScdPoll >= SCD_POLL_INTERVAL_MS) {
    lastScdPoll = now;
    readScd41();
  }
  updateSgp40();
  if (vemlFound && now - lastVemlRead >= VEML_INTERVAL_MS) {
    lastVemlRead = now;
    readVeml7700();
  }
  if (bmpFound && now - lastBmpRead >= BMP_INTERVAL_MS) {
    lastBmpRead = now;
    readBmp580();
  }
  if (warmingUp) return;
  if (shtFound && now - lastShtRead >= SHT_INTERVAL_MS) {
    lastShtRead = now;
    readSht45();
  }
}

void updateWarmup() {
  static uint8_t secondsShown = 0;
  if (!warmingUp) return;

  uint8_t left = warmupSecondsLeft();
  if (left > 0) {
    if (left != secondsShown) {
      secondsShown = left;
      screenChanged = true;
    }
    return;
  }

  warmingUp = false;
  Serial.println(F("Warm-up done, values are shown and saved from now on"));
  // The SGP40 and SCD-41 follow within 5 s
  if (shtFound) {
    lastShtRead = millis();
    readSht45();
  }
  displayWake();  // with the first values
}

// ---------- Wi-Fi ----------

void startWifi() {
  if (strlen(WIFI_SSID) == 0 || strcmp(WIFI_SSID, "your-wifi-name") == 0) {
    Serial.println(F("Wi-Fi: enter your network in secrets.h - no internet time, so no history"));
    return;
  }
  WiFi.setHostname(WIFI_HOSTNAME);
  WiFi.mode(WIFI_STA);
  if (USE_FIXED_IP && !WiFi.config(FIXED_IP, ROUTER_IP, SUBNET_MASK, ROUTER_IP)) {
    Serial.println(F("Wi-Fi: the fixed address could not be set, the router gives one instead"));
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // in the background, also reconnects
  if (!WiFi.setTxPower(WIFI_TX_POWER)) Serial.println(F("Wi-Fi: the transmit power could not be set"));
  Serial.printf("Wi-Fi: connecting to \"%s\"\n", WIFI_SSID);
}

// Also starts the clock and the web page, and sets the no Wi-Fi icon
void updateWifi() {
  static bool wasConnected = false;
  static bool timeStarted = false;
  static uint32_t lostSince = millis();  // right after setup()

  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected) {
    wasConnected = connected;
    if (connected) {
      Serial.printf("Wi-Fi connected, web page at http://%s/\n", WiFi.localIP().toString().c_str());
      if (!timeStarted) {
        configTzTime(TIME_ZONE, NTP_SERVER_1, NTP_SERVER_2);  // updated every 3 hours
        timeStarted = true;
      }
      webBegin(CO2_LIMITS, VOC_LIMITS, {ALARM_FROM_PPM, ALARM_STEP_PPM, ALARM_STEPS, ALARM_REPEAT_MIN}, setSleepMode,
               setSchedule, setBrightness, setDisplayTime, setSound);  // only the first time
    } else {
      Serial.println(F("Wi-Fi lost, reconnecting"));
      lostSince = millis();
    }
  }

  bool lost = !connected && millis() - lostSince >= WIFI_ICON_DELAY_MS;
  if (lost != wifiLost) {
    wifiLost = lost;
    screenChanged = true;  // for the icon
  }
}

// ---------- Serial Monitor (docs 7.6) ----------

void printScdPressure() {
  if (pressureFixedHpa != 0) {
    Serial.printf("SCD-41 pressure: %u hPa, fixed by the pressure command (no history meanwhile)\n",
                  pressureFixedHpa);
  } else if (isnan(scdPressureHpa)) {
    Serial.printf("SCD-41 pressure: from the altitude, %u m (no BMP580 value)\n", SENSOR_ALTITUDE_M);
  } else {
    Serial.printf("SCD-41 pressure: %.0f hPa, from the BMP580\n", scdPressureHpa);
  }
}

// 0 = back to the BMP580's
void setScdPressure(uint16_t fixedHpa) {
  if (fixedHpa != 0) {
    if (scd4x.setAmbientPressureRaw(fixedHpa) != 0) {
      Serial.println(F("The SCD-41 did not take the pressure"));
      return;
    }
    pressureFixedHpa = fixedHpa;
    scdPressureHpa = fixedHpa;
  } else {
    pressureFixedHpa = 0;
    scdPressureHpa = NAN;  // sent at once
    if (bmpFound) readBmp580();
  }
}

void printStatus() {
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi: connected to \"%s\", signal %d dBm, sending at %.1f dBm, web page at http://%s/\n", WIFI_SSID,
                  WiFi.RSSI(), (int)WiFi.getTxPower() / 4.0f, WiFi.localIP().toString().c_str());
  } else {
    Serial.println(F("Wi-Fi: not connected"));
  }
  Serial.printf("Wi-Fi MAC address: %s (%s)\n", WiFi.macAddress().c_str(),
                USE_FIXED_IP ? "fixed address" : "address from the router");
  Serial.printf("Parts: display %s, SCD-41 %s, SHT45 %s, BMP580 %s", displayFound ? "ok" : "MISSING",
                scdFound ? "ok" : "MISSING", shtFound ? "ok" : "MISSING", bmpFound ? "ok" : "MISSING");
  if (bmpFound) Serial.printf(" (0x%02X)", bmpAddress);
  Serial.printf(", SGP40 %s, VEML7700 %s\n", sgpFound ? "ok" : "MISSING", vemlFound ? "ok" : "MISSING");
  if (warmingUp) {
    Serial.printf("Warm-up: %u s left\n", warmupSecondsLeft());
  } else {
    Serial.printf("Now: %u ppm, %.2f C, %.1f %%RH, %.2f hPa, %.1f lux%s\n", co2Ppm, temperatureC, humidityPct,
                  pressureHpa, lightLux, lightTooBright ? " (or more)" : "");
    if (shtFound) {
      Serial.printf("SHT45 in the case: %.2f C, %.1f %%RH (the room: %.1f C less, humidity worked out for %.1f C less)\n",
                    shtTemperatureC, shtHumidityPct, SHT_TEMPERATURE_OFFSET_C, SHT_HUMIDITY_OFFSET_C);
    }
  }
  printVoc();
  if (scdFound) printScdPressure();
  printBrightness();
  printDisplayTime();
  printSound();
  Serial.printf("Sleep mode: %s\n", sleepMode ? "on (LED only with the display, speaker silent)" : "off");
  printSchedule();
  if (clockSet()) {
    time_t now = time(nullptr);
    tm local;
    localtime_r(&now, &local);
    char text[32];
    strftime(text, sizeof text, "%Y-%m-%d %H:%M %Z", &local);
    Serial.printf("Local time: %s\n", text);
  }
  historyPrintStatus(Serial);
}

void runCommand(char *line) {
  const char *command = strtok(line, " ");
  const char *option = strtok(nullptr, " ");  // csv: the level, others: on, off, auto, a number ...
  const char *days = strtok(nullptr, " ");
  if (!command) return;

  if (strcmp(command, "status") == 0) {
    printStatus();
  } else if (strcmp(command, "files") == 0) {
    historyPrintFiles(Serial);
  } else if (strcmp(command, "csv") == 0) {
    if (!option || !historyPrintCsv(Serial, option, days ? atoi(days) : 1)) {
      Serial.println(F("Use: csv m1|m5 [days], for example \"csv m1 1\""));
    }
  } else if (strcmp(command, "save") == 0) {
    Serial.println(historySave() ? F("History saved") : F("Not saved - see \"status\""));
  } else if (strcmp(command, "sleep") == 0 && option && strcmp(option, "on") == 0) {
    setSleepMode(true);
  } else if (strcmp(command, "sleep") == 0 && option && strcmp(option, "off") == 0) {
    setSleepMode(false);
  } else if (strcmp(command, "brightness") == 0) {
    char *end = nullptr;
    long level = option ? strtol(option, &end, 10) : -1;
    if (option && strcmp(option, "auto") == 0) {
      setBrightness(BRIGHTNESS_AUTO);
    } else if (option && (end == option || *end != '\0' || level < 0 || level > 100)) {
      Serial.println(F("Use: brightness auto, or brightness 0-100 for a fixed level"));
      return;
    } else if (option) {
      setBrightness(level);
    }
    printBrightness();  // without an option it only shows it
  } else if (strcmp(command, "led") == 0) {
    testLed();
  } else if (strcmp(command, "sound") == 0) {
    char *end = nullptr;
    long level = option ? strtol(option, &end, 10) : -1;
    if (option && strcmp(option, "mute") == 0) {
      setSound(-1, 1, false);
    } else if (option && strcmp(option, "unmute") == 0) {
      setSound(-1, 0, false);
    } else if (option && strcmp(option, "test") == 0) {
      setSound(-1, -1, true);
    } else if (option && strcmp(option, "alarm") == 0) {
      playBeeps(ALARM_STEPS);
    } else if (option && (end == option || *end != '\0' || level < 0 || level > 100)) {
      Serial.println(F("Use: sound 0-100 (volume), sound mute|unmute, sound test (one beep), sound alarm (the top step's beeps)"));
      return;
    } else if (option) {
      setSound(level, -1, true);
    }
    if (option && !soundAllowed()) Serial.println(F("(no sound: muted, sleep mode or volume 0)"));
    printSound();  // without an option it only shows it
  } else if (strcmp(command, "pressure") == 0) {
    char *end = nullptr;
    long hPa = option ? strtol(option, &end, 10) : -1;
    if (!scdFound) {
      Serial.println(F("No SCD-41"));
      return;
    } else if (option && strcmp(option, "auto") == 0) {
      setScdPressure(0);
    } else if (option && (end == option || *end != '\0' || hPa < 700 || hPa > 1200)) {
      Serial.println(F("Use: pressure auto, or pressure 700-1200 for a fixed value in hPa (for tests)"));
      return;
    } else if (option) {
      setScdPressure(hPa);
    }
    printScdPressure();  // without an option it only shows it
  } else if (strcmp(command, "voc") == 0) {
    if (option && strcmp(option, "reset") == 0) {
      if (!sgpFound) {
        Serial.println(F("No SGP40"));
        return;
      }
      resetVoc();
    } else if (option) {
      Serial.println(F("Use: voc, or voc reset to forget the room's usual air and learn it again"));
      return;
    }
    printVoc();  // without an option it only shows it
  } else {
    Serial.println(F("Commands: status, files, csv m1|m5 [days], save, sleep on|off, brightness [auto|0-100], led, "
                     "sound [0-100|mute|unmute|test|alarm], pressure [auto|700-1200], voc [reset]"));
  }
}

void readSerialCommands() {
  static char line[32];
  static uint8_t length = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[length] = '\0';
      if (length > 0) runCommand(line);
      length = 0;
    } else if (length < sizeof line - 1) {
      line[length++] = c;
    }
  }
}

// ---------- Start and main loop ----------

void setup() {
  // Speaker silent until the first sound
  pinMode(SPEAKER_PIN, INPUT);
  if (SPEAKER_POWER_PIN >= 0) {
    pinMode(SPEAKER_POWER_PIN, OUTPUT);
    speakerPower(false);
  }
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && millis() - start < 2000) delay(10);  // without a PC too
  Serial.println(F("\nCO2 monitor starting"));

  historyBegin();
  startWifi();

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonChange, CHANGE);  // see readButton()
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  settings.begin("co2monitor");
  sleepMode = settings.getBool("sleep", false);
  if (sleepMode) Serial.println(F("Sleep mode on: LED only with the display"));
  loadSchedule();
  // For the schedule, as the clock may have survived a restart
  setenv("TZ", TIME_ZONE, 1);
  tzset();
  autoBrightness = settings.getBool("autobright", true);

  // Until the first light reading
  brightness = min(settings.getUChar("brightness", BRIGHTNESS_START), (uint8_t)100);
  volume = min(settings.getUChar("volume", VOLUME_START), (uint8_t)100);
  muted = settings.getBool("mute", false);
  uint8_t savedDisplayTime = settings.getUChar("displaytime", displayOnTimeS);
  if (isDisplayTime(savedDisplayTime)) displayOnTimeS = savedDisplayTime;
  startSpeaker();
  if (speakerReady && soundQueue && xTaskCreate(soundTask, "sound", 3072, nullptr, SOUND_TASK_PRIORITY, nullptr) != pdPASS) {
    Serial.println(F("Speaker: task start failed, the speaker stays silent"));
    speakerReady = false;
  }

  // LEDs keep their colour through a reset
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
  ledLevel.jumpTo(FADE_OFF_LEVEL);
  updateLed();  // black
  if (xTaskCreate(ledTask, "led", 4096, nullptr, LED_TASK_PRIORITY, nullptr) != pdPASS) {
    Serial.println(F("LED: task start failed, the LED stays off"));
  }

  displayFound = display.begin(OLED_ADDRESS);
  if (displayFound) {
    display.setRotation(OLED_ROTATION);
    // The library would wrap text that ends at the right edge
    display.setTextWrap(false);
    displayOn = displayPanelOn = true;  // begin() switches it on
    displayLevel.jumpTo(brightness);    // no fade here
    updateDisplayBrightness();
    display.clearDisplay();
    printCentred("CO2", 3, 40);
    printCentred("starting...", 1, 76);
    display.display();
    Serial.println(F("Display found"));
  } else {
    Serial.println(F("Display not found - check wiring and OLED_ADDRESS"));
  }

  shtFound = sht4.begin(&Wire);
  if (shtFound) {
    sht4.setPrecision(SHT4X_HIGH_PRECISION);
    sht4.setHeater(SHT4X_NO_HEATER);
    Serial.println(F("SHT45 found"));
  } else {
    Serial.println(F("SHT45 not found - check wiring"));
  }

  bmpFound = initBmp580();
  if (bmpFound) {
    Serial.printf("BMP580 found at 0x%02X\n", bmpAddress);
  } else {
    Serial.println(F("BMP580 not found - check wiring"));
  }

  vemlFound = initVeml7700();
  Serial.println(vemlFound ? F("VEML7700 found") : F("VEML7700 not found - check wiring"));

  sgpFound = initSgp40();
  Serial.println(sgpFound ? F("SGP40 found, self-test passed") : F("SGP40 not found or self-test failed - check wiring"));

  scdFound = initScd41();
  if (scdFound) {
    Serial.println(F("SCD-41 measuring"));
    if (bmpFound) {
      lastBmpRead = millis();
      readBmp580();
      if (!isnan(scdPressureHpa)) Serial.printf("SCD-41 corrects for %.0f hPa (BMP580)\n", scdPressureHpa);
    }
  } else {
    Serial.println(F("SCD-41 not found - check wiring"));
  }

  warmupStart = millis();
  Serial.printf("Warm-up: the first values follow in %lu s\n", (unsigned long)(WARMUP_TIME_MS / 1000));
  displayWake();
}

void loop() {
  ButtonEvent button = readButton();
  if (button == ButtonEvent::Press) buttonPressed();
  if (button == ButtonEvent::Click) buttonClicked();
  if (button == ButtonEvent::LongPress) toggleSleepMode();
  readSerialCommands();
  updateWifi();
  historyLoop();
  updateWarmup();
  readSensors();
  saveBrightnessWhenDue();
  updateAlarm();
  saveSoundWhenDue();
  updateSchedule();
  updateLights();
  webLoop({co2Ppm, temperatureC, humidityPct, pressureHpa, lightLux, vocIndex, vocLearnSecondsLeft(),
           warmupSecondsLeft(), sleepMode, schedule, brightness, autoBrightness, displayOnTimeS, volume, muted,
           alarmStep});

  if (displayOn) {
    if (sleepMessageShown) {
      // The whole message first, even if the display's time is up
      if (millis() - sleepMessageSince >= SLEEP_MESSAGE_MS) {
        sleepMessageShown = false;
        if (!warmingUp && displayTimeUp()) {
          displayOff();
        } else {
          drawScreen();
        }
      }
    } else if (!warmingUp && displayTimeUp()) {
      displayOff();  // not during the warm-up
    } else if (screenChanged && millis() - lastDraw >= DISPLAY_REDRAW_MS) {
      drawScreen();
    }
  }
}
