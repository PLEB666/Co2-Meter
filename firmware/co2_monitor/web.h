/*
  Web page - live values, graphs and CSV downloads in a browser on the home network

  Explained in docs/CO2_Monitor_Documentation.html, section 8. All addresses the page uses
  (/api/now, /api/data, ...) are listed in 8.6.

  The page is web/index.html. After a change run web/make_web_page.ps1, which builds the
  compressed copy for the firmware (web_page.h).
*/
#pragma once

#include <Arduino.h>

// For setBrightness: the light sensor sets it
constexpr int BRIGHTNESS_AUTO = -1;

// The display times to choose from, in seconds (index.html has the same ones)
constexpr uint8_t DISPLAY_TIMES_S[] = {30, 60, 120};

// Docs 6, "Sleep schedule". Local time
struct SleepSchedule {
  bool on;
  uint16_t start;  // minutes after midnight, 0-1439
  uint16_t end;    // the same, never equal to start; earlier = the next morning
  uint8_t days;    // it starts on: bit 0 = Monday ... bit 6 = Sunday
};

// For the note in the page's settings
struct AlarmSteps {
  uint16_t fromPpm;          // first step, 0 = no alarm
  uint16_t stepPpm;          // between two steps
  uint8_t count;             // number of steps
  const uint8_t *repeatMin;  // minutes, one for each step
};

// The current readings, for webLoop()
struct LiveValues {
  uint16_t co2Ppm;               // 0 = no value yet
  float temperatureC;            // NAN = no value
  float humidityPct;             // NAN = no value
  float pressureHpa;             // NAN = no value
  float lightLux;                // NAN = no value
  uint16_t vocIndex;             // 0 = no value yet
  uint32_t vocLearnSecondsLeft;  // 0 = it has learned the room's usual air
  uint8_t warmupSecondsLeft;     // 0 = over
  bool sleepMode;
  SleepSchedule schedule;
  uint8_t brightness;    // 0-100 %
  bool autoBrightness;   // true = the light sensor sets it
  uint8_t displayTimeS;  // one of DISPLAY_TIMES_S
  uint8_t volume;        // 0-100 %
  bool muted;
  uint8_t alarmStep;  // 0 = no alarm
};

// When Wi-Fi has connected, only the first call counts. The limits are good below, OK below,
// ventilate below. The functions are called when the page changes a setting:
//   setSchedule     returns whether sleep mode is on now
//   setBrightness   BRIGHTNESS_AUTO or 0-100, returns the level now in use
//   setDisplayTime  returns false if it isn't one of DISPLAY_TIMES_S
//   setSound        volume 0-100, mute 0 or 1 (-1 = leave it), test = one beep
void webBegin(const uint16_t co2Limits[3], const uint16_t vocLimits[3], const AlarmSteps &alarm,
              void (*setSleepMode)(bool on), bool (*setSchedule)(const SleepSchedule &schedule),
              uint8_t (*setBrightness)(int level), bool (*setDisplayTime)(uint8_t seconds),
              void (*setSound)(int volume, int mute, bool test));

// In loop(). Answers the browser's requests.
void webLoop(const LiveValues &values);
