/*
  Web page - live values, graphs and CSV downloads in a browser on the home network

  Open http://<address of the monitor>/ - the Serial Monitor prints the address when
  Wi-Fi connects. The address is set in co2_monitor.ino (FIXED_IP).

  The page is written in web/index.html. web_page.h holds a compressed copy that is
  built into the firmware; make it again with web/make_web_page.ps1 after a change.

  The page gets its data from these addresses (all times are UTC seconds):
    /api/now                              live values, warm-up, sleep mode and its schedule, brightness,
                                          Wi-Fi signal (JSON)
    /api/info                             state of the history (JSON)
    /api/days?from=..&to=..               which days have values, for the calendar (JSON)
    /api/data?res=1|5&from=..&to=..      stored values as binary records (history.h)
    /api/sleep?on=1|0                     POST: turns sleep mode on or off (JSON)
    /api/schedule?on=1|0&start=..&end=..&days=..
                                          POST: the sleep schedule; start and end in minutes after
                                          midnight (local time), days = bit 0 Monday ... bit 6 Sunday (JSON)
    /api/brightness?auto=1                POST: the light sensor sets the brightness (JSON)
    /api/brightness?level=0..100          POST: a fixed brightness in %, Auto off (JSON)
*/
#pragma once

#include <Arduino.h>

// For the brightness setter: follow the light sensor instead of a fixed level
constexpr int BRIGHTNESS_AUTO = -1;

// Sleep schedule: sleep mode goes on at `start` and off at `end`, local time
struct SleepSchedule {
  bool on;
  uint16_t start;  // minutes after midnight, 0-1439
  uint16_t end;    // minutes after midnight, never equal to start; earlier = the next morning
  uint8_t days;    // the days on which it starts: bit 0 = Monday ... bit 6 = Sunday
};

// The current readings, handed over by the main program in every loop
struct LiveValues {
  uint16_t co2Ppm;            // 0 = no value yet
  float temperatureC;         // NAN = no value
  float humidityPct;          // NAN = no value
  float pressureHpa;          // NAN = no value
  float lightLux;             // NAN = no value
  uint16_t vocIndex;          // 0 = no value yet
  uint32_t vocLearnSecondsLeft;  // 0 = the VOC index has learned the room's usual air
  uint8_t warmupSecondsLeft;  // 0 = warm-up over
  bool sleepMode;             // LED off, moon on the display
  SleepSchedule schedule;
  uint8_t brightness;         // 0-100 %, of the display and the LED
  bool autoBrightness;        // true = the light sensor sets it
};

// Call when Wi-Fi has connected (more calls do nothing). The CO2 and VOC limits (good
// below, OK below, ventilate below) give the values on the page the same rating as on
// the display. setSleepMode is called when the sleep mode switch on the page is used,
// setSchedule when the sleep schedule is saved (it returns whether sleep mode is on now),
// setBrightness when the brightness slider or its Auto switch is: with BRIGHTNESS_AUTO
// or a level 0-100, and it returns the level now in use.
void webBegin(const uint16_t co2Limits[3], const uint16_t vocLimits[3], void (*setSleepMode)(bool on),
              bool (*setSchedule)(const SleepSchedule &schedule), uint8_t (*setBrightness)(int level));

// Call in loop(). Answers the browser's requests.
void webLoop(const LiveValues &values);
