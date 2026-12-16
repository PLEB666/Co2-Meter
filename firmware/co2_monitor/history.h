/*
  History - stores the measured values in the ESP32's flash (LittleFS)

  Explained in docs/CO2_Monitor_Documentation.html, section 7: the two levels (1-minute and
  5-minute averages), saving, power cuts, the file format and how much fits.
*/
#pragma once

#include <Arduino.h>

// In setup(). Mounts the data partition, formats it on first use.
void historyBegin();

// For every new reading. Missing: NAN, or 0 for CO2 and VOC index.
void historyAddSample(uint16_t co2Ppm, float temperatureC, float humidityPct, float pressureHpa, uint16_t vocIndex,
                      bool vocLearning);

// In loop(). Finishes each minute, saves every 10 minutes.
void historyLoop();

// Saves the values waiting in RAM. False = nothing could be saved.
bool historySave();

// Serial Monitor helpers
void historyPrintStatus(Print &out);
void historyPrintFiles(Print &out);
// level: "m1" or "m5", false for any other
bool historyPrintCsv(Print &out, const char *level, uint16_t days);

// ---------- Web page helpers (web.cpp) ----------
// Times are UTC seconds, minutes is 1 or 5. The JSON and binary formats: docs 8.6 and 7.7.

bool historyClockSet();

// The records from "from" up to, but not including "to", with the ones not saved yet.
// False for another number of minutes.
bool historyWriteRecords(Print &out, uint8_t minutes, uint32_t from, uint32_t to);

// The UTC days with values: [{"day":..,"res":finest minutes,"first":..,"last":..}, ...],
// first and last = start of the day's first and last value
void historyWriteDaysJson(Print &out, uint32_t from, uint32_t to);

// State of the history, flash use, oldest file and days kept for each level
void historyWriteInfoJson(Print &out);
