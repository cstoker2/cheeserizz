// CheeseLog.h sample logging buffer using LittleFS on flash (2mb) and serial CSV transfer menu
// RP2350 (Waveshare RP2350-Tiny) arduino-pico core v6.4
// Remember!! Tools > Flash Size: "4MB (Sketch: 2MB, FS: 2MB)"
#pragma once
#include <Arduino.h>

struct Log_t {
  uint32_t timestamp;
  float accel;
  float rpm;
  int rssi;
  int m1;
  int m2;
  float accelZ;
};

static_assert(sizeof(Log_t) == 28, "Log_t expected to be 28 bytes");

constexpr uint16_t LOG_CAPACITY  = 640;  // samples per file
constexpr uint16_t LOG_MAX_FILES = 50;  // file number limit (2 MB FS fits ~100)

// mount LittleFS. If mount fail or /formatted.txt not found, format &  write /formatted.txt, then create /logs and find next file number
// returns false if the filesystem could not be mounted
bool logBegin();

// save one sample struct in ram, returns fals and skip sample when the buffer is full
bool logAppend(const Log_t& sample);

// True when the buffer holds LOG_CAPACITY samples
bool logIsFull();

// write buffer to /logs/log_NNNNN.bin, deleting the lowest log num  if LOG_MAX_FILES already exist, then clear buffer
// return false if the buffer was empty or write fail
bool logFlushToFile();

// serial menu for listing / sending (CSV) / deleting 
// waits timeoutMs for a keypress, if none returns so loop continues
void logMenu(uint32_t timeoutMs = 2000);

// serial log menu
// blocks until serial recieves 'q' once it's been entered
void logMenuRun();


