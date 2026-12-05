// SampleLog.h - 320-sample log buffer with LittleFS storage and serial CSV menu
// Target: RP2350 (Waveshare RP2350-Tiny), arduino-pico core v6.x
// Tools > Flash Size: "4MB (Sketch: 3MB, FS: 1MB)"
#pragma once
#include <Arduino.h>

struct Log_t {
  uint32_t timestamp;
  float accel;
  float rpm;
  int rssi;
  int m1;
  int m2;
};

static_assert(sizeof(Log_t) == 24, "Log_t expected to be 24 bytes");

constexpr uint16_t LOG_CAPACITY  = 320;  // samples per buffer / file
constexpr uint16_t LOG_MAX_FILES = 100;  // oldest file is deleted beyond this (1 MB FS fits ~120)

// Mount LittleFS. If mounting fails or /formatted.txt is missing, format
// (no prompt), write /formatted.txt, then create /logs and find next file number.
// Call once from setup(). Returns false if the filesystem could not be mounted.
bool logBegin();

// Add one sample. Returns false (and ignores the sample) when the buffer is full.
bool logAppend(const Log_t& sample);

// True when the buffer holds LOG_CAPACITY samples.
bool logIsFull();

// Write the buffered samples to /logs/log_NNNNN.bin, deleting the oldest log
// first if LOG_MAX_FILES already exist, then clear the buffer.
// Returns false if the buffer was empty or the write failed (a partly written
// file is kept).
bool logFlushToFile();

// Open the serial log menu immediately (no wait, no keypress needed).
// Blocks until the user enters 'q'.
void logMenuRun();

// Blocking serial menu for listing / sending (CSV) / deleting logs.
// Waits up to timeoutMs for a keypress; if none, returns so boot continues.
void logMenu(uint32_t timeoutMs = 10000);
