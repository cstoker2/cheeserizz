// SampleLog.ino - test sketch for SampleLog.h / SampleLog.cpp
// Board: Waveshare RP2350-Tiny, arduino-pico core v6.x
// Tools > Flash Size: "4MB (Sketch: 3MB, FS: 1MB)"
// Library: TaskScheduler (arkhipenko)
//
// Core 0: mounts the filesystem and runs the log menu (10 s window at boot).
// Core 1: a TaskScheduler task fills the buffer with dummy samples every 10 ms.
//         When the buffer is full it writes the file and, after a pause, starts
//         again, for NUM_RUNS files in total.
//
// To test: upload, open the Serial Monitor and wait for the 3 runs to finish.
// Then reset the board, press Enter within 10 s, and use l / s <n> to view the files.

#include <TaskScheduler.h>
#include "SampleLog.h"

const uint8_t NUM_RUNS = 30;           // files to write in this test
volatile bool startSampling = false;  // set by core 0 when setup is done

Scheduler runner;
void sampleCb();
Task sampleTask(1 * TASK_MILLISECOND, TASK_FOREVER, &sampleCb, &runner, false);

uint8_t runs = 0;

// ---------------------------------------------------------------- core 0

void setup() {
  Serial.begin(115200);

  if (!logBegin()) {
    Serial.println("LittleFS mount failed!");
    return;  // sampling never starts
  }
  logMenu(5000);  // returns after 5 s if no key is pressed

  Serial.println("Starting sampling on core 1...");
  startSampling = true;
}

void loop() {
  // Nothing to do on core 0 in this test.
}

// ---------------------------------------------------------------- core 1

void setup1() {
  while (!startSampling) delay(10);  // wait for core 0 to finish setup
  sampleTask.enable();
}

void loop1() {
  runner.execute();
}

void sampleCb() {
  static uint16_t i = 0;

  // Dummy data: accel sweeps about -5..400, rssi random -90..-40
  Log_t s;
  s.timestamp = millis();
  s.accel     = 197.5f + 202.5f * sinf(i * 0.05f);
  s.rssi      = -40 - (int)random(51);
  s.m1        = i;
  s.m2        = runs;
  i++;

  logAppend(s);

  if (logIsFull()) {
    sampleTask.disable();
    uint32_t t0 = millis();
    bool ok = logFlushToFile();
    Serial.printf("Run %u: buffer full, write %s (%lu ms)\n", runs + 1,
                  ok ? "OK" : "FAILED", (unsigned long)(millis() - t0));

    if (++runs < NUM_RUNS) {
      i = 0;
      sampleTask.enableDelayed(100);  // pause 2 s, then sample again
    } else {
      Serial.println("Test done. Reset the board and press Enter to open the log menu.");
    }
  }
}
