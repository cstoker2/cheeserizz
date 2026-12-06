// SampleLog.cpp - see SampleLog.h
#include "SampleLog.h"
#include <LittleFS.h>

static const char* LOG_DIR       = "/logs";
static const char* FORMAT_MARKER = "/formatted.txt";

static Log_t logBuf[LOG_CAPACITY];
static uint16_t logCnt = 0;
static uint32_t nextFileNum = 1;

// ---------------------------------------------------------------- helpers

static void makePath(char* out, size_t len, uint32_t num) {
  snprintf(out, len, "%s/log_%05lu.bin", LOG_DIR, (unsigned long)num);
}

// Find lowest / highest file number and number of log files in /logs.
static void scanLogs(uint32_t& minNum, uint32_t& maxNum, uint32_t& count) {
  minNum = UINT32_MAX;
  maxNum = 0;
  count = 0;
  Dir dir = LittleFS.openDir(LOG_DIR);
  while (dir.next()) {
    unsigned long n;
    if (sscanf(dir.fileName().c_str(), "log_%lu.bin", &n) == 1) {
      if (n < minNum) minNum = n;
      if (n > maxNum) maxNum = n;
      count++;
    }
  }
  if (count == 0) minNum = 0;
}

// Delete oldest logs until there is room for one more file.
static void deleteOldestIfFull() {
  uint32_t mn, mx, cnt;
  scanLogs(mn, mx, cnt);
  while (cnt >= LOG_MAX_FILES) {
    char path[32];
    makePath(path, sizeof(path), mn);
    if (!LittleFS.remove(path)) break;
    scanLogs(mn, mx, cnt);
  }
}

static void initDirAndCounter() {
  if (!LittleFS.exists(LOG_DIR)) LittleFS.mkdir(LOG_DIR);
  uint32_t mn, mx, cnt;
  scanLogs(mn, mx, cnt);
  nextFileNum = (cnt > 0) ? mx + 1 : 1;
}

// Format, remount and write the marker file. Returns true on success.
static bool formatAndMark() {
  LittleFS.end();
  if (!LittleFS.format() || !LittleFS.begin()) return false;
  File m = LittleFS.open(FORMAT_MARKER, "w");
  if (!m) return false;
  m.print("formatted\n");
  m.close();
  return true;
}

// ---------------------------------------------------------------- logging

bool logBegin() {
  // Format automatically (no prompt) if the FS won't mount or the marker is missing.
  if (!LittleFS.begin() || !LittleFS.exists(FORMAT_MARKER)) {
    if (!formatAndMark()) return false;
  }
  initDirAndCounter();
  return true;
}

bool logAppend(const Log_t& sample) {
  if (logCnt >= LOG_CAPACITY) return false;
  logBuf[logCnt++] = sample;
  return true;
}

bool logIsFull() { return logCnt >= LOG_CAPACITY; }

bool logFlushToFile() {
  if (logCnt == 0) return false;
  deleteOldestIfFull();

  char path[32];
  makePath(path, sizeof(path), nextFileNum++);
  File f = LittleFS.open(path, "w");
  if (!f) return false;  // buffer kept so the caller can retry
  size_t bytes = logCnt * sizeof(Log_t);
  bool ok = f.write((const uint8_t*)logBuf, bytes) == bytes;
  f.close();             // partial file is kept on a short write
  logCnt = 0;
  return ok;
}

// ---------------------------------------------------------------- menu

// Blocking line read. Empty lines are ignored.
static void readLine(char* buf, size_t len) {
  size_t i = 0;
  for (;;) {
    while (!Serial.available()) delay(1);
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (i == 0) continue;
      buf[i] = '\0';
      return;
    }
    if (i < len - 1) buf[i++] = c;
  }
}

static void printHelp() {
  Serial.println();
  Serial.println("--- Log menu ---");
  Serial.println("  l       list log files");
  Serial.println("  s <n>   send file n as CSV");
  Serial.println("  d <n>   delete file n");
  Serial.println("  format  erase all logs");
  Serial.println("  q       quit menu");
}

static void listLogs() {
  uint32_t mn, mx, cnt;
  scanLogs(mn, mx, cnt);
  if (cnt == 0) {
    Serial.println("No log files.");
    return;
  }
  for (uint32_t n = mn; n <= mx; n++) {
    char path[32];
    makePath(path, sizeof(path), n);
    File f = LittleFS.open(path, "r");
    if (!f) continue;
    Serial.printf("  %5lu  %s  %u samples\n", (unsigned long)n, path,
                  (unsigned)(f.size() / sizeof(Log_t)));
    f.close();
  }
}

static void sendCsv(uint32_t num) {
  char path[32];
  makePath(path, sizeof(path), num);
  File f = LittleFS.open(path, "r");
  if (!f) {
    Serial.println("File not found.");
    return;
  }
  Serial.println("====BEGIN====");
  Serial.println("usec,accel,rpm,rssi,m1,m2");
  Log_t r;
  while (f.read((uint8_t*)&r, sizeof(r)) == sizeof(r)) {
    Serial.printf("%lu,%.1f,%.0f,%d,%d,%d\n", (unsigned long)r.timestamp, r.accel, r.rpm,
                  r.rssi, r.m1, r.m2);
  }
  f.close();
  Serial.println("====END====");
}

static void deleteLog(uint32_t num) {
  char path[32];
  makePath(path, sizeof(path), num);
  Serial.println(LittleFS.remove(path) ? "Deleted." : "File not found.");
}

void logMenuRun() {
  printHelp();
  for (;;) {
    Serial.print("> ");
    char line[32];
    readLine(line, sizeof(line));
    Serial.println(line);

    if (strcmp(line, "format") == 0) {
      Serial.println("Formatting...");
      bool ok = formatAndMark();
      if (ok) initDirAndCounter();
      Serial.println(ok ? "Done." : "Format failed.");
      continue;
    }

    unsigned long num = 0;
    bool hasNum = sscanf(line + 1, "%lu", &num) == 1;
    switch (tolower((unsigned char)line[0])) {
      case 'l': listLogs(); break;
      case 's': hasNum ? sendCsv(num) : (void)Serial.println("Usage: s <n>"); break;
      case 'd': hasNum ? deleteLog(num) : (void)Serial.println("Usage: d <n>"); break;
      case 'q': Serial.println("Leaving log menu."); return;
      default:  printHelp(); break;
    }
  }
}

void logMenu(uint32_t timeoutMs) {
  // Wait for a keypress; print the prompt once the USB serial port is open.
  uint32_t start = millis();
  bool prompted = false;
  bool pressed = false;
  while (millis() - start < timeoutMs) {
    if (!prompted && Serial) {
      Serial.printf("Press any key within %lu s for log menu...\n",
                    (unsigned long)(timeoutMs / 1000));
      prompted = true;
    }
    if (Serial.available()) {
      pressed = true;
      break;
    }
    delay(10);
  }
  if (!pressed) return;

  delay(20);
  while (Serial.available()) Serial.read();  // discard the keypress / newline

  logMenuRun();
}
