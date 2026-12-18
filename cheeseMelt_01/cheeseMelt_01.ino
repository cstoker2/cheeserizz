//cheeseMelt_01.ino  use raspberry Pi Pico 2 on waveshare 2350 Tiny, Flash size: sketch 2mb, FS 2mb
#define versionIndex 12  //bump whenever tweaks made 12-18-2026
#include <PIO_DShot.h>
#include "CRSFforArduino.hpp"
#include <Adafruit_NeoPixel.h>
#include <SPI.h>
#include <Adafruit_H3LIS331.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_DotStar.h>
#include "header.h"
#include <TaskScheduler.h>
#include "CheeseLog.h"
#include <Battery.h>

Adafruit_NeoPixel pixel(1, NEOPIXEL_BUILTIN, NEO_RGB + NEO_KHZ800);
Adafruit_DotStar leds(NUMPIXELS, DATAPIN, CLOCKPIN, DOTSTAR_BGR);

Adafruit_H3LIS331 lis = Adafruit_H3LIS331();
CRSFforArduino *crsf = nullptr;
BidirDShotX1 *esc1;
BidirDShotX1 *esc2;
Battery battery(9000, 11100, PIN_VBATT, 12);  //3s lipo on 12bit adc

//core0
void readRadioCB();
void readAccelCB();
void mainTaskCB();
void ledCB();

Scheduler tasks0;

Task readRadio(0, TASK_FOREVER, &readRadioCB, &tasks0);
Task readAccel(10000, TASK_FOREVER, &readAccelCB, &tasks0);  //100hz
Task mainTask(0, TASK_ONCE, &mainTaskCB, &tasks0);           // enabled from from radio
Task led(1000, TASK_FOREVER, &ledCB, &tasks0);

//core1
void meltyTaskCB();
void headingCB();
void translateCB();
void writeDshotCB();
void serialStuffCB();

Scheduler tasks1;

Task meltyTask(0, TASK_FOREVER, &meltyTaskCB, &tasks1);           // restarted from from main 1x per period
Task heading(0, 2, &headingCB, &tasks1);                          // enabled from from melty
Task translate(0, TRANSLATE_STEPS, &translateCB, &tasks1);        // restarted from melty 32x per period
Task writeDshot(200, TASK_FOREVER, &writeDshotCB, &tasks1);       //200us
Task serialStuff(200000, TASK_FOREVER, &serialStuffCB, &tasks1);  //0.2s

bool DEBUGS = (RADIO_DEBUG || MAIN_DEBUG || TD_DEBUG);
Melty_t bot;
DriveMode_t driveMode = TANK;
Radio_t radio;
BattState_t battState;

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels);
void onLinkStatisticsUpdate(serialReceiverLayer::link_statistics_t);

void setup() {
  rp2040.idleOtherCore();
  Serial.begin(115200);
  delay(1000);
  Serial.print("cheeseMelt_01p");
  Serial.println(versionIndex);

  radioSetup();
  escSetup();
  accelerometerSetup();
  ledSetup();
  analogReadResolution(12);
  battery.begin(3300, (VBATT_R1 + VBATT_R2) / VBATT_R2, &asigmoidal);
  tasks0.enableAll();
  writeDshot.enable();

  if (DEBUGS) serialStuff.enable();

  rp2040.resumeOtherCore();

  if (!logBegin()) {
    Serial.println("LittleFS mount failed!");
    //return;  // keep going even if logger is not working
  }
  Serial.println("Log FS prepared!");

  rp2040.wdt_begin(1000);
  Serial.println("Setup0 complete");
}

void setup1() {
  delay(1);
  Serial.println("Setup1 complete");
}

void loop() {
  tasks0.execute();
}

void loop1() {
  tasks1.execute();
}
// MAIN
void mainTaskCB() {                              //Main task
  float rudderTrim = float(-radio.rtrim) / 100;  // changed sign to match behavior
  bot.accelRadius = ACCEL_DIST + rudderTrim;

  bot.battVolts = battery.voltage();
  battState = getBattState();

  if (radio.swA > 0) bot.dir = REV;
  else bot.dir = FWD;

  if (radio.swD > 0) bot.invert = REV;
  else bot.invert = FWD;

  if (logIsFull()) {
    bool ok = logFlushToFile();
    Serial.printf("Buffer full, write:",
                  ok ? "OK." : "FAILED.");
  }

  if (radio.throttle <= 0) {
    driveMode = TANK;
    if (radio.swB == 1 && radio.swC == 1 && radio.swE == 1) driveMode = TRANSFER;  // only goes to transfer menu when all 3 switches set and no throttle
  }

  int dutyVal;
  if (radio.throttle > 0) dutyVal = radio.throttle;

  if (bot.dir == REV) dutyVal = -dutyVal;

  bot.spinDuty = dutyVal;

  switch (driveMode) {
    case TANK:
      if (radio.throttle > 0) driveMode = SPINUP;
      else {
        led.enable();
        meltyTask.disable();
        translate.disable();
        tankDrive(radio.steer, radio.fwdback);
      }

      break;
    case SPINUP:
      if (bot.rpm > 60) {
        driveMode = MELTY;
        led.disable();
      } else {
        bot.m1 = bot.spinDuty;
        bot.m2 = bot.spinDuty;
      }

      break;
    case MELTY:
      if (!meltyTask.isEnabled()) {
        meltyTask.setInterval(0);
        meltyTask.restart();
      }

      break;
    case TRANSFER:
      radio.failsafe = true;
      if (serialStuff.isEnabled()) serialStuff.disable();
      pixel.setPixelColor(0, WHITE);
      pixel.show();
      logMenu(2000);
      if (DEBUGS) serialStuff.enable();
      pixel.setPixelColor(0, GREEN);
      pixel.show();

      break;
    default:

      break;
  }
}

void meltyTaskCB() {                             //Melty task
  int steerVal = radio.steer * -1 * STEER_RATE;  // reverse direction per testing

  if (bot.dir == REV) steerVal = -steerVal;  //steering inverted when spinning backwards

  int period = SECOND_US / (bot.rpm / 60);     // microseconds per revolution, e.g 500usec/rev at 2000rpm
  if (period > SECOND_US) period = SECOND_US;  //maximum period of 1s to avoid divide by zero at low speeds
  period = period + steerVal;                  // add steer val to period to swing heading/trans

  heading.setInterval(degToMicros(period, HEADING_ANGLE));
  heading.restartDelayed(degToMicros(period, 90 - (HEADING_ANGLE / 2)));
  meltyTask.setIntervalNodelay(period, TASK_INTERVAL_RECALC);
  translate.setIntervalNodelay(period / TRANSLATE_STEPS, TASK_INTERVAL_RECALC);
  translate.restart();
}

void translateCB() {
  int m1, m2;

  if (radio.swE || bot.logging) {
    Log_t log;
    log.timestamp = micros();
    log.accel = bot.accel;
    log.rpm = bot.rpm;
    log.rssi = radio.rssi;
    log.m1 = bot.m1;
    log.m2 = bot.m2;
    log.accelZ = bot.accelZ;
    bot.logging = logAppend(log);  // will return false after 640 samples / 20 rotations
  }

  int i = translate.getRunCounter() - 1;
  float angle = ((2 * PI) / TRANSLATE_STEPS) * i;

  int dutyDelta = 255 - abs(bot.spinDuty);
  float magnitude = float(radio.fwdback) / 255;
  float cosineval = cos(angle) * dutyDelta * magnitude;

  m1 = abs(bot.spinDuty) + cosineval;
  m2 = abs(bot.spinDuty) - cosineval;

  //invert values and send to opposite motors in reverse to preserve translation direction in reverse
  if (bot.dir == REV) {
    bot.m1 = -constrain(m2, 1, 255);
    bot.m2 = -constrain(m1, 1, 255);
  } else {
    bot.m1 = constrain(m1, 1, 255);
    bot.m2 = constrain(m2, 1, 255);
  }
}

void headingCB() {  //Heading led task
  uint32_t COLOR;
  if (heading.isFirstIteration()) {
    COLOR = WHITE;
  } else COLOR = OFF;

  leds.fill(COLOR, 4, 6);
  leds.show();
}

void readRadioCB() {
  crsf->update();
  if (radio.failsafe == true) {  // wipe data if failsafe
    Radio_t emptyRadio;
    radio = emptyRadio;
  } else {
    radio.steer = map(crsf->rcToUs(crsf->getChannel(1)), 1000, 2000, -255, 255);
    radio.fwdback = map(crsf->rcToUs(crsf->getChannel(2)), 1000, 2000, -255, 255);
    radio.throttle = map(crsf->rcToUs(crsf->getChannel(3)), 1000, 2000, -50, 150);  //dutyVal set to positive range
    radio.rudder = crsf->rcToUs(crsf->getChannel(4));
    radio.swA = map(crsf->rcToUs(crsf->getChannel(5)), 1000, 2000, 0, 1);          //A left 2-way
    radio.swB = map(crsf->rcToUs(crsf->getChannel(6)), 1000, 2000, 0, 2);          //B left 3-way
    radio.swC = map(crsf->rcToUs(crsf->getChannel(7)), 1000, 2000, 0, 2);          //C right 3-way
    radio.p1 = map(crsf->rcToUs(crsf->getChannel(8)), 1000, 2000, -500, 500);      //right pot
    radio.swD = map(crsf->rcToUs(crsf->getChannel(9)), 1000, 2000, 0, 1);          //D right 2-way
    radio.swE = map(crsf->rcToUs(crsf->getChannel(10)), 1000, 2000, 0, 1);         //E left momentary
    radio.ch11 = crsf->rcToUs(crsf->getChannel(11));                               //ch11 LOG
    radio.rtrim = map(crsf->rcToUs(crsf->getChannel(12)), 1000, 2000, -500, 500);  //ch12 rudder trim
  }

  mainTask.restart();
}

void writeDshotCB() {
  uint16_t dshotValueMotor1 = 0;
  uint16_t dshotValueMotor2 = 0;

  if (radio.failsafe == false) {
    dshotValueMotor1 = pwmToDshot((bot.m1 * M1L_DIR));
    dshotValueMotor2 = pwmToDshot((bot.m2 * M2R_DIR));
  }

  esc1->sendThrottle(dshotValueMotor1);
  esc2->sendThrottle(dshotValueMotor2);
  rp2040.wdt_reset();
}

void readAccelCB() {
  sensors_event_t event;
  lis.getEvent(&event);  //1.5ms

  float y = abs((event.acceleration.y - accelOffsetY) / SENSORS_GRAVITY_STANDARD);  //convert to Gs
  float x = abs((event.acceleration.x - accelOffsetX) / SENSORS_GRAVITY_STANDARD);

  bot.accel = sqrt((y * y) + (x * x));                                            // diagonal vector
  bot.accelZ = (event.acceleration.z - accelOffsetZ) / SENSORS_GRAVITY_STANDARD;  // in Gs, offset

  if (bot.accel < 2) {
    bot.accel = 0;
    bot.rpm = 0;
  } else {
    bot.rpm = sqrt(bot.accel / (bot.accelRadius * 1.118e-6));
  }
}

void ledCB() {  //0,1 are bottom leds 2,3, status, 4-9 top leds.
  switch (battState) {
    case BATT_USB:
      leds.setPixelColor(2, BLUE);
      break;
    case BATT_25:
      leds.setPixelColor(2, RED);
      break;
    case BATT_50:
      leds.setPixelColor(2, ORANGE);
      break;
    case BATT_75:
      leds.setPixelColor(2, YELLOW);
      break;
    case BATT_100:
      leds.setPixelColor(2, GREEN);
      break;
    default:
      break;
  }

  leds.setPixelColor(3, (radio.failsafe ? RED : BLUE));  //blue for radio, red on failsafe

  if (driveMode == TRANSFER) {
    leds.setPixelColor(2, WHITE);
    leds.setPixelColor(3, WHITE);
  }

  rgbRainbow();
  leds.show();
}

void radioSetup() {
  // Initialise CRSF for Arduino.
  crsf = new CRSFforArduino(&Serial1);  //A0=RX A1=TX on qtrp2040  D6,D7 = Serial1 on rp2350xiao  0,1=Serial1 on WSrp2350Zero
  if (!crsf->begin()) {
    crsf->end();

    delete crsf;
    crsf = nullptr;

    Serial.println("CRSF for Arduino initialisation failed!");
    while (1) {
      delay(10);
    }
  }
  rcChannelCount = rcChannelCount > crsfProtocol::RC_CHANNEL_COUNT ? crsfProtocol::RC_CHANNEL_COUNT : rcChannelCount;
  crsf->setRcChannelsCallback(onReceiveRcChannels);
  crsf->setLinkStatisticsCallback(onLinkStatisticsUpdate);
  Serial.println("CRSF setup.");
}

void escSetup() {
  // make the DSHOTs
  esc1 = new BidirDShotX1(DSHOT1_PIN);  //  left, yellow
  esc2 = new BidirDShotX1(DSHOT2_PIN);  //  right, blue
    //arm ESCs
  uint16_t throttle = 0;
  esc1->sendThrottle(throttle);
  esc2->sendThrottle(throttle);
  Serial.println("ESCs setup");
  delay(500);
}

void accelerometerSetup() {
  if (!lis.begin_SPI(H3LIS331_CS, H3LIS331_SCK, H3LIS331_MISO, H3LIS331_MOSI)) {
    //if (! lis.begin_I2C()) {   // change this to 0x19 for alternative i2c address
    Serial.println("Couldnt start accel");
    delay(500);
    rp2040.reboot();  //Abort!
  }
  Serial.println("H3LIS331 found!");

  lis.setRange(H3LIS331_RANGE_400_G);
  lis.setDataRate(LIS331_DATARATE_100_HZ);  //LIS331_DATARATE_400_HZ ?
  lis.setLPFCutoff(LIS331_LPF_37_HZ);       // LIS331_LPF_37_HZ, LIS331_LPF_74_HZ, LIS331_LPF_292_HZ, LIS331_LPF_780_HZ

  // accel callibrate offsets
  int sampleCount = 150;
  float xSum = 0, ySum = 0, zSum = 0;
  for (int i = 0; i < sampleCount; i++) {
    sensors_event_t s;
    lis.getEvent(&s);
    xSum += s.acceleration.x;
    ySum += s.acceleration.y;
    zSum += s.acceleration.z;
    delayMicroseconds(2500);
  }
  accelOffsetX = xSum / sampleCount;
  accelOffsetY = ySum / sampleCount;
  accelOffsetZ = zSum / sampleCount;

  Serial.printf("\nCalibrated acccelerometer offsets %.3f %.3f %.3f \n", accelOffsetX / SENSORS_GRAVITY_STANDARD, accelOffsetY / SENSORS_GRAVITY_STANDARD, accelOffsetZ / SENSORS_GRAVITY_STANDARD);
}

void ledSetup() {  // builtin yellow, builtin NeoPixel, and indicator DotStar strip
  pixel.begin();   // single pixel on MCU
  leds.begin();    // LED strip

  Serial.println("LED check");
  const uint32_t colors[] = { RED, GREEN, BLUE, YELLOW, ORANGE, WHITE, OFF };
  for (uint32_t c : colors) {
    leds.fill(c);
    pixel.setPixelColor(0, c == OFF ? GREEN : c);  // pixel stays green at the end
    leds.show();
    pixel.show();
    if (c != OFF) delay(200);  // show off the lights
  }
  Serial.println("LEDs setup");
}

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels) {
  radio.pkt_time = micros();
  radio.failsafe = rcChannels->failsafe;
}

void onLinkStatisticsUpdate(serialReceiverLayer::link_statistics_t linkStatistics) {
  bot.radioHz = SECOND_US / (micros() - radio.rssi_time);
  radio.rssi_time = micros();
  radio.rssi = linkStatistics.rssi;
}

int pwmToDshot(int pwm) {  // -255,255 range
  int dshot = 0;
  pwm = constrain(pwm, -255, 255);

  int minpwm;
  if (driveMode == TANK) minpwm = 0;
  else {
    minpwm = 2;
    //avoid sending full stop signal
    if ((pwm > 0) && (pwm < minpwm)) return 1;
    if ((pwm < 0) && (pwm > -minpwm)) return 1001;
  }

  if (pwm > 0) {
    dshot = map(pwm, minpwm, 255, 1, 1000);
    dshot = constrain(dshot, 1, 1000);
  }
  if (pwm < 0) {
    dshot = map(abs(pwm), minpwm, 255, 1001, 2000);
    dshot = constrain(dshot, 1001, 2000);
  }

  return dshot;
}

int degToMicros(int interval, int deg) {
  interval = (interval / 360) * deg;
  return interval;
}

void rainbowSegment(Adafruit_DotStar &strip, uint16_t start, uint16_t count,
                    uint16_t firstHue = 0, int8_t reps = 1,
                    uint8_t saturation = 255, uint8_t brightness = 255) {
  uint16_t numPixels = strip.numPixels();
  if (count == 0 || start >= numPixels) return;
  if ((uint32_t)start + count > numPixels) {
    count = numPixels - start;
  }

  for (uint16_t i = 0; i < count; i++) {
    uint16_t hue = firstHue + (uint16_t)(((int32_t)i * 65536L / count) * reps);
    strip.setPixelColor(start + i, strip.ColorHSV(hue, saturation, brightness));
  }
}

void rgbRainbow() {
  static uint16_t hue;

  //Slow rainbow if not spinning, else draw persistence of vision rainbow
  if (driveMode == TANK) {
    static uint32_t lastMillis;
    uint32_t currentMillis = millis();

    hue = hue + (currentMillis - lastMillis) * 16;
    lastMillis = currentMillis;
  } else {
    int iteration = translate.getIterations() - 1;
    if (iteration >= TRANSLATE_STEPS) iteration = 0;
    hue = (65535 / TRANSLATE_STEPS) * iteration;
  }

  rainbowSegment(leds, 4, 6, hue);  //4,5,6,7,8,9
  rainbowSegment(leds, 0, 2, hue);  //0,1
}

void tankDrive(int s, int t) {
  s = s / 5;  // dampen response for controllability
  t = t / 6;
  if (bot.invert == REV) t = -t;

  bot.m1 = constrain(t - s, -255, 255);
  bot.m2 = -constrain(t + s, -255, 255);
}

BattState_t getBattState() {
  int level = battery.level();

  if (level == 0) return BATT_USB;
  if (level <= 25) return BATT_25;
  if (level <= 50) return BATT_50;
  if (level <= 75) return BATT_75;
  return BATT_100;
}

void serialStuffCB() {
  if (RADIO_DEBUG) {
    Serial.printf("RADIO:  FS%d %d ss%d st%d fr%d r%d A%d B%d C%d D%d E%d p%d\n", radio.failsafe, radio.pkt_time, radio.rssi, radio.steer, radio.fwdback, radio.rtrim, radio.swA, radio.swB, radio.swC, radio.swD, radio.swE, radio.p1);
  }
  if (TD_DEBUG) {
    Serial.printf("TD: %d %d sd%d loging:%d\n", bot.m1, bot.m2, bot.spinDuty, bot.logging);
  }
  if (MAIN_DEBUG) {
    Serial.printf("MAIN: G%3.1f R%2.2f Dir%d In%d w%4.1f hZ%d v%d %%%d\n", bot.accel, bot.accelRadius, bot.dir, bot.invert, bot.rpm, bot.radioHz, bot.battVolts, battery.level());
  }
}
