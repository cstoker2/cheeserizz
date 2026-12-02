//cheeseMelt_01.ino  use raspberry Pi Pico 2 on waveshare 2350 Tiny
#define versionIndex 03  //bump whenever tweaks made 12-01-2026
#include <PIO_DShot.h>
#include "CRSFforArduino.hpp"
#include <Adafruit_NeoPixel.h>
#include <SPI.h>
#include <Adafruit_H3LIS331.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_DotStar.h>
#include <SimpleKalmanFilter.h>
#include "RPi_Pico_TimerInterrupt.h"
#include "header.h"
//moved to header #define _TASK_MICRO_RES
#include <TaskScheduler.h>

Adafruit_NeoPixel pixel(1, NEOPIXEL_BUILTIN, NEO_GRB + NEO_KHZ800);
Adafruit_DotStar leds(NUMPIXELS, DATAPIN, CLOCKPIN, DOTSTAR_BRG);
SimpleKalmanFilter kalmanFilter(20, 20, 0.001);
Adafruit_H3LIS331 lis = Adafruit_H3LIS331();
CRSFforArduino *crsf = nullptr;
BidirDShotX1 *esc1;
BidirDShotX1 *esc2;

//core0
void readRadioCB();
void readAccelCB();
void mainTaskCB();
void ledCB();

Scheduler tasks0;

Task readRadio(0, TASK_FOREVER, &readRadioCB, &tasks0);
Task readAccel(10000, TASK_FOREVER, &readAccelCB, &tasks0);  //100ms
Task mainTask(0, TASK_ONCE, &mainTaskCB, &tasks0);
Task led(1000, TASK_FOREVER, &ledCB, &tasks0);

//core1
void meltyTaskCB();
void headingCB();
void translateCB();
void writeDshotCB();
void serialStuffCB();

Scheduler tasks1;

Task meltyTask(0, TASK_FOREVER, &meltyTaskCB, &tasks1);
Task heading(0, 2, &headingCB, &tasks1);
Task translate(0, TRANSLATE_STEPS, &translateCB, &tasks1);
Task writeDshot(200, TASK_FOREVER, &writeDshotCB, &tasks1);       //200us
Task serialStuff(200000, TASK_FOREVER, &serialStuffCB, &tasks1);  //0.2s

Melty_t rizz;
DriveMode_t driveMode = TANK;
Radio_t radio;
BattState_t battState;

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels);
void onLinkStatisticsUpdate(serialReceiverLayer::link_statistics_t);

void setup() {
  rp2040.idleOtherCore();
  // Initialise the serial port & wait for the port to open.
  Serial.begin(115200);
  delay(1000);
  Serial.print("cheeseMelt_01, index ");
  Serial.println(versionIndex);

  radioSetup();
  escSetup();
  accelerometerSetup();
  ledSetup();

  tasks0.enableAll();
  writeDshot.enable();
  if (RADIO_DEBUG || MAIN_DEBUG || TD_DEBUG) serialStuff.enable();

  rp2040.resumeOtherCore();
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
//Main task
void mainTaskCB() {
  float accelTrim = float(radio.rudder) / 100;
  rizz.accelRadius = ACCEL_DIST + accelTrim;
  rizz.battVolts = readBattVolts();
  battState = getBattState();

  if (radio.swD < 0) rizz.dir = REV;
  else rizz.dir = FWD;

  int dutyVal;
  if (radio.swB == 0) driveMode = TANK;
  if (radio.swB == 1) dutyVal = SPEED_LO;
  if (radio.swB == 2) dutyVal = SPEED_HI;
  if (rizz.dir == REV) dutyVal = -dutyVal;

  rizz.spinDuty = dutyVal;

  switch (driveMode) {
    case TANK:
      if (radio.swB != 0) driveMode = SPINUP;
      else {
        //analogWrite(PIN_HEADING, 0);  // heading led off
        for (int l = 0; l <= NUMPIXELS; l++) { leds.setPixelColor(l, OFF); }
        leds.show();
        meltyTask.disable();
        translate.disable();
        tankDrive(radio.steer, radio.fwdback);
      }

      break;
    case SPINUP:
      if (rizz.rpm > 60) driveMode = MELTY;
      else {
        rizz.m1 = rizz.spinDuty;
        rizz.m2 = rizz.spinDuty;
      }

      break;
    case MELTY:
      if (!meltyTask.isEnabled()) {
        meltyTask.setInterval(0);
        meltyTask.restart();
      }

      break;
    default:

      break;
  }
}

//Melty task
void meltyTaskCB() {
  int steerVal = radio.steer * STEER_RATE;

  if (rizz.dir == REV) steerVal = -steerVal;  //steering inverted when spinning backwards

  int period = SECOND_US / (rizz.rpm / 60);    // microseconds per revolution, e.g 500usec/rev at 2000rpm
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

  int i = translate.getRunCounter() - 1;
  float angle = ((2 * PI) / TRANSLATE_STEPS) * i;

  int dutyDelta = 255 - abs(rizz.spinDuty);
  float magnitude = float(radio.fwdback) / 255;
  float cosineval = cos(angle) * dutyDelta * magnitude;

  m1 = abs(rizz.spinDuty) + cosineval;
  m2 = abs(rizz.spinDuty) - cosineval;

  //invert values and send to opposite motors in reverse to preserve translation direction in reverse
  if (rizz.dir == REV) {
    rizz.m1 = -constrain(m2, 1, 255);
    rizz.m2 = -constrain(m1, 1, 255);
  } else {
    rizz.m1 = constrain(m1, 1, 255);
    rizz.m2 = constrain(m2, 1, 255);
  }
}

//heading led task
void headingCB() {
  uint32_t COLOR;
  if (heading.isFirstIteration()) {
    COLOR = BLUE + GREEN;
  } else COLOR = OFF;

  leds.fill(COLOR);
  //for (int l = 0; l <= NUMPIXELS; l++) { leds.setPixelColor(l, COLOR); }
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
    radio.throttle = crsf->rcToUs(crsf->getChannel(3));
    radio.rudder = crsf->rcToUs(crsf->getChannel(4));
    radio.swA = map(crsf->rcToUs(crsf->getChannel(5)), 1000, 2000, 0, 1);   //A left 2-way
    radio.swB = map(crsf->rcToUs(crsf->getChannel(6)), 1000, 2000, 0, 2);   //B left 3-way
    radio.swC = map(crsf->rcToUs(crsf->getChannel(7)), 1000, 2000, 0, 2);   //C right 3-way
    radio.p1 = crsf->rcToUs(crsf->getChannel(8));                           //right pot
    radio.swD = map(crsf->rcToUs(crsf->getChannel(9)), 1000, 2000, 0, 1);   //D right 2-way
    radio.ch10 = map(crsf->rcToUs(crsf->getChannel(6)), 1000, 2000, 0, 1);  //E left momentary
    radio.ch11 = crsf->rcToUs(crsf->getChannel(11));                        //ch11 G1
    radio.ch12 = crsf->rcToUs(crsf->getChannel(12));                        //ch12 G2
  }

  mainTask.restart();
}

void writeDshotCB() {
  uint16_t dshotValueMotor1 = 0;
  uint16_t dshotValueMotor2 = 0;

  if (radio.failsafe == false) {
    // dshotValueMotor1 = pwm2dshot(rizz.m1);
    // dshotValueMotor2 = pwm2dshot(rizz.m2);
    dshotValueMotor1 = pwmToDshot(rizz.m1);
    dshotValueMotor2 = pwmToDshot(rizz.m2);
  }

  esc1->sendThrottle(dshotValueMotor1);
  esc2->sendThrottle(dshotValueMotor2);
  rp2040.wdt_reset();
}

void readAccelCB() {
  sensors_event_t event;
  lis.getEvent(&event);  //1.5ms

  float y = abs((event.acceleration.y - accelOffsetX) / SENSORS_GRAVITY_STANDARD);  //convert to Gs
  float x = abs((event.acceleration.x - accelOffsetY) / SENSORS_GRAVITY_STANDARD);

  rizz.accel = sqrt((y * y) + (x * x));  // diagonal vector

  //if (rizz.accel < 2) {
  if (rizz.accel < 0.5) {
    rizz.accel = 0;
    rizz.rpm = 0;
  } else {
    rizz.rpm = sqrt(rizz.accel / (rizz.accelRadius * 1.118e-6));
  }
}

void ledCB() {
  if (battState == BATT_LOW) leds.fill(leds.Color(255, 0, 0));        //red if low bat
  else if (radio.failsafe == true) leds.fill(leds.Color(0, 0, 255));  //blue if lost connection
  else rgbRainbow();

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
  esc1 = new BidirDShotX1(DSHOT1_PIN);  //
  esc2 = new BidirDShotX1(DSHOT2_PIN);  //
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
  lis.setDataRate(LIS331_DATARATE_100_HZ);
  lis.setLPFCutoff(LIS331_LPF_37_HZ);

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

void ledSetup() {  // (builtin yellow, builtin Neopixel, and indicator dotstar led strip)
  pixel.begin();   // single pixel on MCU
  leds.begin();    // Initialize pins for output
  leds.show();     // LED Strips
  pixel.show();    // the first show() seems to get skipped? So use this one so the next one works.
  Serial.println("LED check");
  leds.fill(GREEN);                                // all green
  pixel.setPixelColor(0, pixel.Color(0, 250, 0));  //green
  leds.show();
  pixel.show();
  delay(500);                                    // show off the lights
  leds.fill(OFF);                                // all off
  pixel.setPixelColor(0, pixel.Color(0, 0, 0));  //off
  leds.show();
  pixel.show();
  Serial.println("LEDs setup");
}

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels) {
  radio.pkt_time = micros();
  radio.failsafe = rcChannels->failsafe;

  if (CRSF_DEBUG) {
    /* Print RC channels every 100 ms. */
    unsigned long thisTime = millis();
    static unsigned long lastTime = millis();

    /* Compensate for millis() overflow. */
    if (thisTime < lastTime) {
      lastTime = thisTime;
    }

    if (thisTime - lastTime >= 100) {
      lastTime = thisTime;

      Serial.print("RC Channels <");
      Serial.print("FS: ");
      Serial.print(rcChannels->failsafe);
      Serial.print(" ");
      // for (int i = 1; i <= rcChannelCount; i++) {
      for (int i = 1; i <= 8; i++) {  // only using 1st 8
        Serial.print(rcChannelNames[i - 1]);
        Serial.print(": ");
        Serial.print(crsf->rcToUs(crsf->getChannel(i)));

        if (i < rcChannelCount) {
          Serial.print(", ");
        }
      }
      Serial.println(">");
    }
  }
}

void onLinkStatisticsUpdate(serialReceiverLayer::link_statistics_t linkStatistics) {
  rizz.radioHz = SECOND_US / (micros()-radio.rssi_time);
  radio.rssi_time = micros();
  radio.rssi = linkStatistics.rssi;

  if (CRSF_DEBUG) {
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      Serial.print("Link Statistics: ");
      Serial.print("RSSI: ");
      Serial.print(linkStatistics.rssi);
      Serial.print(", Link Quality: ");
      Serial.print(linkStatistics.lqi);
      Serial.print(", Signal-to-Noise Ratio: ");
      Serial.print(linkStatistics.snr);
      Serial.print(", Transmitter Power: ");
      Serial.println(linkStatistics.tx_power);
    }
  }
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

// int pwm2dshot(int pwm_throttle) {  // maps  1500 +/- DEADBAND to 0, (1501,2000) to (0,1000), (1499,1000) to (1000,1999)
//   // DShot wants throttle 0 to 1999
//   // See: https://www.swallenhardware.io/battlebots/2019/4/20/a-developers-guide-to-dshot-escs
//   // library handles special commands via sendraw11bit.

//   if ((pwm_throttle <= 1500 + RADIO_DEADZONE) && (pwm_throttle >= 1500 - RADIO_DEADZONE)) {
//     return 0;
//   }

//   if (pwm_throttle > 1500 + RADIO_DEADZONE) {  //1500 to 2000
//     pwm_throttle = map(pwm_throttle, 1501, 2000, 0, 1000);
//     return min(pwm_throttle, 999);
//   }

//   // otherwise, pwm_throttle is 1000 to 1500 (negative direction)
//   pwm_throttle = map(pwm_throttle, 1000, 1499, 1000, 0);
//   return min((pwm_throttle), 999) + 1000;
// }

int degToMicros(int interval, int deg) {
  interval = (interval / 360) * deg;
  return interval;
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
  leds.rainbow(hue);
}

void tankDrive(int s, int t) {
  s = s / 5;  // dampen response for controllability
  t = t / 6;
  rizz.m1 = constrain(t + s, -255, 255);
  rizz.m2 = -constrain(t - s, -255, 255);
}

BattState_t getBattState() {
  int lowBattRst = LOW_BATT_MVOLTS + 400;
  static bool lowBattEvent;

  if (rizz.battVolts < LOW_BATT_MVOLTS) lowBattEvent = true;
  if (rizz.battVolts > lowBattRst) lowBattEvent = false;

  if (lowBattEvent) return BATT_LOW;
  else return BATT_OK;
}

int readBattVolts() {
  //int adc = analogRead(PIN_VBATT);
  int adc = 752;  //dummy val until wired up
  const int vRef = 3300;
  const uint16_t fsr = 1023;

  adc = adc * (vRef / fsr);

  adc = adc * (1 + (VBATT_R1 / VBATT_R2));
  return adc;
}

void serialStuffCB() {
  if (RADIO_DEBUG) {
    Serial.printf("RADIO:  F%d %d s%d st%d fr%d r%d A%d B%d C%d D%d p%d\n", radio.failsafe, radio.pkt_time, radio.rssi, radio.steer, radio.fwdback, radio.rudder, radio.swA, radio.swB, radio.swC, radio.swD, radio.p1);
  }
  if (TD_DEBUG) {
    Serial.printf("TD: %d %d\n", rizz.m1, rizz.m2);
  }
  if (MAIN_DEBUG) {
    Serial.printf("MAIN: G%f R%f w%f hZ%d\n", rizz.accel, rizz.accelRadius, rizz.rpm, rizz.radioHz);
  }
}

// bool LEDTimerHandler(struct repeating_timer *t) {
//   (void)t;
//   if (!ledInterruptsEnabled) return true;  // quick bypass option
//   static uint8_t i = 0;                    // steps through the pattern
//   rbit = (redState >> i) & 0x1;
//   gbit = (greenState >> i) & 0x1;
//   bbit = (blueState >> i) & 0x1;
//   volatile uint32_t sumbits = rbit * RED + gbit * GREEN + bbit * BLUE;
//   leds.clear();  // do we have to clear?
//   for (int k = 0; k <= NUMPIXELS; k++) { leds.setPixelColor(k, sumbits); }
//   leds.show();
//   i = (i + 1) & 0xF;

//   if (DEBUG_TIMERS) {
//     ledHz = 1000000.0 / (micros() - ledMicros);
//     ledMicros = micros();
//   }
//   return true;
// }

// void setThrottle(float throttle1, float throttle2) {

//   motor1Throttle = throttleToPWM(throttle1 * MOTOR1_DIRECTION);
//   motor2Throttle = throttleToPWM(throttle2 * MOTOR2_DIRECTION);
// }

// int throttleToPWM(float throttle) {
//   throttle = constrain(throttle, -1.0, 1.0);

//   // Linear interpolation: output = min + (input - inputMin) * (outputMax - outputMin) / (inputMax - inputMin)
//   float pwmFloat = 1000.0 + (throttle - (-1.0)) * (2000.0 - 1000.0) / (1.0 - (-1.0));

//   return (int)pwmFloat;
// }

// void TankDrive() {
//   float x = stickHoriz / 6.0;  // Reduced to 16% for less twitchy steering
//   float y = -stickVert / 5.0;  // had to add neg to get drive correct.
//   float m1 = y + x;            // Left motor
//   float m2 = y - x;            // Right motor

//   m1 = modulateThrottle(m1, 0);
//   m2 = modulateThrottle(m2, 1);

//   setThrottle(m1, m2);
// }

// void updateInputs() {
//   int horiz = crsf->rcToUs(crsf->getChannel(1));
//   int vert = crsf->rcToUs(crsf->getChannel(2));

//   stickVert = (vert - 1500) / 500.0;
//   stickHoriz = (horiz - 1500) / 500.0;
//   stickAngle = -atan2(stickHoriz, stickVert) / (2 * PI);
//   stickLength = sqrt(sq(stickVert) + sq(stickHoriz));
//   stickLength = min(stickLength, 1.0);
//   if (stickLength < 0.05) {
//     stickAngle = 0;
//     stickLength = 0;
//   }
//   throttle = crsf->rcToUs(crsf->getChannel(3));
//   throttle = (throttle - 1000) / 1000.0;  // normalize to [0-1]
//   rudderInput = crsf->rcToUs(crsf->getChannel(4));
//   inputToggleL = crsf->rcToUs(crsf->getChannel(6));
//   inputToggleR = crsf->rcToUs(crsf->getChannel(7));
//   inputPot = crsf->rcToUs(crsf->getChannel(8));

//   if (inputToggleR > 1600) {  // switch up = leds
//     ledOffset = (inputPot - 1500) / 1000.0;
//   }
//   if (inputToggleR < 1400) {  // switch down = radius
//     radiusInput = inputPot;
//   }

//   rudderInput = map(rudderInput, 1000, 2000, -300, 300);                // rudder can change by =/- 5mm
//   radiusSize = map(radiusInput + rudderInput, 1000, 2000, 2000, 4000);  // 20mm to 40mm range
//   radiusSize = radiusSize / 100000.0;

//   kalmanQ = inputToggleL;  // should be 1000, 1500 or 2000

//   kalmanQ = constrain(kalmanQ, 1000, 2000);
//   kalmanQ = map(kalmanQ, 1000, 2000, 0, 3);
//   kalmanQ = 0.5 + (1.0 / pow(10, kalmanQ));
//   kalmanFilter.setProcessNoise(kalmanQ);

//   aux6 = crsf->rcToUs(crsf->getChannel(10));
//   aux6 = constrain(aux6, 1000, 2000);
//   aux6 = (aux6 - 950) / 500.0;  // should be 0.1-2.1 float value.
//   aux7 = crsf->rcToUs(crsf->getChannel(11));
//   aux7 = (aux7 - 1000) / 1000.0;  // 0-1.0 float value
// }

// void setPattern(uint16_t r, uint16_t g, uint16_t b) {
//   redState = g;
//   greenState = r;
//   blueState = b;
// }

// float normalize(float phase, float minVal = -0.5, float maxVal = 0.5) {
//   // Normalize to 0-1 range first
//   phase = fmod(phase, 1.0);
//   if (phase < 0) phase += 1.0;

//   // Then shift to desired range
//   if (minVal != 0 || maxVal != 1.0) {
//     if (phase > maxVal && phase <= 1.0) phase -= 1.0;
//     if (phase < minVal) phase += 1.0;
//   }

//   return phase;
// }

// float calculateW() {  // probably takes more than 310us to get sensor data
//   // Get accelerometer data
//   sensors_event_t s;
//   lis.getEvent(&s);

//   // // 1. Validate raw accelerations, if non number or inf then just use default minimum value
//   // if (isnan(s.acceleration.x) || isinf(s.acceleration.x)) {
//   //   if (DEBUG_HOTLOOP) Serial.printf(" Bad X-accel: %.2f\n", s.acceleration.x);
//   //   return RPS_THRESHOLD * 2 * PI;  // Return safe value in radians/sec
//   // }

//   // if (isnan(s.acceleration.y) || isinf(s.acceleration.y)) {
//   //   if (DEBUG_HOTLOOP) Serial.printf(" Bad Y-accel: %.2f\n", s.acceleration.y);
//   //   return RPS_THRESHOLD * 2 * PI;  // Return safe value in radians/sec
//   // }

//   // 2. Apply calibration offsets
//   float z = s.acceleration.z - accelOffsetZ;
//   float x = fabs(1.4142 * (s.acceleration.x - accelOffsetX));  // radial component of X
//   float y = fabs(1.4142 * (s.acceleration.y - accelOffsetY));  // radial component of Y

//   // 3a. Update Kalman filter with calibrated value
//   //float spinAccel = kalmanFilter.updateEstimate(z);
//   // 3b. plain sensor reading instead of kalman
//   float spinAccel = (x + y) * 0.5;  // average values
//   estimated_accel = spinAccel;      // Store for telemetry


//   // 4. Check accelerometer data after filtering - remove negatives, non-number and inf values
//   if ((spinAccel <= 0) || isnan(spinAccel) || isinf(spinAccel)) {
//     if (DEBUG_HOTLOOP) Serial.printf(" Invalid accel data: %1.2f\n", spinAccel);
//     return RPS_THRESHOLD * 2 * PI;  // Fallback to safe value in radians/sec
//   }

//   // 5. Check radius size
//   if (radiusSize <= 0 || isnan(radiusSize) || isinf(radiusSize)) {
//     if (DEBUG_HOTLOOP) Serial.printf(" Invalid radius: %.4f\n", radiusSize);
//     return RPS_THRESHOLD * 2 * PI;  // Fallback to safe value in radians/sec
//   }

//   // 6. Calculate w (angular velocity in radians/sec)
//   float w = sqrt(spinAccel / radiusSize);

//   // 7. Calculate RPS for compatibility with existing code
//   float rps = w / (2 * PI);

//   // 8. keep track of maximum rps
//   if (rps > maxRPS) {
//     maxRPS = rps;
//   }

//   lastRPS = rps;  // Store for telemetry and other uses

//   // 9. Ensure w does not fall below threshold
//   if (w < RPS_THRESHOLD * 2 * PI) {
//     w = RPS_THRESHOLD * 2 * PI;
//   }

//   return w;
// }

// void updatePhaseTracking(float w) {  // whenever called it updates currentPhase by adding w*dT and keeping track of last update time.
//   // Get current time
//   unsigned long now = micros();

//   // Calculate time since last update
//   unsigned long deltaTime = now - lastPhaseUpdate;

//   // Skip if this is the first call or after a long delay
//   if (lastPhaseUpdate == 0 || deltaTime > 100000) {  // 100ms
//     lastPhaseUpdate = now;
//     previousW = w;
//     return;
//   }

//   // Trapezoidal integration: use average of current and previous angular velocity
//   float deltaAngle = (w + previousW) * 0.5f * deltaTime * 0.000001f;

//   // Update continuous phase
//   continuousPhase += deltaAngle / (2 * PI);

//   // Keep phase in 0.0-1.0 range
//   continuousPhase = normalize(continuousPhase, 0, 1.0);

//   // Store for next iteration
//   previousW = w;
//   lastPhaseUpdate = now;
// }

// void MeltybrainDrive1() {
//   // Calculate initial angular velocity (w)
//   float W = calculateW();
//   updatePhaseTracking(W);

//   // Calculate expected revolution time based on angular velocity
//   unsigned long exitDurationMicros = (unsigned long)((2.0 * PI / W) * 1000000);

//   ledInterruptsEnabled = false;  // Bypass LED interrupt action

//   // Track hot loop iterations for diagnostic purposes
//   int32_t hotLoopCount = 0;
//   // track loop entry time
//   unsigned long usLoopStartTime = micros();

//   // HOT LOOP
//   while (true) {
//     // Get current time
//     unsigned long currentTimeMicros = micros();

//     if (DEBUG_HOTHZ) {  // timing this loop
//       hotHz = 1000000.0 / (currentTimeMicros - hotMicros);
//       hotMicros = currentTimeMicros;
//     }

//     // Exit conditions
//     if (throttle < ZERO_THROTTLE_THRESHOLD || (currentTimeMicros - usLoopStartTime) > 2000000) {
//       if (DEBUG_HOTLOOP) Serial.println(" Throttle zero or Timeout");
//       break;
//     }

//     if ((currentTimeMicros - usLoopStartTime) > exitDurationMicros) {  // one revolution time elapsed
//       break;
//     }

//     // Update angular velocity and phase tracking
//     W = calculateW();
//     updatePhaseTracking(W);

//     hotLoopCount++;  // Count iterations of the hot loop

//     float forwardPhase = normalize(continuousPhase + stickAngle, -0.5, 0.5);
//     float backwardPhase = normalize(continuousPhase + stickAngle + 0.5, -0.5, 0.5);
//     //float ledPhase = normalize(continuousPhase + stickAngle + ledOffset, -0.5, 0.5);
//     float ledPhase = normalize(continuousPhase + ledOffset, -0.5, 0.5);  // try fixed leds

//     float cos_ph1 = cos(forwardPhase * 2 * PI);
//     float cos_ph2 = cos(backwardPhase * 2 * PI);
//     float cos_led = cos(ledPhase * 2 * PI);

//     float widthScale = max(stickLength, throttle);
//     // float th1 = max(0, (cos_ph1 * TRANSL_STRENGTH * stickLength) + throttle);
//     //float th2 = max(0, (cos_ph2 * TRANSL_STRENGTH * stickLength) + throttle);
//     float th1 = max(0, (cos_ph1 * aux6 * stickLength) + throttle);  // try with adjustable strength pulse
//     float th2 = max(0, (cos_ph2 * aux6 * stickLength) + throttle);

//     if (DEBUG_HOTLOOP) {
//       Serial.print(" th1:");
//       Serial.println(th1);
//     }
//     setThrottle(th1, -th2);  // -th2 because of CW spin direction (really? seems sus...)


//     bool LEDOn = cos_led > 0.7071 * (1.4 - widthScale * 0.9);  // Magic numbers for ~45deg arc
//     uint32_t COLOR = LEDOn * BLUE + LEDOn * GREEN;
//     float currentRPS = W / (2 * PI);
//     if (currentRPS <= RPS_THRESHOLD) { COLOR = LEDOn * BLUE; }  // just BLUE if below threshold
//     for (int l = 0; l <= NUMPIXELS; l++) { leds.setPixelColor(l, COLOR); }
//     leds.show();
//   }

//   ledInterruptsEnabled = true;  // Resume LED interrupt action
// }

// void loop() {
//   static bool meltyMode = false;
//   static bool tankMode = false;
//   static int i, j = 0;
//   static uint32_t lastTime = 0;
//   j++;
//   if (j % 250 == 0) { pulse = !pulse; }  //led blink every 250 reads (1/4 sec?)

//   crsf->update();
//   updateInputs();

//   if (FAILSAFE == true) {
//     pixel.setPixelColor(0, 255, 0, 0);  // red
//     setPattern(LED_PATTERN_RADIO_ERROR);
//     setThrottle(0, 0);
//   } else {
//     pixel.setPixelColor(0, 0, 255, 0);  //green
//     setPattern(LED_PATTERN_LOWRPS);
//   }

//   meltyMode = (throttle > ZERO_THROTTLE_THRESHOLD);
//   tankMode = (throttle < ZERO_THROTTLE_THRESHOLD);

//   if (tankMode && !FAILSAFE) {  // Tank mode
//     setPattern(LED_PATTERN_CYCLE);
//     TankDrive();
//   } else if (meltyMode && !FAILSAFE) {  // Melty mode
//     setPattern(LED_PATTERN_OFF);
//     MeltybrainDrive1();
//   } else {  //error shouldn't be here
//   }

//   delayMicroseconds(200);

//   //rpm++;                            // eRPM = RPM * poles/2
//   if (millis() - lastTime > 100) {  // run 10hz stuff, mainly display
//     lastTime = millis();
//     if (DEBUG_TIMERS) {  // serial stuff
//       Serial.print(" sensHz: ");
//       Serial.print(sensHz);
//       Serial.print("\tledHz: ");
//       Serial.print(ledHz);
//       Serial.print("\tdshotHz: ");
//       Serial.println(dshotHz);
//     }
//     if (DEBUG_SERIAL) {
//       Serial.print(" FS: ");
//       Serial.print(FAILSAFE);
//       Serial.print(" sensHz: ");
//       Serial.print(sensHz);
//       Serial.print(" hotHz: ");
//       Serial.print(hotHz);
//       Serial.print(" T1: ");
//       Serial.print(motor1Throttle);
//       Serial.print(" T2: ");
//       Serial.print(motor2Throttle);
//       Serial.print(" lastRPS: ");
//       Serial.print(lastRPS);
//       Serial.printf(" Rmm: %.1f ", radiusSize * 1000);
//       Serial.print(" Led: ");
//       Serial.print(ledOffset);
//       Serial.print(" estAcc: ");
//       Serial.print(estimated_accel);
//       Serial.print(" X: ");
//       Serial.print(accel_event.acceleration.x - accelOffsetX);
//       Serial.print(" Y: ");
//       Serial.print(accel_event.acceleration.y - accelOffsetY);
//       Serial.print(" Z: ");
//       Serial.println(accel_event.acceleration.z - accelOffsetZ);
//     }
//     i = !i;

//     if (TELEMETRY) {
//       if (dumpMode) {
//         // Populate telemVal with logged data
//         dumpLoggedData();

//         // Send telemetry
//         for (int k = 0; k < 8; k++) {
//           if (k == 0) {
//             // Index 0: uint32_t format
//             Serial2.printf("%s,%lu", telemDumpLbl[k], (uint32_t)telemVal[k]);
//           } else {
//             // Indices 1-7: float format
//             Serial2.printf("%s,%f", telemDumpLbl[k], telemVal[k]);
//           }
//           if (k < 7) {
//             Serial2.print(",");
//           } else {
//             Serial2.print("\n");
//           }
//         }

//       } else {
//         // Normal mode telemetry
//         telemVal[0] = micros();                                     // u32: microsecond timestamp
//         telemVal[1] = radiusSize * 1000.0;                          // f: radius in mm
//         telemVal[2] = ledOffset;                                    // f: LED offset
//         telemVal[3] = hotHz;                                        // f: hot loop frequency
//         telemVal[4] = aux6;                                         // f: mix fraction (aux6)
//         telemVal[5] = kalmanQ;                                      // f: kalman Q parameter
//         telemVal[6] = lastRPS * 60.0;                               // f: RPM
//         telemVal[7] = (accel_event.acceleration.x - accelOffsetX);  // f: accel X (up/down)

//         // Send telemetry
//         for (int k = 0; k < 8; k++) {
//           if (k == 0) {
//             // Index 0: uint32_t format
//             Serial2.printf("%s,%lu", telemLbl[k], (uint32_t)telemVal[k]);
//           } else {
//             // Indices 1-7: float format
//             Serial2.printf("%s,%f", telemLbl[k], telemVal[k]);
//           }
//           if (k < 7) {
//             Serial2.print(",");
//           } else {
//             Serial2.print("\n");
//           }
//         }
//       }
//     }

//     pixel.show();  // display pixel
//     //digitalWrite(PIN_LED, pulse);  //send led pin
//   }
// }
