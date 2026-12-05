#include <Arduino.h>
#include <sys/_stdint.h>

#define _TASK_MICRO_RES   //microsecond scheduler resolution
#define RADIO_DEADZONE 8  // formerly called DEADBAND
#define SPEED_LO 100      //out of 255 = 40%
#define SPEED_HI 140      //out of 255 = 55%
#define STEER_RATE 10     //5 too slow
#define ACCEL_DIST 33.5
#define HEADING_ANGLE 45
#define LED_BRIGHTNESS 255
//#define BATT_SENSE_PIN 26  // voltage divider resistors: (45000 + 4600) / 4600 = ratio
#define PIN_VBATT 27
#define VBATT_R1 45000
#define VBATT_R2 4600
#define LOW_BATT_MVOLTS 9000

#define M1L_DIR -1  //reverse individual motor directions
#define M2R_DIR 1

#define TRANSLATE_STEPS 32
#define SECOND_US 1000000

//DEBUGGING
#define CRSF_DEBUG 0   // show all crf channels and link stat on serialusb
#define TD_DEBUG 1     // tankdrive debug output toggle
#define RADIO_DEBUG 1  // radio debug output toggle
#define MAIN_DEBUG 1   // main task debug output toggle

// #define TIMER_INTERRUPT_DEBUG 0      // activate print debugs in isr
// #define _TIMERINTERRUPT_LOGLEVEL_ 0  //4  // Don't define _TIMERINTERRUPT_LOGLEVEL_ > 0. Only for special ISR debugging only. Can hang the system.

#define NUMPIXELS 10  // Number of LEDs in dotstar strip 8 top, 2 bot

//waveshare ro2350-zero pins:
#define NEOPIXEL_BUILTIN 16  // ? ws2812 miso

// Dotstar LEDS:
#define DATAPIN 4
#define CLOCKPIN 5

// Used for  SPI of accelerometer
#define H3LIS331_SCK 6   //  SCL
#define H3LIS331_MISO 7  // SA0
#define H3LIS331_MOSI 8  //  SDA
#define H3LIS331_CS 9    //  CS

//Waveshare Serial1 Pins:
//Tx=0, Rx =1

//DSHOT
#define DSHOT1_PIN 2  //Left, Yellow
#define DSHOT2_PIN 3  //Right, Blue

//colors: rgb
#define RED 0xFF0000
#define GREEN 0x00FF00
#define BLUE 0x0000FF
#define WHITE 0xFFFFFF
#define OFF 0x000000
#define ORANGE 0x5AFF00

struct Radio_t {           //pocket
  int16_t steer = 0;       //ch1
  int16_t fwdback = 0;     //ch2
  int16_t throttle = 0;    //ch3
  int16_t rudder = 0;      //ch4
  int16_t swA = 0;         //ch5 swA left 2-way
  int16_t swB = 0;         //ch6 left 3-way
  int16_t swC = 0;         //ch7 right 3-way
  int16_t p1 = 0;          //ch8 right pot
  int16_t swD = 0;         //ch9 right 2-way
  int16_t swE = 0;         //ch10 left momentary
  int16_t ch11 = 0;        //ch11
  int16_t rtrim = 0;       //ch12 rudder trim
  int16_t ch13 = 0;        //ch13
  int16_t ch14 = 0;        //ch14
  int16_t rssi = 0;        //rssi
  bool failsafe = true;    //failsafe
  uint32_t pkt_time = 0;   // timestamp
  uint32_t rssi_time = 0;  // timestamp
};

enum SpinDir_t {
  FWD,
  REV,
};

struct Melty_t {
  SpinDir_t dir;
  SpinDir_t invert;
  int spinDuty;
  int m1;
  int m2;
  int battVolts;
  float accel;
  float rpm;
  float accelRadius;
  int radioHz;
  bool logging;
};

enum DriveMode_t {
  TANK,
  SPINUP,
  MELTY,
  TRANSFER
};

enum BattState_t {
  BATT_OK,
  BATT_LOW,
};

// struct Log_t {
//   uint32_t timestamp;
//   float accel;
//   int rssi;
//   int m1;
//   int m2;
// };

//CRSF Channel Names:
int rcChannelCount = crsfProtocol::RC_CHANNEL_COUNT;
const char *rcChannelNames[] = {
  "A",      //1
  "E",      //2
  "T",      //3
  "R",      //4
  "--",     //5
  "sB",     //6
  "sC",     //7
  "p1",     //8
  "sE",     //9
  "Aux6",   //10
  "Aux7",   //11
  "Aux8",   //12
  "Aux9",   //13
  "Aux10",  //14
  "Aux11",  //15
  "Aux12"   //16
};

//initial acceleration offsets
float accelOffsetX;
float accelOffsetY;
float accelOffsetZ;
float estimated_accel;  // for kalman filter

// Variables to store inputs
volatile float kalmanQ = 0.01;     // rateparam for kalman
volatile float kalmanInput = 0.0;  // input placeholder

//#endif
