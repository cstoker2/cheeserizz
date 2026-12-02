#include <Arduino.h>
#include <sys/_stdint.h>
#define _TASK_MICRO_RES  //microsecond scheduler resolution


// #ifndef MELTY_H
// #define MELTY_H
#define RADIO_DEADZONE 8  // formerly called DEADBAND
#define SPEED_LO 100  //out of 255 = 40%
#define SPEED_HI 140  //out of 255 = 55%
#define STEER_RATE 5
#define ACCEL_DIST 19
#define HEADING_ANGLE 45
#define LED_BRIGHTNESS 255

#define TRANSLATE_STEPS 32
#define SECOND_US   1000000

//DEBUGGING
#define CRSF_DEBUG 0  // show all crf channels and link stat on serialusb

#define TIMER_INTERRUPT_DEBUG 0      // activate print debugs in isr
#define _TIMERINTERRUPT_LOGLEVEL_ 0  //4  // Don't define _TIMERINTERRUPT_LOGLEVEL_ > 0. Only for special ISR debugging only. Can hang the system.

#define TELEMETRY 0      // send serial2 data for espnow module
#define DEBUG_HOTLOOP 0  // debugs in calculateW, other melty loop unctions
#define DEBUG_HOTHZ 1    // debugs counts hz of loop
#define DEBUG_SERIAL 1   // Serial debug output toggle
#define DEBUG_TIMERS 0   // Serial debug output most hZ toggle
#define DEBUG_ACCEL 1    // Serial debug output sensHz toggle
#define DEBUG_HLTELEM 0  // Serial debug of hot loop telemetry statuses toggle

#define NUMPIXELS 10  // Number of LEDs in dotstar strip 8 top, 2 bot

//waveshare ro2350-zero pins:
#define NEOPIXEL_BUILTIN 16  // ? ws2812 miso
//#define NEOPIXEL_POWER 23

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

// LED pattern definitions
#define LED_PATTERN_ERROR 0xDEDE, 0x0000, 0x0000           // Red flashing sos
#define LED_PATTERN_RADIO_ERROR 0xF0F0, 0x0000, 0x0000     // Red flashing
#define LED_PATTERN_THROTTLE_ERROR 0x0000, 0xF0F0, 0x0F0F  // blue green flashing
#define LED_PATTERN_CALIBRATION 0x5555, 0x5555, 0x0000     // Yellow (R+G) fast
#define LED_PATTERN_GREEN_S 0x0000, 0xFFFF, 0x0000         // solid green
#define LED_PATTERN_GREEN_F 0x0000, 0x0F0F, 0x0000         // Flash green
#define LED_PATTERN_OFF 0x0000, 0x0000, 0x0000             // off // also need to disable led interrupt in meltymode
#define LED_PATTERN_CYCLE 0x0000, 0x0F0c, 0xc0F0           // cycles gb
#define LED_PATTERN_LOWRPS 0x0000, 0x0F0F, 0xF0F0          // gb flash

struct Radio_t {           //pocket
  int16_t steer = 0;       //ch1
  int16_t fwdback = 0;     //ch2
  int16_t throttle = 0;    //ch3
  int16_t rudder = 0;      //ch4
  int16_t ch5 = 0;         //ch5 swA left 2-way
  int16_t swB = 0;         //ch6 left 3-way
  int16_t swC = 0;         //ch7 right 3-way
  int16_t p1 = 0;          //ch8 right pot
  int16_t swD = 0;         //ch9 right 2-way
  int16_t ch10 = 0;        //ch10 left momentary
  int16_t ch11 = 0;        //ch11
  int16_t ch12 = 0;        //ch12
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
  int spinDuty;
  int m1;
  int m2;
  int battVolts;
  float accel;
  float rpm;
  float accelRadius;
};

enum DriveMode_t {
  TANK,
  SPINUP,
  MELTY,
};

enum BattState_t {
  BATT_OK,
  BATT_LOW,
};

//Variables:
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
float estimated_accel;            // for kalman filter

// Variables to store inputs
volatile float kalmanQ = 0.01;      // rateparam for kalman
volatile float kalmanInput = 0.0;   // input placeholder

// Phase tracking variables
static float continuousPhase = 0.0f;       // Current phase position (0.0-1.0)
static float previousW = 0.0f;             // Previous angular velocity for trapezoidal integration
static unsigned long lastPhaseUpdate = 0;  // Timestamp of last phase update (microseconds)

//LED states (16-bit values) for flash sequences
volatile bool ledInterruptsEnabled = true;
volatile uint16_t redState = 0xAAAA;    // 1010101010101010 Example pattern for red (alternates on/off)
volatile uint16_t greenState = 0x0F0F;  // 0000111100001111 Example pattern for green (on/off in 128ms blocks)
volatile uint16_t blueState = 0xFFFF;   // 1111111111111111 Example pattern for blue (always on)
volatile uint8_t rbit;
volatile uint8_t gbit;
volatile uint8_t bbit;


