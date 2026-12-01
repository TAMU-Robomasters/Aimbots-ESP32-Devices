#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>

// ESP32-S3 program for the flight stick style custom controller
// Handles reading digital and analog inputs, packages them into the standardized 30 byte CC payload
// and communicates with the Client using 0x302 cmd id frames.

// Debug
static const bool DEBUG_MODE = true;        // set false for max performance
static const uint32_t DEBUG_PRINT_MS = 100; // debug print interval

// I2C / ADS1115
static const uint8_t ADS_ADDR1 = 0x48;  


//OJ:the ADDR pin on ADC sets esp32 I2C communication adress
//you can wire up to 4 ADCs on same ESP32 I2C bus
//wiring ADDR pin to these sets adress: GND (Ground): 0x48 (Default address), VDD / VCC (Power): 0x49, SDA (Data line): 0x4A, SCL (Clock line): 0x4B

//OJ:adding a second ADC address
static const uint8_t ADS_ADDR2 = 0x49;  

//OJ:adding a third ADC address
static const uint8_t ADS_ADDR3 = 0x4A;  

static const int I2C_SDA_PIN = 8;           
static const int I2C_SCL_PIN = 9;           
static const uint32_t I2C_HZ = 400000;     

static const adsGain_t ADS_GAIN = GAIN_ONE;
static const uint16_t ADS_SPS = 250;       

//OJ: channels on ADC for the joystick values from potentimeters: A0,A1,A2,A3
//OJ: J1X_CH and J1Y_CH is for the joystick for x and y motion
static const uint8_t J1X_CH = 0;
static const uint8_t J1Y_CH = 1;
static const uint8_t J2X_CH = 2;
static const uint8_t J2Y_CH = 3; 



//OJ:channels on second ADC for robotic movments
static const uint8_t RB3 = 0;
static const uint8_t RB4 = 1;
static const uint8_t RB5 = 2;
static const uint8_t RB6 = 3;

//OJ: channels on third ADC for the 2nd camerajoystick;
static const uint8_t RB1 = 0;
static const uint8_t RB2 = 1;
static const uint8_t GRP = 2;




// Calibration sample count for joystick init
static const uint16_t CAL_SAMPLES = 2000;

//OJ:setpoint buttons, each button will correspond to a row/column on membrane switch module (3x3) or we can do (4x4) if we need more setpoints
static const int ROW0_PIN = 10;  
static const int ROW1_PIN = 11;  
static const int ROW2_PIN = 12; 
static const int ROW3_PIN = 13; 

static const int COL0_PIN = 14;  
static const int COL1_PIN = 15;  
static const int COL2_PIN = 16; 
static const int COL3_PIN = 17;   

static const int rowPins[4] = {ROW0_PIN, ROW1_PIN, ROW2_PIN, ROW3_PIN};
static const int colPins[4] = {COL0_PIN, COL1_PIN, COL2_PIN, COL3_PIN};

//OJ: default setPoint (custom controller mode)
static uint8_t selectedSetPoint = 0;

//OJ: 3-way switch module for spin to win modes
static const int SW_UP_PIN = 18;  
static const int SW_DOWN_PIN = 21;

//OJ: adding 4 digital buttons
static const int BTN1=1;
static const int BTN2=2;
static const int BTN3=5;
static const int BTN4=6;





// UART to RoboMaster client (through your RS232/FTDI chain)
static const int UART_TX_PIN = 43;  //OJ: modify based on which ESP32 pin
static const int UART_RX_PIN = 44;
static const uint32_t RM_BAUD = 115200; // client laptop baud

// send rate
static const uint32_t SEND_PERIOD_MS = 33; // ~30Hz (client max)

// stick deadbands
//OJ: might have to change these values?
static int16_t DEAD_J1X = 75;
static int16_t DEAD_J1Y = 75;
static int16_t DEAD_J2X = 250;
static int16_t DEAD_J2Y = 250;

// max and min ADC readout for each joystick direction (used for centering)
//OJ: might have to change these values?
static int32_t J1X_POS_FULL_COUNTS = 5300;
static int32_t J1X_NEG_FULL_COUNTS = 5069;
static int32_t J1Y_POS_FULL_COUNTS = 7400;
static int32_t J1Y_NEG_FULL_COUNTS = 5600;

static int32_t J2X_POS_FULL_COUNTS = 8500;
static int32_t J2X_NEG_FULL_COUNTS = 9500;
static int32_t J2Y_POS_FULL_COUNTS = 8500;
static int32_t J2Y_NEG_FULL_COUNTS = 9500;


#define USE_NEOPIXEL 1
#if USE_NEOPIXEL
  #include <Adafruit_NeoPixel.h>
  static const int NEOPIXEL_PIN = 48;
  static Adafruit_NeoPixel pixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
#endif

// Custom-controller payload format
// 30-byte bitstream, LSB-first in each byte:
// [j1x:12][j1y:12][j2x:12][j2y:12][a1:12][a2:12][b1][b2][b3][b4][sw1][sw2][arm1..arm6:12 each]

//OJ:[arm1][arm2][arm3][arm4][arm5][arm6] = 6*12 bits = 72 bits = 9 bytes out of 30.
static const int PAYLOAD_LEN = 30;

// DJI comms protocol serial framing
static const uint16_t CMD_ID_0302 = 0x0302;
static uint8_t seq_num = 0;

// CRC because UART is silly
static const uint8_t CRC8_INIT = 0xFF;
static const uint16_t CRC16_INIT = 0xFFFF;

// CRC8 table
static const uint8_t CRC8_TAB[256] = {
  0x00,0x5e,0xbc,0xe2,0x61,0x3f,0xdd,0x83,0xc2,0x9c,0x7e,0x20,0xa3,0xfd,0x1f,0x41,
  0x9d,0xc3,0x21,0x7f,0xfc,0xa2,0x40,0x1e,0x5f,0x01,0xe3,0xbd,0x3e,0x60,0x82,0xdc,
  0x23,0x7d,0x9f,0xc1,0x42,0x1c,0xfe,0xa0,0xe1,0xbf,0x5d,0x03,0x80,0xde,0x3c,0x62,
  0xbe,0xe0,0x02,0x5c,0xdf,0x81,0x63,0x3d,0x7c,0x22,0xc0,0x9e,0x1d,0x43,0xa1,0xff,
  0x46,0x18,0xfa,0xa4,0x27,0x79,0x9b,0xc5,0x84,0xda,0x38,0x66,0xe5,0xbb,0x59,0x07,
  0xdb,0x85,0x67,0x39,0xba,0xe4,0x06,0x58,0x19,0x47,0xa5,0xfb,0x78,0x26,0xc4,0x9a,
  0x65,0x3b,0xd9,0x87,0x04,0x5a,0xb8,0xe6,0xa7,0xf9,0x1b,0x45,0xc6,0x98,0x7a,0x24,
  0xf8,0xa6,0x44,0x1a,0x99,0xc7,0x25,0x7b,0x3a,0x64,0x86,0xd8,0x5b,0x05,0xe7,0xb9,
  0x8c,0xd2,0x30,0x6e,0xed,0xb3,0x51,0x0f,0x4e,0x10,0xf2,0xac,0x2f,0x71,0x93,0xcd,
  0x11,0x4f,0xad,0xf3,0x70,0x2e,0xcc,0x92,0xd3,0x8d,0x6f,0x31,0xb2,0xec,0x0e,0x50,
  0xaf,0xf1,0x13,0x4d,0xce,0x90,0x72,0x2c,0x6d,0x33,0xd1,0x8f,0x0c,0x52,0xb0,0xee,
  0x32,0x6c,0x8e,0xd0,0x53,0x0d,0xef,0xb1,0xf0,0xae,0x4c,0x12,0x91,0xcf,0x2d,0x73,
  0xca,0x94,0x76,0x28,0xab,0xf5,0x17,0x49,0x08,0x56,0xb4,0xea,0x69,0x37,0xd5,0x8b,
  0x57,0x09,0xeb,0xb5,0x36,0x68,0x8a,0xd4,0x95,0xcb,0x29,0x77,0xf4,0xaa,0x48,0x16,
  0xe9,0xb7,0x55,0x0b,0x88,0xd6,0x34,0x6a,0x2b,0x75,0x97,0xc9,0x4a,0x14,0xf6,0xa8,
  0x74,0x2a,0xc8,0x96,0x15,0x4b,0xa9,0xf7,0xb6,0xe8,0x0a,0x54,0xd7,0x89,0x6b,0x35
};

// CRC16 table
static const uint16_t CRC16_TAB[256] = {
  0x0000,0x1189,0x2312,0x329b,0x4624,0x57ad,0x6536,0x74bf,0x8c48,0x9dc1,0xaf5a,0xbed3,0xca6c,0xdbe5,0xe97e,0xf8f7,
  0x1081,0x0108,0x3393,0x221a,0x56a5,0x472c,0x75b7,0x643e,0x9cc9,0x8d40,0xbfdb,0xae52,0xdaed,0xcb64,0xf9ff,0xe876,
  0x2102,0x308b,0x0210,0x1399,0x6726,0x76af,0x4434,0x55bd,0xad4a,0xbcc3,0x8e58,0x9fd1,0xeb6e,0xfae7,0xc87c,0xd9f5,
  0x3183,0x200a,0x1291,0x0318,0x77a7,0x662e,0x54b5,0x453c,0xbdcb,0xac42,0x9ed9,0x8f50,0xfbef,0xea66,0xd8fd,0xc974,
  0x4204,0x538d,0x6116,0x709f,0x0420,0x15a9,0x2732,0x36bb,0xce4c,0xdfc5,0xed5e,0xfcd7,0x8868,0x99e1,0xab7a,0xbaf3,
  0x5285,0x430c,0x7197,0x601e,0x14a1,0x0528,0x37b3,0x263a,0xdecd,0xcf44,0xfddf,0xec56,0x98e9,0x8960,0xbbfb,0xaa72,
  0x6306,0x728f,0x4014,0x519d,0x2522,0x34ab,0x0630,0x17b9,0xef4e,0xfec7,0xcc5c,0xddd5,0xa96a,0xb8e3,0x8a78,0x9bf1,
  0x7387,0x620e,0x5095,0x411c,0x35a3,0x242a,0x16b1,0x0738,0xffcf,0xee46,0xdcdd,0xcd54,0xb9eb,0xa862,0x9af9,0x8b70,
  0x8408,0x9581,0xa71a,0xb693,0xc22c,0xd3a5,0xe13e,0xf0b7,0x0840,0x19c9,0x2b52,0x3adb,0x4e64,0x5fed,0x6d76,0x7cff,
  0x9489,0x8500,0xb79b,0xa612,0xd2ad,0xc324,0xf1bf,0xe036,0x18c1,0x0948,0x3bd3,0x2a5a,0x5ee5,0x4f6c,0x7df7,0x6c7e,
  0xa50a,0xb483,0x8618,0x9791,0xe32e,0xf2a7,0xc03c,0xd1b5,0x2942,0x38cb,0x0a50,0x1bd9,0x6f66,0x7eef,0x4c74,0x5dfd,
  0xb58b,0xa402,0x9699,0x8710,0xf3af,0xe226,0xd0bd,0xc134,0x39c3,0x284a,0x1ad1,0x0b58,0x7fe7,0x6e6e,0x5cf5,0x4d7c,
  0xc60c,0xd785,0xe51e,0xf497,0x8028,0x91a1,0xa33a,0xb2b3,0x4a44,0x5bcd,0x6956,0x78df,0x0c60,0x1de9,0x2f72,0x3efb,
  0xd68d,0xc704,0xf59f,0xe416,0x90a9,0x8120,0xb3bb,0xa232,0x5ac5,0x4b4c,0x79d7,0x685e,0x1ce1,0x0d68,0x3ff3,0x2e7a,
  0xe70e,0xf687,0xc41c,0xd595,0xa12a,0xb0a3,0x8238,0x93b1,0x6b46,0x7acf,0x4854,0x59dd,0x2d62,0x3ceb,0x0e70,0x1ff9,
  0xf78f,0xe606,0xd49d,0xc514,0xb1ab,0xa022,0x92b9,0x8330,0x7bc7,0x6a4e,0x58d5,0x495c,0x3de3,0x2c6a,0x1ef1,0x0f78
};

static uint8_t crc8_calc(const uint8_t* msg, size_t len) {
  uint8_t crc = CRC8_INIT;
  while (len--) crc = CRC8_TAB[crc ^ *msg++];
  return crc;
}
static inline uint16_t crc16_update(uint16_t crc, uint8_t ch) {
  return (uint16_t)((crc >> 8) ^ CRC16_TAB[(crc ^ ch) & 0xFF]);
}

static Adafruit_ADS1115 ads1;

//OJ: added a second and third
static Adafruit_ADS1115 ads2;
static Adafruit_ADS1115 ads3;



static int16_t zeroCounts[4] = {0, 0, 0, 0};

static uint8_t payload[PAYLOAD_LEN] = {0};
static uint8_t txFrame[5 + 2 + PAYLOAD_LEN + 2]; // header(5) + cmd(2) + payload + crc16(2)

static void setLedRGB(uint8_t r, uint8_t g, uint8_t b) {
#if USE_NEOPIXEL
  pixel.setPixelColor(0, pixel.Color(r, g, b));
  pixel.show();
#endif
}

// Input struct
struct InputSnapshot {
  int16_t adcRaw[4];     // raw ADS counts
  int32_t adcDelta[4];   // raw - zero
  int16_t joyMapped[4];  // mapped after scaling+deadband
  
  bool swUp;
  bool swDown;
  bool sw1;
  bool sw2;

  
  int16_t gripper;

  bool regSpin;
  bool sinSpin;
  bool boostMode;
  bool btn4;

  uint8_t setPoint;

  int16_t robo_arm1;
  int16_t robo_arm2;
  int16_t robo_arm3;
  int16_t robo_arm4;
  int16_t robo_arm5;
  int16_t robo_arm6;
  
};

static void buildPayloadAndSnapshot(InputSnapshot& s);
static void debugPrintInputs(const InputSnapshot& s);

static InputSnapshot lastInputs = {};

// Bit packing (LSB-first per byte)
static void writeBitsLE(uint8_t* out, uint16_t bitOffset, uint32_t value, uint8_t bitLen) {
  for (uint8_t i = 0; i < bitLen; i++) {
    const uint16_t b = bitOffset + i;
    const uint16_t byteIdx = b / 8;
    const uint8_t bitIdx = (uint8_t)(b % 8);
    const uint8_t bit = (uint8_t)((value >> i) & 0x01);
    out[byteIdx] = (uint8_t)((out[byteIdx] & (uint8_t)~(1u << bitIdx)) | (bit << bitIdx));
  }
}

static uint16_t packSigned12(int16_t v) {
  if (v > 1024) v = 1024;
  if (v < -1024) v = -1024;
  return (uint16_t)(v & 0x0FFF);
}

static int16_t applyDeadband(int16_t v, int16_t db) {
  if (v > -db && v < db) return 0;
  return v;
}

static int16_t mapCountsToStickBiased(int32_t delta, int32_t posFullCounts, int32_t negFullCounts) {
  if (posFullCounts < 1) posFullCounts = 1;
  if (negFullCounts < 1) negFullCounts = 1;

  const int32_t fullCounts = (delta >= 0) ? posFullCounts : negFullCounts;
  int32_t scaled = (delta * 1024L) / fullCounts;

  if (scaled > 1024) scaled = 1024;
  if (scaled < -1024) scaled = -1024;
  return (int16_t)scaled;
}

//OJ:this function is to get the setpoints
static void scanSetPoints() {
  for (int row = 0; row < 4; row++) {


    //THIS CODE DRIVES THE ROW LOW

    digitalWrite(rowPins[row], LOW); //makes ONE row electrically low
   
    // Activate one row at a time
    pinMode(rowPins[row], OUTPUT); //that row is now outputting low
    

    
    //PRESSING BUTTON CONNECTS THE SPECIFIC ROW TO THE SPECIFIC COLUMN

      for (int col = 0; col < 4; col++) {
        if (digitalRead(colPins[col]) == LOW) {  //if the button selected is on the current row and column, the column will be low since the row is electrically connected to column
            selectedSetPoint= row * 4 + col; //stores 0-15 depending on what setpoint
        }
      }
      // Deactivate the row
      pinMode(rowPins[row], INPUT); //that row is no longer a LOW
  }
}

static void updateRoboticArmAngles(InputSnapshot& s,int16_t one, int16_t two, int16_t three, int16_t four, int16_t five, int16_t six){
  s.robo_arm1=one;
  s.robo_arm2=two;
  s.robo_arm3=three;
  s.robo_arm4=four;
  s.robo_arm5=five;
  s.robo_arm6=six;
}

static void buildPayloadAndSnapshot(InputSnapshot& s) {
  memset(payload, 0, PAYLOAD_LEN);

  // Raw ADC
//OJ: the readADC_singleEneded() is a funciton provided by ADC library
//OJ: it takes the channel number as a parameter, and returns its voltage from the potentiomter as a digital value.
  s.adcRaw[0] = ads1.readADC_SingleEnded(J1X_CH);
  s.adcRaw[1] = ads1.readADC_SingleEnded(J1Y_CH);
  s.adcRaw[2] = ads1.readADC_SingleEnded(J2X_CH);
  s.adcRaw[3] = ads1.readADC_SingleEnded(J2Y_CH);


  
  
  
  // Delta
  s.adcDelta[0] = (int32_t)s.adcRaw[0] - zeroCounts[0];
  s.adcDelta[1] = (int32_t)s.adcRaw[1] - zeroCounts[1];
  s.adcDelta[2] = (int32_t)s.adcRaw[2] - zeroCounts[2];
  s.adcDelta[3] = (int32_t)s.adcRaw[3] - zeroCounts[3];

  //OJ:im adding this to get potValues for joints, and converting those raw ADC values to voltages.
  s.robo_arm1=ads3.readADC_SingleEnded(RB1);
  s.robo_arm2=ads3.readADC_SingleEnded(RB2);
  s.robo_arm3=ads2.readADC_SingleEnded(RB3);
  s.robo_arm4=ads2.readADC_SingleEnded(RB4);
  s.robo_arm5=ads2.readADC_SingleEnded(RB5);
  s.robo_arm6=ads2.readADC_SingleEnded(RB6);
  
  //OJ:this function gets the correct setpoint
  scanSetPoints();
  s.setPoint = selectedSetPoint;

  //OJ: choosing angles based on setpoint, if setpoint is 0 then follow custom controller potentiometer values
  
  switch (s.setPoint){
    case 1:                          //OJ: updating robotic arm angles if setpoint is 1
      updateRoboticArmAngles(s, 0, 10, 20, 30, 40, 50);
      break;
    case 2:
      updateRoboticArmAngles(s, 10, 20, 30, 40, 50, 60);
      break;
    case 3:
      updateRoboticArmAngles(s, 20, 30, 40, 50, 60, 70);
      break;
    case 4:
      updateRoboticArmAngles(s, 30, 40, 50, 60, 70, 80);
      break;
    case 5:
      updateRoboticArmAngles(s, 40, 50, 60, 70, 80, 90);
      break;
    case 6:
      updateRoboticArmAngles(s, 0, 0, 10, 20, 30, 40);
      break;
    case 7:
      updateRoboticArmAngles(s, 10, 10, 20, 30, 40, 50);
      break;
    case 8:
      updateRoboticArmAngles(s, 20, 20, 30, 40, 50, 60);
      break;
    case 9:
      updateRoboticArmAngles(s, 30, 30, 40, 50, 60, 70);
      break;
    case 10:
      updateRoboticArmAngles(s, 40, 40, 50, 60, 70, 80);
      break;
    case 11:
      updateRoboticArmAngles(s, 50, 50, 60, 70, 80, 90);
      break;
    case 12:
      updateRoboticArmAngles(s, 0, 20, 40, 60, 80, 90);
      break;
    case 13:
      updateRoboticArmAngles(s, 10, 30, 50, 70, 90, 80);
      break;
    case 14:
      updateRoboticArmAngles(s, 20, 40, 60, 80, 70, 50);
      break;
    case 15:
      updateRoboticArmAngles(s, 30, 50, 70, 90, 60, 40);
      break;
    default:   //if setpoint is 0, do nothing to the angles
      break; 

  }


  //OJ: Hero robot has it has: Delta = ADC raw value - ADC zero value
  //OJ: For engineer, i might not need Delta bc im using potentiomters to represent joint angles,


//OJ: i might not need any of this deadband stuff because im not using joysticks.
  // Map + deadband
  int16_t j1x = applyDeadband(
      mapCountsToStickBiased(s.adcDelta[0], J1X_POS_FULL_COUNTS, J1X_NEG_FULL_COUNTS),
      DEAD_J1X);
  int16_t j1y = applyDeadband(
      mapCountsToStickBiased(s.adcDelta[1], J1Y_POS_FULL_COUNTS, J1Y_NEG_FULL_COUNTS),
      DEAD_J1Y);
  int16_t j2x = applyDeadband(
      mapCountsToStickBiased(s.adcDelta[2], J2X_POS_FULL_COUNTS, J2X_NEG_FULL_COUNTS),
      DEAD_J2X);
  int16_t j2y = applyDeadband(
      mapCountsToStickBiased(s.adcDelta[3], J2Y_POS_FULL_COUNTS, J2Y_NEG_FULL_COUNTS),
      DEAD_J2Y);

  s.joyMapped[0] = j1x;
  s.joyMapped[1] = j1y;
  s.joyMapped[2] = j2x;
  s.joyMapped[3] = j2y;

  //OJ: joyMapped is the final values for joysticsk

  
 


    

  
  s.swUp   = (digitalRead(SW_UP_PIN) == LOW);
  s.swDown = (digitalRead(SW_DOWN_PIN) == LOW);

  s.gripper = ads3.readADC_SingleEnded(GRP);

  s.regSpin = (digitalRead(BTN1) == LOW);
  s.sinSpin = (digitalRead(BTN2) == LOW);
  s.boostMode = (digitalRead(BTN3) == LOW);
  s.btn4 = (digitalRead(BTN4) == LOW);

  //OJ: if sw1 is 1, the switch is up; if sw2 is 1, the switch is down; if both sw1 and sw2 is 0, the switch is neutral
  s.sw1 = s.swUp && !s.swDown;     
  s.sw2 = s.swDown && !s.swUp;


  //OJ: data being passed into 30-byte payload which will be sent client computer
  //OJ: writebetsLE(what array(payload), bit offset(starting bit position),value, bitsize )
  //OJ: robotic arm joint is 12 bits; x and y motion is 12 bits each; sw1 is 1 bit;sw2 is 1 bit
  
  writeBitsLE(payload,  0, packSigned12(j1x), 12);
  writeBitsLE(payload, 12, packSigned12(j1y), 12);
  writeBitsLE(payload,  24, packSigned12(j2x), 12);
  writeBitsLE(payload, 36, packSigned12(j2y), 12);
  writeBitsLE(payload, 48, s.gripper, 12);
  writeBitsLE(payload, 60, 0, 12); //analog2 (val not used)
  
  writeBitsLE(payload, 72, s.regSpin ? 1 : 0, 1);
  writeBitsLE(payload, 73, s.sinSpin ? 1 : 0, 1);
  writeBitsLE(payload, 74, s.boostMode ? 1 : 0, 1);
  writeBitsLE(payload, 75, s.btn4 ? 1 : 0, 1);

  writeBitsLE(payload, 76, s.sw1 ? 1 : 0, 1);
  writeBitsLE(payload, 77, s.sw2 ? 1 : 0, 1);
  

  //OJ:might have to add a function over robotic arm to see how digital values can be read in 12 bits
  writeBitsLE(payload, 78, s.robo_arm1, 12);
  writeBitsLE(payload, 90, s.robo_arm2, 12);
  writeBitsLE(payload, 102, s.robo_arm3, 12);
  writeBitsLE(payload, 114, s.robo_arm4, 12);
  writeBitsLE(payload, 126, s.robo_arm5, 12);
  writeBitsLE(payload, 138, s.robo_arm6, 12);

}

static void debugPrintInputs(const InputSnapshot& s) {
  if (!DEBUG_MODE) return;

  static uint32_t lastDbg = 0;
  const uint32_t now = millis();
  if (now - lastDbg < DEBUG_PRINT_MS) return;
  lastDbg = now;

  Serial.printf(
    "ADC raw: [%d %d %d %d]  zero: [%d %d %d %d]  delta: [%ld %ld %ld %ld]\n",
    (int)s.adcRaw[0], (int)s.adcRaw[1], (int)s.adcRaw[2], (int)s.adcRaw[3],
    (int)zeroCounts[0], (int)zeroCounts[1], (int)zeroCounts[2], (int)zeroCounts[3],
    (long)s.adcDelta[0], (long)s.adcDelta[1], (long)s.adcDelta[2], (long)s.adcDelta[3]
  );

  Serial.printf(
    "Stick: j1(%d,%d) j2(%d,%d) j3(%d,%d) j4(%d,%d) Gripper(%d) RegularSpin(%d) SinusoidalSpin(%d) BoostMode(%d) btn4(%d) sw(up=%d dn=%d -> sw1=%d sw2=%d) RoboticArm1(%d) RoboticArm2(%d) RoboticArm3(%d) RoboticArm4(%d) RoboticArm5(%d) RoboticArm6(%d) \n",
    (int)s.joyMapped[0], (int)s.joyMapped[1],(int)s.joyMapped[2], (int)s.joyMapped[3], (int)s.gripper, s.regSpin ? 1 : 0, s.sinSpin ? 1 : 0, s.boostMode ? 1 : 0,s.btn4 ? 1 : 0,s.swUp ? 1 : 0, s.swDown ? 1 : 0, s.sw1 ? 1 : 0, s.sw2 ? 1 : 0, 
    (int)s.robo_arm1, (int)s.robo_arm2, (int)s.robo_arm3, (int)s.robo_arm4, (int)s.robo_arm5, (int)s.robo_arm6
     
  );
}

// frame: SOF(0xA5) + dataLen(2) + seq(1) + crc8(1) + cmd(2) + payload(30) + crc16(2)
static void send0302Frame() {
  //OJ: here data (payload) is being passed from esp 32 to ttl/client through UART. 
  const uint16_t dataLen = PAYLOAD_LEN; // 30

  txFrame[0] = 0xA5;
  txFrame[1] = (uint8_t)(dataLen & 0xFF);
  txFrame[2] = (uint8_t)((dataLen >> 8) & 0xFF);
  txFrame[3] = seq_num++;

  txFrame[4] = crc8_calc(txFrame, 4);

  txFrame[5] = (uint8_t)(CMD_ID_0302 & 0xFF);
  txFrame[6] = (uint8_t)((CMD_ID_0302 >> 8) & 0xFF);

  memcpy(&txFrame[7], payload, PAYLOAD_LEN);

  uint16_t crc = CRC16_INIT;
  for (int i = 0; i < 5; i++) crc = crc16_update(crc, txFrame[i]);
  for (int i = 0; i < 2 + PAYLOAD_LEN; i++) crc = crc16_update(crc, txFrame[5 + i]);

  const int crcPos = 7 + PAYLOAD_LEN;
  txFrame[crcPos + 0] = (uint8_t)(crc & 0xFF);
  txFrame[crcPos + 1] = (uint8_t)((crc >> 8) & 0xFF);

  const int totalLen = 5 + 2 + PAYLOAD_LEN + 2;
  Serial1.write(txFrame, totalLen);
}

// calibration sequence
//OJ: this gets the avg reading from ADC for a particular channel (A0, A1, A2, A3)
//OJ:this function is being used to set the 0 value currently/deault.
static int16_t readChanAvg(uint8_t ch, uint16_t samples,Adafruit_ADS1115& adc) {
  int32_t sum = 0;
  for (uint16_t i = 0; i < samples; i++) {
    sum += adc.readADC_SingleEnded(ch);
  }
  return (int16_t)(sum / (int32_t)samples);
}

static void calibrateZeros() {
  setLedRGB(255, 0, 0); // red LED during calibration
  zeroCounts[0] = readChanAvg(J1X_CH, CAL_SAMPLES,ads1);
  zeroCounts[1] = readChanAvg(J1Y_CH, CAL_SAMPLES,ads1);
  zeroCounts[2] = readChanAvg(J2X_CH, CAL_SAMPLES,ads1);
  zeroCounts[3] = readChanAvg(J2Y_CH, CAL_SAMPLES,ads1);
  setLedRGB(0, 255, 0); // green LED when ready
}


void setup() {
#if USE_NEOPIXEL
  pixel.begin();
  pixel.setBrightness(255);
#endif
  setLedRGB(255, 0, 0);

  if (DEBUG_MODE) {
    Serial.begin(115200);
    delay(200);
    Serial.println("DEBUG_MODE enabled");
  }


  
  for (int row = 0; row < 4; row++) {
    pinMode(rowPins[row], INPUT);
  }


  //OJ: pullup means that if its not pressed, it's high by default; if it's pressed, it's low
  for (int col = 0; col < 4; col++) {
    pinMode(colPins[col], INPUT_PULLUP);  
  }

  pinMode(SW_UP_PIN, INPUT_PULLUP);
  pinMode(SW_DOWN_PIN, INPUT_PULLUP);

  pinMode(BTN1, INPUT_PULLUP);
  pinMode(BTN2, INPUT_PULLUP);
  pinMode(BTN3, INPUT_PULLUP);
  pinMode(BTN4, INPUT_PULLUP);

  
  

  Serial1.begin(RM_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_HZ);


  //OJ:.begin() initializes communication w/ ADC based on I2C address.
  if (!ads1.begin(ADS_ADDR1)) {
    while (true) {
      setLedRGB(255, 0, 0);
      delay(200);
    }
  }

    //OJ:added for second ADC
  if (!ads2.begin(ADS_ADDR2)) {
    while (true) {
      //OJ:may have to change this?
      
      setLedRGB(255, 0, 0);
      delay(200);
    }
  }

  if (!ads3.begin(ADS_ADDR3)) {
    while (true) {
      //OJ:may have to change this?

      setLedRGB(255, 0, 0);
      delay(200);
    }
  }
  

  ads1.setGain(ADS_GAIN);
  ads1.setDataRate(ADS_SPS);

  //OJ:added for second ADC
  ads2.setGain(ADS_GAIN);
  ads2.setDataRate(ADS_SPS);

  //OJ:added for third ADC
  ads3.setGain(ADS_GAIN);
  ads3.setDataRate(ADS_SPS);




  calibrateZeros();
}

void loop() {
  static uint32_t lastSend = 0;
  const uint32_t now = millis();

  if (now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;

    buildPayloadAndSnapshot(lastInputs);
    send0302Frame();
    debugPrintInputs(lastInputs);
  }
}
