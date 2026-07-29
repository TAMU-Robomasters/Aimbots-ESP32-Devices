#include <Arduino.h>
#include <Wire.h>
#include "driver/twai.h"

// ESP32-S3 Supermini program that uses an INA260 to read, interpret, and communicate data via CAN
// Also calculates the chassis energy buffer assuming a 100W power limit 

static const int CAN2_TX_PIN = 4;
static const int CAN2_RX_PIN = 5;

static const int I2C_SDA_PIN = 8;
static const int I2C_SCL_PIN = 7;

static const uint8_t  INA260_ADDR = 0x40;
static const uint32_t I2C_CLOCK_HZ = 400000;    
static const uint32_t CAN_BITRATE  = 1000000;   

static const uint32_t CAN_ID_POWER_POLL_RTR = 0x354;
static const uint32_t CAN_ID_POWER_RESP     = 0x355;

static const uint32_t SENSOR_SAMPLE_PERIOD_US = 1000;

static const uint16_t POWER_LIMIT_W = 100; // generalized power limit (maybe communicate active power limit to esp in the future?) or compute buffer on dev board
static const uint16_t POWER_LIMIT_CW = POWER_LIMIT_W * 100;  // cW = 0.01 W/bit
static const uint16_t ENERGY_BUFFER_MAX_MJ = 60000;          // 60 J = 60000 mJ
static const uint32_t BUFFER_UPDATE_PERIOD_US = 100000;      // 100 ms, 10 Hz

#define ENABLE_DEBUG_PRINTS 0

// INA260 registers
static const uint8_t INA260_REG_CONFIG  = 0x00;
static const uint8_t INA260_REG_CURRENT = 0x01;
static const uint8_t INA260_REG_VBUS    = 0x02;
static const uint8_t INA260_REG_POWER   = 0x03;

static const uint16_t INA260_CONFIG_FAST_CONTINUOUS = 0x6007;

struct PowerPayloadRaw {
  uint16_t voltage_mV;
  int16_t  current_mA;
  uint16_t power_cW;
  uint16_t remaining_energy_mJ;
};

static PowerPayloadRaw latestPower = {0, 0, 0, ENERGY_BUFFER_MAX_MJ};
static uint16_t bufferEnergy_mJ = ENERGY_BUFFER_MAX_MJ;
static uint32_t nextSampleDueUs = 0;
static uint32_t lastBufferUpdateUs = 0;
static uint64_t bufferPowerSum_cW = 0;
static uint32_t bufferPowerSampleCount = 0;
static uint32_t sampleCount = 0;
static uint32_t pollCount = 0;
static uint32_t txFailCount = 0;

static twai_timing_config_t timingFor(uint32_t bitrate) {
  switch (bitrate) {
    case 250000:  return TWAI_TIMING_CONFIG_250KBITS();
    case 500000:  return TWAI_TIMING_CONFIG_500KBITS();
    case 1000000: return TWAI_TIMING_CONFIG_1MBITS();
    default:      return TWAI_TIMING_CONFIG_1MBITS();
  }
}

static int16_t clampToI16(int32_t value) {
  if (value > 32767) return 32767;
  if (value < -32768) return -32768;
  return (int16_t)value;
}

static uint16_t clampToU16(int32_t value) {
  if (value > 65535) return 65535;
  if (value < 0) return 0;
  return (uint16_t)value;
}

static void writeU16LE(uint8_t *dst, uint16_t value) {
  dst[0] = (uint8_t)(value & 0xFF);
  dst[1] = (uint8_t)((value >> 8) & 0xFF);
}

static void writeI16LE(uint8_t *dst, int16_t value) {
  writeU16LE(dst, (uint16_t)value);
}

static bool ina260Write16(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA260_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(value >> 8));      // INA260 uses MSB first for some reason idk
  Wire.write((uint8_t)(value & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool ina260Read16(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(INA260_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  const uint8_t got = Wire.requestFrom((int)INA260_ADDR, 2, true);
  if (got != 2) return false;

  const uint8_t msb = Wire.read();
  const uint8_t lsb = Wire.read();
  value = ((uint16_t)msb << 8) | lsb;
  return true;
}

static bool ina260InitFast() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  if (!ina260Write16(INA260_REG_CONFIG, INA260_CONFIG_FAST_CONTINUOUS)) {
    return false;
  }

  uint16_t cfg = 0;
  if (!ina260Read16(INA260_REG_CONFIG, cfg)) {
    return false;
  }

  return cfg == INA260_CONFIG_FAST_CONTINUOUS;
}

static bool updatePowerSample() {
  uint16_t rawCurrentU = 0;
  uint16_t rawVoltageU = 0;
  uint16_t rawPowerU = 0;

  if (!ina260Read16(INA260_REG_CURRENT, rawCurrentU)) return false;
  if (!ina260Read16(INA260_REG_VBUS, rawVoltageU)) return false;
  if (!ina260Read16(INA260_REG_POWER, rawPowerU)) return false;

  const int16_t rawCurrent = (int16_t)rawCurrentU;
  const uint16_t rawVoltage = rawVoltageU;
  const uint16_t rawPower_cW = rawPowerU; // INA260 power LSB is 10 mW = 0.01 W = centiwatts.

  // INA260 current and bus voltage LSBs are 1.25 mA and 1.25 mV.
  const int32_t current_mA = ((int32_t)rawCurrent * 5) / 4;
  const int32_t voltage_mV = ((int32_t)rawVoltage * 5) / 4;

  latestPower.voltage_mV = clampToU16(voltage_mV);
  latestPower.current_mA = clampToI16(current_mA);
  latestPower.power_cW   = rawPower_cW;

  bufferPowerSum_cW += rawPower_cW;
  bufferPowerSampleCount++;

  sampleCount++;
  return true;
}

static void updateEnergyBufferModel() {
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - lastBufferUpdateUs;

  if (elapsedUs < BUFFER_UPDATE_PERIOD_US) return;

  uint16_t modelPower_cW = latestPower.power_cW;
  if (bufferPowerSampleCount > 0) {
    modelPower_cW = (uint16_t)(bufferPowerSum_cW / bufferPowerSampleCount);
  }

  bufferPowerSum_cW = 0;
  bufferPowerSampleCount = 0;
  lastBufferUpdateUs = nowUs;

  const int32_t overLimit_cW = (int32_t)modelPower_cW - (int32_t)POWER_LIMIT_CW;
  const int32_t delta_mJ = (int32_t)(((int64_t)overLimit_cW * (int64_t)elapsedUs) / 100000LL);

  int32_t nextBuffer_mJ = (int32_t)bufferEnergy_mJ - delta_mJ;
  if (nextBuffer_mJ > ENERGY_BUFFER_MAX_MJ) nextBuffer_mJ = ENERGY_BUFFER_MAX_MJ;
  if (nextBuffer_mJ < 0) nextBuffer_mJ = 0;

  bufferEnergy_mJ = (uint16_t)nextBuffer_mJ;
  latestPower.remaining_energy_mJ = bufferEnergy_mJ;
}

static bool sendPowerFrame() {
  twai_message_t msg = {};
  msg.identifier = CAN_ID_POWER_RESP;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = 8;

  writeU16LE(&msg.data[0], latestPower.voltage_mV);
  writeI16LE(&msg.data[2], latestPower.current_mA);
  writeU16LE(&msg.data[4], latestPower.power_cW);
  writeU16LE(&msg.data[6], latestPower.remaining_energy_mJ);

  const esp_err_t err = twai_transmit(&msg, 0);
  if (err != ESP_OK) {
    txFailCount++;
    return false;
  }
  return true;
}

static void serviceCanPolls() {
  twai_message_t rx = {};

  while (twai_receive(&rx, 0) == ESP_OK) {
    if (!rx.extd && rx.rtr && rx.identifier == CAN_ID_POWER_POLL_RTR) {
      pollCount++;
      (void)sendPowerFrame();
    }
  }
}

static bool initCan() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN2_TX_PIN, (gpio_num_t)CAN2_RX_PIN, TWAI_MODE_NORMAL);

  g_config.rx_queue_len = 16;
  g_config.tx_queue_len = 8;

  twai_timing_config_t t_config = timingFor(CAN_BITRATE);
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

void setup() {
#if ENABLE_DEBUG_PRINTS
  Serial.begin(115200);
  delay(200);
#endif

  if (!ina260InitFast()) {
#if ENABLE_DEBUG_PRINTS
    Serial.println("INA260 init failed. Check SDA/SCL, 3.3V, GND, and I2C address.");
#endif
    while (true) delay(1000);
  }
  updatePowerSample();
  const uint32_t nowUs = micros();
  nextSampleDueUs = nowUs + SENSOR_SAMPLE_PERIOD_US;
  lastBufferUpdateUs = nowUs;

  if (!initCan()) {
#if ENABLE_DEBUG_PRINTS
    Serial.println("TWAI/CAN init failed.");
#endif
    while (true) delay(1000);
  }

#if ENABLE_DEBUG_PRINTS
  Serial.printf("INA260 fast CAN2 node ready. CAN=%lu poll=0x%03lX resp=0x%03lX I2C=%lu Hz\n",
                (unsigned long)CAN_BITRATE,
                (unsigned long)CAN_ID_POWER_POLL_RTR,
                (unsigned long)CAN_ID_POWER_RESP,
                (unsigned long)I2C_CLOCK_HZ);
#endif
}

void loop() {
  // Give CAN highest priority in the main loop.
  serviceCanPolls();

  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextSampleDueUs) >= 0) {
    (void)updatePowerSample();

    nextSampleDueUs += SENSOR_SAMPLE_PERIOD_US;
    if ((int32_t)(micros() - nextSampleDueUs) >= 0) {
      nextSampleDueUs = micros() + SENSOR_SAMPLE_PERIOD_US;
    }
  }

  updateEnergyBufferModel();

#if ENABLE_DEBUG_PRINTS
  static uint32_t lastPrintMs = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastPrintMs >= 1000) {
    lastPrintMs = nowMs;
    Serial.printf("samples=%lu polls=%lu txFail=%lu V=%u mV I=%d mA P=%u cW Ebuf=%u mJ\n",
                  (unsigned long)sampleCount,
                  (unsigned long)pollCount,
                  (unsigned long)txFailCount,
                  latestPower.voltage_mV,
                  latestPower.current_mA,
                  latestPower.power_cW,
                  latestPower.remaining_energy_mJ);
  }
#endif
}
