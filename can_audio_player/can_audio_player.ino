#include <Arduino.h>
#include "driver/twai.h"
#include <DFRobotDFPlayerMini.h>

// ESP32-S3 Supermini program that plays sound effects through an amp+speaker setup based on CAN packets 

static const int CAN2_TX_PIN = 4;
static const int CAN2_RX_PIN = 5;


static const int MP3_RX_PIN = 1;  
static const int MP3_TX_PIN = 2; 


static const uint32_t CAN_BITRATE = 1000000;

static const uint32_t CAN_ID_AUDIO_CMD = 0x352;
static const uint32_t CAN_ID_AUDIO_STATUS_RESERVED = 0x353;

#define ENABLE_DEBUG_PRINTS 0

#define PLAY_PLAYER_START_ON_BOOT 0

static const uint16_t STOP_TO_PLAY_GAP_MS = 0;

static const uint8_t DEFAULT_VOLUME = 20;  
static const uint8_t DEFAULT_EQ = 5;       // 0 normal, 1 pop, 2 rock, 3 jazz, 4 classic, 5 bass

enum SoundId : uint8_t {
  SOUND_STOP          = 0,

  SOUND_PLAYER_START  = 1,
  SOUND_STARTUP       = 2,
  SOUND_IMU_HEATING   = 3,
  SOUND_SHOOT         = 4,
  SOUND_SPIN          = 5,
  SOUND_WIN           = 6,
  SOUND_LOSE          = 7,
  SOUND_CV_TARGET     = 8,
  SOUND_TAUNT1        = 9,
  SOUND_TAUNT2        = 10,
  SOUND_TAUNT3        = 11,
  SOUND_SONG1         = 12,
  SOUND_SONG2         = 13,
  SOUND_SONG3         = 14,
  SOUND_SFX1          = 15,
  SOUND_SFX2          = 16,
  SOUND_SFX3          = 17
};

static const uint8_t FIRST_SOUND_ID = 1;
static const uint8_t LAST_SOUND_ID  = 17;

// With /mp3/0001.mp3, /mp3/0002.mp3, etc
// sound ID directly maps to track number
static uint16_t soundIdToTrack(uint8_t soundId) {
  if (soundId >= FIRST_SOUND_ID && soundId <= LAST_SOUND_ID) {
    return soundId;
  }
  return 0;
}

static const char *soundName(uint8_t soundId) {
  switch (soundId) {
    case SOUND_STOP:         return "stop";
    case SOUND_PLAYER_START: return "player_start";
    case SOUND_STARTUP:      return "startup_sound";
    case SOUND_IMU_HEATING:  return "imu_heating";
    case SOUND_SHOOT:        return "shoot";
    case SOUND_SPIN:         return "spin";
    case SOUND_WIN:          return "win";
    case SOUND_LOSE:         return "lose";
    case SOUND_CV_TARGET:    return "cv_target";
    case SOUND_TAUNT1:       return "taunt1";
    case SOUND_TAUNT2:       return "taunt2";
    case SOUND_TAUNT3:       return "taunt3";
    case SOUND_SONG1:        return "song1";
    case SOUND_SONG2:        return "song2";
    case SOUND_SONG3:        return "song3";
    case SOUND_SFX1:         return "sfx1";
    case SOUND_SFX2:         return "sfx2";
    case SOUND_SFX3:         return "sfx3";
    default:                 return "unknown";
  }
}

HardwareSerial mp3Serial(1);
DFRobotDFPlayerMini mp3;

static bool mp3Ready = false;

static bool haveLastCmdSeq = false;
static uint8_t lastCmdSeq = 0;

static uint8_t currentVolume = DEFAULT_VOLUME;
static uint8_t currentEq = DEFAULT_EQ;

static uint8_t activeSoundId = SOUND_STOP;
static uint16_t activeTrack = 0;

static uint32_t canRxCount = 0;
static uint32_t audioCmdCount = 0;
static uint32_t duplicateCmdCount = 0;
static uint32_t badCmdCount = 0;
static uint32_t playCount = 0;
static uint32_t stopCount = 0;

static twai_timing_config_t timingFor(uint32_t bitrate) {
  switch (bitrate) {
    case 250000:  return TWAI_TIMING_CONFIG_250KBITS();
    case 500000:  return TWAI_TIMING_CONFIG_500KBITS();
    case 1000000: return TWAI_TIMING_CONFIG_1MBITS();
    default:      return TWAI_TIMING_CONFIG_1MBITS();
  }
}

static bool initCan() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN2_TX_PIN,
                                  (gpio_num_t)CAN2_RX_PIN,
                                  TWAI_MODE_NORMAL);

  g_config.rx_queue_len = 32;
  g_config.tx_queue_len = 4;

  twai_timing_config_t t_config = timingFor(CAN_BITRATE);

  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }

  if (twai_start() != ESP_OK) {
    return false;
  }

  return true;
}

static bool initMp3Module() {
  mp3Serial.begin(9600, SERIAL_8N1, MP3_RX_PIN, MP3_TX_PIN);
  delay(1000);

  if (!mp3.begin(mp3Serial, false, true)) {
    return false;
  }

  delay(1000);

  mp3.setTimeOut(500);
  mp3.volume(currentVolume);
  mp3.EQ(currentEq);

  mp3.outputDevice(DFPLAYER_DEVICE_SD);
  delay(300);

  return true;
}

static void stopCurrentSound() {
  if (!mp3Ready) return;

  mp3.stop();
  activeSoundId = SOUND_STOP;
  activeTrack = 0;
  stopCount++;

#if ENABLE_DEBUG_PRINTS
  Serial.println("MP3 stop");
#endif
}

static void playSoundNow(uint8_t soundId) {
  if (!mp3Ready) return;

  if (soundId == SOUND_STOP) {
    stopCurrentSound();
    return;
  }

  const uint16_t track = soundIdToTrack(soundId);
  if (track == 0) {
    badCmdCount++;
#if ENABLE_DEBUG_PRINTS
    Serial.printf("Invalid sound ID: %u\n", soundId);
#endif
    return;
  }

  mp3.stop();

  if (STOP_TO_PLAY_GAP_MS > 0) {
    delay(STOP_TO_PLAY_GAP_MS);
  }

  mp3.playMp3Folder(track);

  activeSoundId = soundId;
  activeTrack = track;
  playCount++;

#if ENABLE_DEBUG_PRINTS
  Serial.printf("Play sound id=%u name=%s track=/mp3/%04u.mp3\n",
                soundId,
                soundName(soundId),
                track);
#endif
}

static void handleAudioCommand(const twai_message_t &rx) {
  audioCmdCount++;

  if (rx.data_length_code < 2) {
    badCmdCount++;
#if ENABLE_DEBUG_PRINTS
    Serial.println("Bad audio packet: DLC < 2");
#endif
    return;
  }

  const uint8_t soundId = rx.data[0];
  const uint8_t seq = rx.data[1];

  uint8_t requestedVolume = 255;
  uint8_t requestedEq = 255;
  uint8_t flags = 0;

  if (rx.data_length_code >= 3) requestedVolume = rx.data[2];
  if (rx.data_length_code >= 4) requestedEq = rx.data[3];
  if (rx.data_length_code >= 5) flags = rx.data[4];

  const bool forceReplay = (flags & 0x01) != 0;

  if (haveLastCmdSeq && seq == lastCmdSeq && !forceReplay) {
    duplicateCmdCount++;
    return;
  }

  haveLastCmdSeq = true;
  lastCmdSeq = seq;

  if (requestedVolume <= 30) {
    currentVolume = requestedVolume;
    if (mp3Ready) mp3.volume(currentVolume);
  }

  if (requestedEq <= 5) {
    currentEq = requestedEq;
    if (mp3Ready) mp3.EQ(currentEq);
  }

#if ENABLE_DEBUG_PRINTS
  Serial.printf("CAN audio cmd: sound=%u/%s seq=%u vol=",
                soundId,
                soundName(soundId),
                seq);

  if (requestedVolume <= 30) Serial.print(requestedVolume);
  else Serial.print("keep");

  Serial.print(" eq=");

  if (requestedEq <= 5) Serial.print(requestedEq);
  else Serial.print("keep");

  Serial.printf(" flags=0x%02X\n", flags);
#endif

  playSoundNow(soundId);
}

static void serviceCanRx() {
  twai_message_t rx = {};

  while (twai_receive(&rx, 0) == ESP_OK) {
    canRxCount++;

    if (rx.extd) continue;
    if (rx.rtr) continue;
    if (rx.identifier != CAN_ID_AUDIO_CMD) continue;

    handleAudioCommand(rx);
  }
}

void setup() {
#if ENABLE_DEBUG_PRINTS
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("ESP32-S3 CAN audio player booting...");
#endif

  mp3Ready = initMp3Module();

  if (!mp3Ready) {
#if ENABLE_DEBUG_PRINTS
    Serial.println("MP3 module init failed.");
    Serial.println("Check GPIO1/GPIO2 TX/RX, 3.3V, GND, SD card, and /mp3/0001.mp3 naming.");
#endif
    while (true) delay(1000);
  }

#if ENABLE_DEBUG_PRINTS
  Serial.println("MP3 module ready.");
#endif

  if (!initCan()) {
#if ENABLE_DEBUG_PRINTS
    Serial.println("TWAI/CAN init failed.");
#endif
    while (true) delay(1000);
  }

#if ENABLE_DEBUG_PRINTS
  Serial.printf("CAN audio node ready. bitrate=%lu cmd_id=0x%03lX reserved_status_id=0x%03lX\n",
                (unsigned long)CAN_BITRATE,
                (unsigned long)CAN_ID_AUDIO_CMD,
                (unsigned long)CAN_ID_AUDIO_STATUS_RESERVED);
#endif

#if PLAY_PLAYER_START_ON_BOOT
  playSoundNow(SOUND_PLAYER_START);
#endif
}

void loop() {
  serviceCanRx();

#if ENABLE_DEBUG_PRINTS
  static uint32_t lastPrintMs = 0;
  const uint32_t nowMs = millis();

  if (nowMs - lastPrintMs >= 1000) {
    lastPrintMs = nowMs;

    Serial.printf("canRx=%lu audioCmd=%lu dup=%lu bad=%lu plays=%lu stops=%lu active=%u/%s track=%u vol=%u eq=%u\n",
                  (unsigned long)canRxCount,
                  (unsigned long)audioCmdCount,
                  (unsigned long)duplicateCmdCount,
                  (unsigned long)badCmdCount,
                  (unsigned long)playCount,
                  (unsigned long)stopCount,
                  activeSoundId,
                  soundName(activeSoundId),
                  activeTrack,
                  currentVolume,
                  currentEq);
  }
#endif
}
