#include "starbound_broadcast.h"
#include "rxtx_common.h"

#include "CRSFHandset.h"
#include "CRSFParameters.h"
#include "dynpower.h"
#include "msp.h"
#include "msptypes.h"
#include "stubborn_receiver.h"
#include "stubborn_sender.h"

#include "devHandset.h"
#include "devADC.h"
#include "devLED.h"
#include "devTXLUA.h"
#include "devWIFI.h"
#include "devButton.h"
#include "devVTX.h"
#if defined(PLATFORM_ESP32)
#include "devScreen.h"
#include "devBLE.h"
#include "devGsensor.h"
#include "devThermal.h"
#include "devPDET.h"
#include "devBackpack.h"
#else
// Fake functions for 8285
void checkBackpackUpdate() {}
void sendCRSFTelemetryToBackpack(uint8_t *) {}
void sendMAVLinkTelemetryToBackpack(uint8_t *) {}
#endif

#include "CRSFParser.h"
#include "CRSFRouter.h"
#include "MAVLink.h"
#include "remote_power.h"
#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
#include "remote_power_mavlink.h"
#if defined(PLATFORM_ESP32)
#include <esp_task_wdt.h>
#endif
static volatile bool remoteWakeActive = false;
bool remotePowerWakeInProgress() { return remoteWakeActive; }
static bool remoteWakePending = false;
static uint8_t remoteWakeSystem = 0;
static void queueRemoteWake(uint8_t system);
static portMUX_TYPE remoteRadioMutex = portMUX_INITIALIZER_UNLOCKED;
static bool remoteRadioOwned = false;
bool remotePowerTryRadioLock()
{
  portENTER_CRITICAL(&remoteRadioMutex);
  const bool acquired = !remoteRadioOwned;
  if (acquired) remoteRadioOwned = true;
  portEXIT_CRITICAL(&remoteRadioMutex);
  return acquired;
}
void remotePowerUnlockRadio()
{
  portENTER_CRITICAL(&remoteRadioMutex);
  remoteRadioOwned = false;
  portEXIT_CRITICAL(&remoteRadioMutex);
}
#endif
#include "TXModuleEndpoint.h"
#include "TXOTAConnector.h"
#include "TXUSBConnector.h"

#if defined(STARBOUND_RANGER)
#include "common/mavlink.h"
#endif

#if defined(PLATFORM_ESP8266)
#include <user_interface.h>
#endif

/// define some libs to use ///
MSP msp;
ELRS_EEPROM eeprom;
TxConfig config;
Stream *TxUSB;

// Variables / constants for Airport //
FIFO<AP_MAX_BUF_LEN> apInputBuffer;
FIFO<AP_MAX_BUF_LEN> apOutputBuffer;

#define UART_INPUT_BUF_LEN 1024
FIFO<UART_INPUT_BUF_LEN> uartInputBuffer;

uint8_t mavlinkSSBuffer[CRSF_MAX_PACKET_LEN]; // Buffer for current stubbon sender packet (mavlink only)

#if defined(STARBOUND_RANGER)
static volatile bool starboundRangerHasSeenMavlink = false;
volatile uint32_t starboundRangerTransmitFlashUntil = 0;
volatile uint32_t starboundRangerTransmitColor = 0xFFFF00;
volatile bool starboundRangerEmergencyActive = false;
constexpr uint8_t STARBOUND_RANGER_QUEUE_DEPTH = 24;
constexpr uint16_t STARBOUND_RANGER_MAX_MAVLINK_FRAME = 280;
struct StarboundRangerQueuedFrame
{
  uint16_t size;
  bool isRtcm;
  uint32_t queuedAt;
  uint8_t data[STARBOUND_RANGER_MAX_MAVLINK_FRAME];
};
static StarboundRangerQueuedFrame starboundRangerQueue[STARBOUND_RANGER_QUEUE_DEPTH];
static volatile uint8_t starboundRangerQueueRead = 0;
static volatile uint8_t starboundRangerQueueWrite = 0;
static volatile uint8_t starboundRangerQueueCount = 0;
static volatile uint32_t starboundRangerUsbBytes = 0;
static volatile uint32_t starboundRangerMavlinkFrames = 0;
static volatile uint32_t starboundRangerQueueDrops = 0;
static volatile uint32_t starboundRangerParserResets = 0;
static volatile uint32_t starboundRangerRfPackets = 0;
static volatile uint32_t starboundRangerTxDone = 0;
// RTCM path counters, reported to Mission Planner as STATUSTEXT.
static volatile uint32_t starboundRangerRtcmIn = 0;
static volatile uint32_t starboundRangerRtcmThinned = 0;
static volatile uint32_t starboundRangerRtcmQueueDrops = 0;
static volatile uint32_t starboundRangerRtcmSent = 0;
static volatile uint32_t starboundRangerRtcmBytesSent = 0;
static volatile uint32_t starboundRangerEpochsSent = 0;
static volatile uint32_t starboundRangerEpochsSkipped = 0;
#if defined(PLATFORM_ESP32)
static portMUX_TYPE starboundRangerQueueMux = portMUX_INITIALIZER_UNLOCKED;
#endif
extern StubbornSender DataUlSender;
static uint8_t starboundRangerActiveData[ELRS_DATA_UL_BUFFER];
static volatile bool starboundRangerRxWifiPending = false;
static uint8_t starboundRangerActiveFrame[STARBOUND_RANGER_MAX_MAVLINK_FRAME];
static uint16_t starboundRangerActiveFrameSize = 0;
static uint16_t starboundRangerActiveFrameOffset = 0;
static volatile bool starboundRangerPilot = false;
extern StubbornReceiver DataDlReceiver;
static bool starboundBroadcastHeaderSent = false;

#endif

extern bool webserverPreventAutoStart;
//// MSP Data Handling ///////
bool NextPacketIsDataUl = false;  // if true the next packet will contain the uplink data (instead of channels)
char backpackVersion[32] = "";

////////////SYNC PACKET/////////
/// sync packet spamming on mode change vars ///
#define syncSpamAmount 3
#define syncSpamAmountAfterRateChange 10
volatile uint8_t syncSpamCounter = 0;
volatile uint8_t syncSpamCounterAfterRateChange = 0;
uint32_t rfModeLastChangedMS = 0;
uint32_t SyncPacketLastSent = 0;
static enum { stbIdle, stbRequested, stbBoosting } syncTelemBoostState = stbIdle;
////////////////////////////////////////////////

static uint32_t LastTLMpacketRecv_Ms = 0;
static uint32_t LinkStatsLastReported_Ms = 0;
static uint32_t RxDisconnected_Ms = 0;
static bool commitInProgress = false;

#if defined(STARBOUND_RANGER)
static uint8_t starboundRangerMavlinkFrame[280];
static uint16_t starboundRangerMavlinkFrameLen = 0;
static uint32_t starboundRangerMavlinkLastByteUs = 0;

static uint16_t starboundRangerX25CrcAccumulate(uint8_t data, uint16_t crc)
{
  data ^= crc & 0xff;
  data ^= data << 4;
  return ((((uint16_t)data << 8) | (crc >> 8)) ^ (uint8_t)(data >> 4) ^ ((uint16_t)data << 3));
}

static uint16_t starboundRangerMavlink2Crc(const uint8_t *frame, uint8_t payloadLen, uint8_t crcExtra)
{
  uint16_t crc = 0xffff;
  for (uint16_t i = 1; i < 10U + payloadLen; ++i)
  {
    crc = starboundRangerX25CrcAccumulate(frame[i], crc);
  }
  return starboundRangerX25CrcAccumulate(crcExtra, crc);
}

static bool starboundRangerPowerFromMilliwatts(float milliwatts, PowerLevels_e &power)
{
  struct PowerMapping
  {
    uint16_t milliwatts;
    PowerLevels_e power;
  };
  static constexpr PowerMapping mappings[] = {
    {25, PWR_25mW},
    {50, PWR_50mW},
    {100, PWR_100mW},
    {250, PWR_250mW},
    {500, PWR_500mW},
    {1000, PWR_1000mW},
  };

  for (const PowerMapping &mapping : mappings)
  {
    if (milliwatts == mapping.milliwatts &&
        mapping.power >= POWERMGNT::getMinPower() &&
        mapping.power <= POWERMGNT::getMaxPower())
    {
      power = mapping.power;
      return true;
    }
  }
  return false;
}

static void starboundRangerSendCommandAck(uint16_t command, uint8_t result,
                                          int32_t resultParam,
                                          uint8_t targetSystem,
                                          uint8_t targetComponent)
{
  mavlink_message_t ack;
  mavlink_msg_command_ack_pack(
    255,
    MAV_COMP_ID_TELEMETRY_RADIO,
    &ack,
    command,
    result,
    result == MAV_RESULT_ACCEPTED ? 100 : UINT8_MAX,
    resultParam,
    targetSystem,
    targetComponent);
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &ack);
  TxUSB->write(buffer, length);
}

static bool starboundRangerInspectMavlinkFrame(const uint8_t *frame, uint16_t frameLen)
{
  constexpr uint32_t STARBOUND_MSG_ID_COMMAND_LONG = 76;
  constexpr uint32_t STARBOUND_MSG_ID_LED_CONTROL = 186;
  constexpr uint8_t STARBOUND_COMMAND_LONG_CRC_EXTRA = 152;
  constexpr uint8_t STARBOUND_LED_CONTROL_CRC_EXTRA = 72;
  constexpr uint16_t MAVLINK_COMMAND_NAV_RETURN_TO_LAUNCH = 20;
  constexpr uint16_t MAVLINK_COMMAND_NAV_LAND = 21;
  constexpr uint16_t MAVLINK_COMMAND_COMPONENT_ARM_DISARM = 400;
  constexpr uint16_t MAVLINK_COMMAND_SET_RANGER_POWER = MAV_CMD_USER_2;
  constexpr float MAVLINK_FORCE_ARM_DISARM = 21196.0f;
  constexpr uint8_t LED_CONTROL_TARGET_SYSTEM = 0;
  constexpr uint8_t LED_CONTROL_TARGET_COMPONENT = 0;
  constexpr uint8_t LED_CONTROL_INSTANCE_SKYBRUSH = 42;
  constexpr uint8_t LED_CONTROL_PATTERN_SKYBRUSH = 42;
  constexpr uint8_t LED_CONTROL_CUSTOM_LEN_RGB = 6;

  // Every complete MAVLink packet gets a transmit indication. LED_CONTROL
  // packets replace yellow with the color carried by the command below.
  starboundRangerTransmitColor = 0xFFFF00;
  starboundRangerTransmitFlashUntil = millis() + 150;
  devicesTriggerEvent(EVENT_CONNECTION_CHANGED);

  const uint8_t payloadLen = frame[1];
  const uint32_t msgId = (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16);
#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
  if (msgId == STARBOUND_MSG_ID_COMMAND_LONG && frameLen >= 10U + payloadLen + 2U)
  {
    const uint16_t expected = starboundRangerMavlink2Crc(frame, payloadLen, STARBOUND_COMMAND_LONG_CRC_EXTRA);
    const uint16_t received = uint16_t(frame[10 + payloadLen]) | (uint16_t(frame[11 + payloadLen]) << 8);
    uint8_t system;
    if (expected == received && RemotePower::wakeLongPayload(frame + 10, payloadLen, system))
    {
      queueRemoteWake(system);
      return true; // ON belongs to the wake transport, not a single ELRS packet.
    }
  }
#endif
  if (msgId == STARBOUND_MSG_ID_COMMAND_LONG && payloadLen >= 33 && frameLen >= 10U + payloadLen + 2U)
  {
    const uint16_t expectedCrc = starboundRangerMavlink2Crc(frame, payloadLen, STARBOUND_COMMAND_LONG_CRC_EXTRA);
    const uint16_t receivedCrc = (uint16_t)frame[10 + payloadLen] | ((uint16_t)frame[11 + payloadLen] << 8);
    if (expectedCrc == receivedCrc)
    {
      const uint8_t *payload = frame + 10;
      const uint16_t command = (uint16_t)payload[28] | ((uint16_t)payload[29] << 8);
      float armValue;
      float forceValue;
      memcpy(&armValue, payload, sizeof(armValue));
      memcpy(&forceValue, payload + sizeof(float), sizeof(forceValue));

      if (command == MAVLINK_COMMAND_SET_RANGER_POWER)
      {
        PowerLevels_e requestedPower;
        const bool validPower = starboundRangerPowerFromMilliwatts(armValue, requestedPower);
        if (validPower)
        {
          config.SetPower(requestedPower);
          POWERMGNT::setPower(requestedPower);
          config.Commit();
          starboundRangerTransmitColor = 0xFFFFFF;
          starboundRangerTransmitFlashUntil = millis() + 300;
          devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
        }
        starboundRangerSendCommandAck(
          command,
          validPower ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED,
          (int32_t)armValue,
          frame[5],
          frame[6]);
        return true;
      }

      const bool isKillMotors = command == MAVLINK_COMMAND_COMPONENT_ARM_DISARM &&
        armValue == 0.0f && forceValue == MAVLINK_FORCE_ARM_DISARM;
      if (command == MAVLINK_COMMAND_NAV_RETURN_TO_LAUNCH ||
          command == MAVLINK_COMMAND_NAV_LAND || isKillMotors)
      {
        starboundRangerEmergencyActive = true;
        starboundRangerTransmitColor = 0xFF0000;
        starboundRangerTransmitFlashUntil = millis() + 300;
        devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
        return false;
      }
    }
  }

  if (msgId != STARBOUND_MSG_ID_LED_CONTROL || payloadLen < 11 || frameLen < 10U + payloadLen + 2U)
  {
    return false;
  }

  const uint16_t expectedCrc = starboundRangerMavlink2Crc(frame, payloadLen, STARBOUND_LED_CONTROL_CRC_EXTRA);
  const uint16_t receivedCrc = (uint16_t)frame[10 + payloadLen] | ((uint16_t)frame[11 + payloadLen] << 8);
  if (expectedCrc != receivedCrc)
  {
    return false;
  }

  const uint8_t *payload = frame + 10;
  if (payload[0] != LED_CONTROL_TARGET_SYSTEM ||
      payload[1] != LED_CONTROL_TARGET_COMPONENT ||
      payload[2] != LED_CONTROL_INSTANCE_SKYBRUSH ||
      payload[3] != LED_CONTROL_PATTERN_SKYBRUSH ||
      payload[4] < LED_CONTROL_CUSTOM_LEN_RGB)
  {
    return false;
  }

  starboundRangerTransmitColor = ((uint32_t)payload[5] << 16) | ((uint32_t)payload[6] << 8) | payload[7];
  starboundRangerTransmitFlashUntil = millis() + 150;
  return false;
}

static void ICACHE_RAM_ATTR starboundRangerRemoveQueuedFrame(uint8_t offset)
{
  if (offset == 0)
  {
    starboundRangerQueueRead = (starboundRangerQueueRead + 1) % STARBOUND_RANGER_QUEUE_DEPTH;
    --starboundRangerQueueCount;
    return;
  }
  for (uint8_t i = offset; i + 1 < starboundRangerQueueCount; ++i)
  {
    const uint8_t destination = (starboundRangerQueueRead + i) % STARBOUND_RANGER_QUEUE_DEPTH;
    const uint8_t source = (starboundRangerQueueRead + i + 1) % STARBOUND_RANGER_QUEUE_DEPTH;
    starboundRangerQueue[destination] = starboundRangerQueue[source];
  }
  --starboundRangerQueueCount;
  starboundRangerQueueWrite = (starboundRangerQueueRead + starboundRangerQueueCount) % STARBOUND_RANGER_QUEUE_DEPTH;
}

static void starboundRangerQueueMavlinkFrame(const uint8_t *frame, uint16_t frameLen, bool isRtcm)
{
  if (frameLen > STARBOUND_RANGER_MAX_MAVLINK_FRAME)
  {
    return;
  }

#if defined(PLATFORM_ESP32)
  portENTER_CRITICAL(&starboundRangerQueueMux);
#else
  noInterrupts();
#endif
  if (starboundRangerQueueCount == STARBOUND_RANGER_QUEUE_DEPTH)
  {
    // The oldest correction is the least valuable frame; GCS traffic (param and
    // stream requests) is only dropped if the queue holds no RTCM at all.
    uint8_t dropOffset = 0;
    bool foundRtcm = false;
    for (uint8_t i = 0; i < starboundRangerQueueCount; ++i)
    {
      const uint8_t index = (starboundRangerQueueRead + i) % STARBOUND_RANGER_QUEUE_DEPTH;
      if (starboundRangerQueue[index].isRtcm)
      {
        dropOffset = i;
        foundRtcm = true;
        break;
      }
    }
    if (isRtcm && !foundRtcm)
    {
      ++starboundRangerRtcmQueueDrops;
      ++starboundRangerQueueDrops;
#if defined(PLATFORM_ESP32)
      portEXIT_CRITICAL(&starboundRangerQueueMux);
#else
      interrupts();
#endif
      return;
    }
    const uint8_t dropIndex = (starboundRangerQueueRead + dropOffset) % STARBOUND_RANGER_QUEUE_DEPTH;
    if (starboundRangerQueue[dropIndex].isRtcm)
      ++starboundRangerRtcmQueueDrops;
    starboundRangerRemoveQueuedFrame(dropOffset);
    ++starboundRangerQueueDrops;
  }

  StarboundRangerQueuedFrame &queued = starboundRangerQueue[starboundRangerQueueWrite];
  memcpy(queued.data, frame, frameLen);
  queued.size = frameLen;
  queued.isRtcm = isRtcm;
  queued.queuedAt = millis();
  starboundRangerQueueWrite = (starboundRangerQueueWrite + 1) % STARBOUND_RANGER_QUEUE_DEPTH;
  ++starboundRangerQueueCount;
#if defined(PLATFORM_ESP32)
  portEXIT_CRITICAL(&starboundRangerQueueMux);
#else
  interrupts();
#endif

  starboundRangerHasSeenMavlink = true;
  ++starboundRangerMavlinkFrames;
}

// RTCM handling for the RF uplink. Mission Planner wraps each RTCM message in
// one or more GPS_RTCM_DATA frames. The Ranger reassembles each message,
// converts MSM7 observations (1077/1087/...) to the equivalent MSM4 message
// (1074/1084/...), and re-wraps it. MSM4 carries everything RTK needs and is
// about 40% smaller, so a four-constellation base fits inside the uplink every
// second without reconfiguring the base. A byte budget remains as a safety net:
// if an epoch would still exceed it, whole epochs are skipped rather than
// sending partial ones.
constexpr uint16_t STARBOUND_RTCM_FRAGMENT_LEN = MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN;
constexpr uint16_t STARBOUND_RTCM_MAX_LEN = 4 * STARBOUND_RTCM_FRAGMENT_LEN;
static uint8_t starboundRangerRtcmBuf[STARBOUND_RTCM_MAX_LEN];
static uint16_t starboundRangerRtcmBufLen = 0;
static int8_t starboundRangerRtcmNextFragment = -1;
static uint8_t starboundRangerRtcmInSequence = 0;
static uint8_t starboundRangerRtcmSysId = 0, starboundRangerRtcmCompId = 0;
static uint32_t starboundRangerRtcmLastFragmentMs = 0;
static uint8_t starboundRangerRtcmOutSequence = 0;
static uint8_t starboundRangerRtcmConverted[STARBOUND_RTCM_MAX_LEN];
static volatile uint32_t starboundRangerRtcmConvertedCount = 0;

static uint32_t starboundRtcmCrc24q(const uint8_t *data, uint16_t len)
{
  uint32_t crc = 0;
  for (uint16_t i = 0; i < len; ++i)
  {
    crc ^= (uint32_t)data[i] << 16;
    for (uint8_t b = 0; b < 8; ++b)
    {
      crc <<= 1;
      if (crc & 0x1000000)
        crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

static uint32_t starboundGetBitsU(const uint8_t *buf, uint32_t pos, uint8_t len)
{
  uint32_t value = 0;
  for (uint8_t i = 0; i < len; ++i, ++pos)
    value = (value << 1) | ((buf[pos >> 3] >> (7 - (pos & 7))) & 1U);
  return value;
}

static int32_t starboundGetBitsS(const uint8_t *buf, uint32_t pos, uint8_t len)
{
  const uint32_t value = starboundGetBitsU(buf, pos, len);
  return (value & (1UL << (len - 1))) ? (int32_t)(value | (~0UL << len)) : (int32_t)value;
}

static void starboundSetBitsU(uint8_t *buf, uint32_t pos, uint8_t len, uint32_t value)
{
  for (int8_t i = len - 1; i >= 0; --i, ++pos)
  {
    const uint8_t mask = 0x80 >> (pos & 7);
    if ((value >> i) & 1U)
      buf[pos >> 3] |= mask;
    else
      buf[pos >> 3] &= ~mask;
  }
}

static uint8_t starboundMsm7LockToMsm4(uint32_t i)
{
  // DF407 (MSM7 extended lock time indicator) -> minimum lock time in ms.
  uint32_t ms;
  if (i < 64) ms = i;
  else if (i < 96) ms = 2 * i - 64;
  else if (i < 128) ms = 4 * i - 256;
  else if (i < 160) ms = 8 * i - 768;
  else if (i < 192) ms = 16 * i - 2048;
  else if (i < 224) ms = 32 * i - 5120;
  else if (i < 256) ms = 64 * i - 12288;
  else if (i < 288) ms = 128 * i - 28672;
  else if (i < 320) ms = 256 * i - 65536;
  else if (i < 352) ms = 512 * i - 147456;
  else if (i < 384) ms = 1024 * i - 327680;
  else if (i < 416) ms = 2048 * i - 720896;
  else if (i < 448) ms = 4096 * i - 1572864;
  else if (i < 480) ms = 8192 * i - 3407872;
  else if (i < 512) ms = 16384 * i - 7340032;
  else if (i < 544) ms = 32768 * i - 15728640;
  else if (i < 576) ms = 65536 * i - 33554432;
  else if (i < 608) ms = 131072 * i - 71303168;
  else if (i < 640) ms = 262144 * i - 150994944;
  else if (i < 672) ms = 524288 * i - 318767104;
  else if (i < 704) ms = 1048576 * i - 671088640;
  else ms = 67108864;
  // DF402 (MSM4 lock time indicator): 0 below 32 ms, then one step per doubling.
  if (ms < 32)
    return 0;
  uint8_t indicator = 1;
  while (indicator < 15 && ms >= (32UL << indicator))
    ++indicator;
  return indicator;
}

// Converts one complete RTCM3 MSM7 frame (0xD3 header .. CRC) to MSM4.
// Returns the output frame length, or 0 if the input could not be converted.
static uint16_t starboundRtcmMsm7ToMsm4(const uint8_t *in, uint16_t inLen, uint8_t *out)
{
  if (inLen < 6) return 0;
  const uint8_t *body = in + 3;
  const uint32_t bodyBits = (uint32_t)(inLen - 6) * 8;
  constexpr uint32_t HEADER_BITS = 169;
  if (bodyBits < HEADER_BITS)
    return 0;

  uint8_t nSat = 0;
  uint8_t nSig = 0;
  for (uint8_t i = 0; i < 64; ++i)
    nSat += starboundGetBitsU(body, 73 + i, 1);
  for (uint8_t i = 0; i < 32; ++i)
    nSig += starboundGetBitsU(body, 137 + i, 1);
  const uint16_t cellMaskBits = (uint16_t)nSat * nSig;
  if (nSat == 0 || nSig == 0 || cellMaskBits > 64 || bodyBits < HEADER_BITS + cellMaskBits)
    return 0;
  uint16_t nCell = 0;
  for (uint16_t i = 0; i < cellMaskBits; ++i)
    nCell += starboundGetBitsU(body, HEADER_BITS + i, 1);

  const uint32_t satIn = HEADER_BITS + cellMaskBits;
  const uint32_t sigIn = satIn + 36U * nSat;
  if (bodyBits < sigIn + 80U * nCell)
    return 0;

  const uint32_t outBits = HEADER_BITS + cellMaskBits + 18U * nSat + 48U * nCell;
  const uint16_t outBodyLen = (outBits + 7) / 8;
  if (outBodyLen + 6U > STARBOUND_RTCM_MAX_LEN || outBodyLen > 1023)
    return 0;

  uint8_t *outBody = out + 3;
  memset(outBody, 0, outBodyLen);
  for (uint32_t pos = 0; pos < HEADER_BITS + cellMaskBits; pos += 8)
  {
    const uint8_t len = std::min<uint32_t>(8, HEADER_BITS + cellMaskBits - pos);
    starboundSetBitsU(outBody, pos, len, starboundGetBitsU(body, pos, len));
  }
  starboundSetBitsU(outBody, 0, 12, starboundGetBitsU(body, 0, 12) - 3);

  // Satellite data: rough range integer ms (DF397) and modulo 1 ms (DF398).
  uint32_t outPos = HEADER_BITS + cellMaskBits;
  for (uint8_t s = 0; s < nSat; ++s, outPos += 8)
    starboundSetBitsU(outBody, outPos, 8, starboundGetBitsU(body, satIn + 8U * s, 8));
  for (uint8_t s = 0; s < nSat; ++s, outPos += 10)
    starboundSetBitsU(outBody, outPos, 10, starboundGetBitsU(body, satIn + 12U * nSat + 10U * s, 10));

  // Signal data, reduced to MSM4 resolution. Invalid markers map to invalid.
  const uint32_t prIn = sigIn;
  const uint32_t phIn = prIn + 20U * nCell;
  const uint32_t lockIn = phIn + 24U * nCell;
  const uint32_t halfIn = lockIn + 10U * nCell;
  const uint32_t cnrIn = halfIn + 1U * nCell;
  for (uint16_t c = 0; c < nCell; ++c, outPos += 15)
  {
    const int32_t pr = starboundGetBitsS(body, prIn + 20U * c, 20);
    int32_t pr4 = pr == -524288 ? -16384 : (pr + 16) >> 5;
    if (pr != -524288)
      pr4 = std::max<int32_t>(-16383, std::min<int32_t>(16383, pr4));
    starboundSetBitsU(outBody, outPos, 15, (uint32_t)pr4 & 0x7FFF);
  }
  for (uint16_t c = 0; c < nCell; ++c, outPos += 22)
  {
    const int32_t ph = starboundGetBitsS(body, phIn + 24U * c, 24);
    int32_t ph4 = ph == -8388608 ? -2097152 : (ph + 2) >> 2;
    if (ph != -8388608)
      ph4 = std::max<int32_t>(-2097151, std::min<int32_t>(2097151, ph4));
    starboundSetBitsU(outBody, outPos, 22, (uint32_t)ph4 & 0x3FFFFF);
  }
  for (uint16_t c = 0; c < nCell; ++c, outPos += 4)
    starboundSetBitsU(outBody, outPos, 4, starboundMsm7LockToMsm4(starboundGetBitsU(body, lockIn + 10U * c, 10)));
  for (uint16_t c = 0; c < nCell; ++c, outPos += 1)
    starboundSetBitsU(outBody, outPos, 1, starboundGetBitsU(body, halfIn + c, 1));
  for (uint16_t c = 0; c < nCell; ++c, outPos += 6)
  {
    const uint32_t cnr = (starboundGetBitsU(body, cnrIn + 10U * c, 10) + 8) >> 4;
    starboundSetBitsU(outBody, outPos, 6, std::min<uint32_t>(63, cnr));
  }

  out[0] = 0xD3;
  out[1] = (outBodyLen >> 8) & 0x03;
  out[2] = outBodyLen & 0xFF;
  const uint32_t crc = starboundRtcmCrc24q(out, outBodyLen + 3);
  out[outBodyLen + 3] = crc >> 16;
  out[outBodyLen + 4] = crc >> 8;
  out[outBodyLen + 5] = crc;
  return outBodyLen + 6;
}

static bool starboundRangerAcceptRtcm(uint16_t rtcmType, bool moreMsmFollow, uint32_t bytes)
{
  // 250 Hz broadcast has 1250 raw payload B/s before per-frame headers.
  // Reserve capacity for show commands. Pilot retains the measured design budget.
  const uint32_t RTCM_BUDGET_BYTES_PER_SEC = starboundRangerPilot ? 650 : 800;
  constexpr uint32_t EPOCH_SLACK_MS = 300;
  constexpr uint32_t EPOCH_TIMEOUT_MS = 950;
  static bool inEpoch = false;
  static bool epochAccepted = true;
  static bool haveAcceptedEpoch = false;
  static uint32_t lastMsmMs = 0;
  static uint32_t epochStartMs = 0;
  static uint32_t epochBytes = 0;

  if (rtcmType < 1071 || rtcmType > 1137)
    return true;

  const uint32_t now = millis();
  if (!inEpoch || now - lastMsmMs > EPOCH_TIMEOUT_MS)
  {
    const uint32_t requiredGapMs = epochBytes * 1000U / RTCM_BUDGET_BYTES_PER_SEC;
    epochAccepted = !haveAcceptedEpoch || now - epochStartMs + EPOCH_SLACK_MS >= requiredGapMs;
    if (epochAccepted)
    {
      ++starboundRangerEpochsSent;
      haveAcceptedEpoch = true;
      epochStartMs = now;
      epochBytes = 0;
    }
    else
    {
      ++starboundRangerEpochsSkipped;
    }
  }
  inEpoch = moreMsmFollow;
  lastMsmMs = now;
  if (epochAccepted)
    epochBytes += bytes;
  return epochAccepted;
}


static void starboundRangerForwardRtcm(const uint8_t *msg, uint16_t len, uint8_t sysId, uint8_t compId)
{
  ++starboundRangerRtcmIn;
  uint16_t rtcmType = 0;
  bool moreMsmFollow = false;
  if (len >= 6 && msg[0] == 0xD3)
  {
    const uint16_t total = 6 + ((((uint16_t)msg[1] & 0x03) << 8) | msg[2]);
    if (total <= len && starboundRtcmCrc24q(msg, total - 3) ==
          (((uint32_t)msg[total - 3] << 16) | ((uint32_t)msg[total - 2] << 8) | msg[total - 1]))
    {
      len = total;
      if (len >= 11)
      {
        rtcmType = ((uint16_t)msg[3] << 4) | (msg[4] >> 4);
        moreMsmFollow = (msg[9] & 0x02) != 0;
      }
      if (rtcmType >= 1077 && rtcmType <= 1137 && (rtcmType % 10) == 7)
      {
        const uint16_t convertedLen = starboundRtcmMsm7ToMsm4(msg, len, starboundRangerRtcmConverted);
        if (convertedLen > 0)
        {
          msg = starboundRangerRtcmConverted;
          len = convertedLen;
          rtcmType -= 3;
          ++starboundRangerRtcmConvertedCount;
        }
      }
    }
  }
  if (rtcmType == 0 || len == 0 || len > STARBOUND_RTCM_MAX_LEN)
    return;

  const bool fragmented = len > STARBOUND_RTCM_FRAGMENT_LEN;
  const uint8_t fragments = fragmented ? std::min<uint16_t>(4, (len / STARBOUND_RTCM_FRAGMENT_LEN) + 1) : 1;
  if (fragments > 4)
    return;
  uint32_t wireBytes = 0;
  for (uint8_t f = 0; f < fragments; ++f)
  {
    const uint16_t chunk = std::min<uint16_t>(STARBOUND_RTCM_FRAGMENT_LEN, len - f * STARBOUND_RTCM_FRAGMENT_LEN);
    wireBytes += MAVLINK_NUM_NON_PAYLOAD_BYTES + 2 + chunk;
  }
  if (!starboundRangerAcceptRtcm(rtcmType, moreMsmFollow, wireBytes))
  {
    ++starboundRangerRtcmThinned;
    return;
  }

  // ArduPilot completes a fragmented message on the first fragment shorter
  // than 180 bytes, so an exact multiple of 180 gets an empty final fragment.
  const uint8_t sequence = starboundRangerRtcmOutSequence++ & 0x1F;
  for (uint8_t f = 0; f < fragments; ++f)
  {
    const uint16_t offset = f * STARBOUND_RTCM_FRAGMENT_LEN;
    const uint16_t chunk = std::min<uint16_t>(STARBOUND_RTCM_FRAGMENT_LEN, len - offset);
    uint8_t data[STARBOUND_RTCM_FRAGMENT_LEN]{};
    memcpy(data, msg + offset, chunk);
    const uint8_t flags = (fragmented ? 0x01 : 0x00) | (f << 1) | (sequence << 3);
    mavlink_message_t out;
    mavlink_msg_gps_rtcm_data_pack(sysId, compId, &out, flags, chunk, data);
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t frameLen = mavlink_msg_to_send_buffer(buffer, &out);
    starboundRangerQueueMavlinkFrame(buffer, frameLen, true);
  }
}

static void starboundRangerHandleRtcmFrame(const uint8_t *frame, uint8_t payloadLen)
{
  // MAVLink2 trims trailing zero bytes; restore them before parsing.
  uint8_t payload[MAVLINK_MSG_ID_GPS_RTCM_DATA_LEN]{};
  memcpy(payload, frame + 10, std::min<uint8_t>(payloadLen, sizeof(payload)));
  const uint8_t flags = payload[0];
  const uint8_t len = payload[1];
  const uint8_t *data = payload + 2;
  const uint8_t sysId = frame[5];
  const uint8_t compId = frame[6];
  if (len > STARBOUND_RTCM_FRAGMENT_LEN)
    return;

  if ((flags & 0x01) == 0)
  {
    starboundRangerRtcmNextFragment = -1;
    starboundRangerForwardRtcm(data, len, sysId, compId);
    return;
  }

  const uint8_t fragmentId = (flags >> 1) & 0x03;
  const uint8_t sequence = (flags >> 3) & 0x1F;
  if (fragmentId == 0)
  {
    starboundRangerRtcmBufLen = 0;
    starboundRangerRtcmInSequence = sequence;
    starboundRangerRtcmSysId = sysId;
    starboundRangerRtcmCompId = compId;
    starboundRangerRtcmLastFragmentMs = millis();
    starboundRangerRtcmNextFragment = 0;
  }
  if (starboundRangerRtcmNextFragment != fragmentId || sequence != starboundRangerRtcmInSequence ||
      sysId != starboundRangerRtcmSysId || compId != starboundRangerRtcmCompId ||
      uint32_t(millis() - starboundRangerRtcmLastFragmentMs) > 2000)
  {
    starboundRangerRtcmNextFragment = -1;
    return;
  }
  starboundRangerRtcmLastFragmentMs = millis();
  memcpy(starboundRangerRtcmBuf + starboundRangerRtcmBufLen, data, len);
  starboundRangerRtcmBufLen += len;
  ++starboundRangerRtcmNextFragment;

  // Completion comes from the RTCM length field, so a trailing empty fragment
  // from the sender is not required.
  bool complete = len < STARBOUND_RTCM_FRAGMENT_LEN || starboundRangerRtcmNextFragment == 4;
  if (starboundRangerRtcmBufLen >= 3 && starboundRangerRtcmBuf[0] == 0xD3)
  {
    const uint16_t total = 6 + ((((uint16_t)starboundRangerRtcmBuf[1] & 0x03) << 8) | starboundRangerRtcmBuf[2]);
    complete = complete || starboundRangerRtcmBufLen >= total;
  }
  if (complete)
  {
    starboundRangerRtcmNextFragment = -1;
    starboundRangerForwardRtcm(starboundRangerRtcmBuf, starboundRangerRtcmBufLen, sysId, compId);
  }
}

// Uplink MAVLink is chunked into <=64 byte blocks and sent through the stock
// ExpressLRS StubbornSender, which resends each OTA packet until the RX acks it
// in the downlink. Without acks a single lost packet corrupts a whole MAVLink
// frame, and RTCM corrections never reassemble on the flight controller.
static bool ICACHE_RAM_ATTR starboundRangerPackDataUl(OTA_Packet_s *otaPkt)
{
  if (!starboundRangerPilot || !DataUlSender.IsActive())
  {
    if (starboundRangerPilot && DataUlSender.ConsumeTransferAbort())
    {
      // RX clears its partial UART frame on the same RF resync marker.
      // Never append a later block after the sender abandoned this one.
      if (starboundRangerActiveFrameSize) ++starboundRangerQueueDrops;
      starboundRangerActiveFrameSize = starboundRangerActiveFrameOffset = 0;
    }
    if (starboundRangerActiveFrameSize > 0 &&
        starboundRangerActiveFrameOffset >= starboundRangerActiveFrameSize)
    {
      starboundRangerActiveFrameSize = 0;
      starboundBroadcastHeaderSent = false;
    }

    // "Enable Rx WiFi" is slotted in between whole MAVLink frames so it never
    // clobbers an in-flight chunk or splits a frame on the receiver UART.
    if (starboundRangerActiveFrameSize == 0 && starboundRangerRxWifiPending)
    {
      starboundRangerRxWifiPending = false;
      starboundRangerActiveData[0] = MSP_ELRS_SET_RX_WIFI_MODE;
      DataUlSender.SetDataToTransmit(starboundRangerActiveData, 1);
    }
    else if (starboundRangerActiveFrameSize == 0)
    {
#if defined(PLATFORM_ESP32)
      portENTER_CRITICAL_ISR(&starboundRangerQueueMux);
#else
      noInterrupts();
#endif
      for (uint8_t i = 0; i < starboundRangerQueueCount;)
      {
        const auto &frame = starboundRangerQueue[(starboundRangerQueueRead + i) % STARBOUND_RANGER_QUEUE_DEPTH];
        if (frame.isRtcm && uint32_t(millis() - frame.queuedAt) > 2000)
        {
          starboundRangerRemoveQueuedFrame(i);
          ++starboundRangerRtcmQueueDrops;
          ++starboundRangerQueueDrops;
        }
        else ++i;
      }
      if (starboundRangerQueueCount > 0)
      {
        // RTCM first, but every 4th frame goes to queued GCS traffic so an RTCM
        // stream near link capacity cannot starve Mission Planner requests.
        static uint8_t consecutiveRtcm = 0;
        int8_t firstRtcm = -1;
        int8_t firstOther = -1;
        for (uint8_t i = 0; i < starboundRangerQueueCount; ++i)
        {
          const uint8_t index = (starboundRangerQueueRead + i) % STARBOUND_RANGER_QUEUE_DEPTH;
          if (starboundRangerQueue[index].isRtcm)
          {
            if (firstRtcm < 0)
              firstRtcm = i;
          }
          else if (firstOther < 0)
          {
            firstOther = i;
          }
        }
        uint8_t selectedOffset = 0;
        if (firstRtcm >= 0 && (firstOther < 0 || consecutiveRtcm < 3))
        {
          selectedOffset = firstRtcm;
          if (consecutiveRtcm < 3) ++consecutiveRtcm;
        }
        else
        {
          selectedOffset = firstOther;
          consecutiveRtcm = 0;
        }
        const uint8_t selectedIndex = (starboundRangerQueueRead + selectedOffset) % STARBOUND_RANGER_QUEUE_DEPTH;
        const StarboundRangerQueuedFrame &queued = starboundRangerQueue[selectedIndex];
        if (queued.isRtcm)
        {
          ++starboundRangerRtcmSent;
          starboundRangerRtcmBytesSent += queued.size;
        }
        memcpy(starboundRangerActiveFrame, queued.data, queued.size);
        starboundRangerActiveFrameSize = queued.size;
        starboundRangerActiveFrameOffset = 0;
        starboundRangerRemoveQueuedFrame(selectedOffset);
      }
#if defined(PLATFORM_ESP32)
      portEXIT_CRITICAL_ISR(&starboundRangerQueueMux);
#else
      interrupts();
#endif
    }

    if (!starboundRangerPilot)
    {
      if (!starboundRangerActiveFrameSize || OtaIsFullRes) return false;
      otaPkt->std.type = PACKET_TYPE_DATA;
      otaPkt->std.data_ul.stubbornAck = 0;
      uint8_t *payload = otaPkt->std.data_ul.payload;
      const uint8_t index = starboundBroadcastHeaderSent
          ? StarboundBroadcast::First + 1 + starboundRangerActiveFrameOffset / 5
          : StarboundBroadcast::First;
      if (!StarboundBroadcast::pack(starboundRangerActiveFrame, starboundRangerActiveFrameSize, index, payload)) return false;
      otaPkt->std.data_ul.packageIndex = index;
      if (!starboundBroadcastHeaderSent) starboundBroadcastHeaderSent = true;
      else starboundRangerActiveFrameOffset += std::min<uint16_t>(5, starboundRangerActiveFrameSize - starboundRangerActiveFrameOffset);
      return true;
    }

    if (starboundRangerActiveFrameSize > 0)
    {
      const uint16_t bytesRemaining = starboundRangerActiveFrameSize - starboundRangerActiveFrameOffset;
      const uint8_t mavlinkBytesThisChunk = std::min(bytesRemaining, (uint16_t)CRSF_PAYLOAD_SIZE_MAX);
      starboundRangerActiveData[0] = MSP_ELRS_MAVLINK_TLM;
      starboundRangerActiveData[1] = mavlinkBytesThisChunk;
      memcpy(starboundRangerActiveData + CRSF_FRAME_NOT_COUNTED_BYTES,
             starboundRangerActiveFrame + starboundRangerActiveFrameOffset,
             mavlinkBytesThisChunk);
      starboundRangerActiveFrameOffset += mavlinkBytesThisChunk;
      DataUlSender.SetDataToTransmit(starboundRangerActiveData,
                                     mavlinkBytesThisChunk + CRSF_FRAME_NOT_COUNTED_BYTES);
    }
  }

  if (!DataUlSender.IsActive())
  {
    return false;
  }

  if (OtaIsFullRes)
  {
    otaPkt->full.data_ul.packetType = PACKET_TYPE_DATA;
    otaPkt->full.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
    otaPkt->full.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
      otaPkt->full.data_ul.payload, sizeof(otaPkt->full.data_ul.payload));
  }
  else
  {
    otaPkt->std.type = PACKET_TYPE_DATA;
    otaPkt->std.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
    otaPkt->std.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
      otaPkt->std.data_ul.payload, sizeof(otaPkt->std.data_ul.payload));
  }

  return true;
}

static void starboundRangerObserveMavlink(const uint8_t *buffer, uint16_t bufferSize)
{
  constexpr uint8_t MAVLINK2_STX = 0xfd;
  constexpr uint8_t MAVLINK2_IFLAG_SIGNED = 0x01;
  constexpr uint32_t MAVLINK_INTERBYTE_TIMEOUT_US = 1000000;
  const uint32_t now = micros();
  if (starboundRangerMavlinkFrameLen > 0 &&
      (uint32_t)(now - starboundRangerMavlinkLastByteUs) > MAVLINK_INTERBYTE_TIMEOUT_US)
  {
    starboundRangerMavlinkFrameLen = 0;
    ++starboundRangerParserResets;
  }

  starboundRangerUsbBytes += bufferSize;

  for (uint16_t i = 0; i < bufferSize; ++i)
  {
    const uint8_t c = buffer[i];
    if (starboundRangerMavlinkFrameLen == 0)
    {
      if (c != MAVLINK2_STX && c != MAVLINK_STX_MAVLINK1)
      {
        continue;
      }
      starboundRangerMavlinkFrame[starboundRangerMavlinkFrameLen++] = c;
      continue;
    }

    if (starboundRangerMavlinkFrameLen >= sizeof(starboundRangerMavlinkFrame))
    {
      starboundRangerMavlinkFrameLen = 0;
      continue;
    }

    starboundRangerMavlinkFrame[starboundRangerMavlinkFrameLen++] = c;
    if (starboundRangerMavlinkFrameLen < 2)
    {
      continue;
    }

    const uint8_t payloadLen = starboundRangerMavlinkFrame[1];
    const bool v2 = starboundRangerMavlinkFrame[0] == MAVLINK2_STX;
    const uint16_t frameLen = (v2 ? 10U : 6U) + payloadLen + 2U +
      ((v2 && starboundRangerMavlinkFrameLen > 2 && (starboundRangerMavlinkFrame[2] & MAVLINK2_IFLAG_SIGNED)) ? 13U : 0U);
    if (frameLen > sizeof(starboundRangerMavlinkFrame))
    {
      starboundRangerMavlinkFrameLen = 0;
      continue;
    }
    if (starboundRangerMavlinkFrameLen < frameLen)
    {
      continue;
    }

    // MAVLink1 commands (including remote OFF) still need to reach ArduPilot.
    // The local inspection and RTCM conversion below operate on MAVLink2.
    if (!v2)
    {
      starboundRangerQueueMavlinkFrame(starboundRangerMavlinkFrame, frameLen,
          starboundRangerMavlinkFrame[5] == MAVLINK_MSG_ID_GPS_RTCM_DATA);
      starboundRangerMavlinkFrameLen = 0;
      continue;
    }
    const bool consumedLocally = starboundRangerInspectMavlinkFrame(starboundRangerMavlinkFrame, frameLen);
    if (consumedLocally)
    {
      ++starboundRangerMavlinkFrames;
    }
    else
    {
      const uint32_t msgId = (uint32_t)starboundRangerMavlinkFrame[7] |
        ((uint32_t)starboundRangerMavlinkFrame[8] << 8) |
        ((uint32_t)starboundRangerMavlinkFrame[9] << 16);
      // MAVLink2 trims trailing zero bytes, so short RTCM fragments arrive with
      // payloadLen < MIN_LEN; the CRC is computed over the trimmed payload.
      const bool isRtcm = msgId == MAVLINK_MSG_ID_GPS_RTCM_DATA &&
        payloadLen > 0 && payloadLen <= MAVLINK_MSG_ID_GPS_RTCM_DATA_MIN_LEN &&
        starboundRangerMavlink2Crc(starboundRangerMavlinkFrame, payloadLen,
                                   MAVLINK_MSG_ID_GPS_RTCM_DATA_CRC) ==
          ((uint16_t)starboundRangerMavlinkFrame[10 + payloadLen] |
           ((uint16_t)starboundRangerMavlinkFrame[11 + payloadLen] << 8));
      if (isRtcm)
      {
        if (starboundRangerMavlinkFrame[2] & MAVLINK2_IFLAG_SIGNED)
          starboundRangerQueueMavlinkFrame(starboundRangerMavlinkFrame, frameLen, true);
        else
          starboundRangerHandleRtcmFrame(starboundRangerMavlinkFrame, payloadLen);
      }
      else if (msgId == MAVLINK_MSG_ID_GPS_RTCM_DATA)
      {
        starboundRangerRtcmNextFragment = -1;
        ++starboundRangerRtcmThinned;
      }
      else
      {
        starboundRangerQueueMavlinkFrame(starboundRangerMavlinkFrame, frameLen, false);
      }
    }
    starboundRangerMavlinkFrameLen = 0;
  }
  if (bufferSize > 0)
  {
    starboundRangerMavlinkLastByteUs = now;
  }
}

// Tracks MAVLink frame boundaries in the raw downlink byte stream written to
// USB so a local STATUSTEXT can be inserted without splitting a vehicle frame.
// It also reads the autopilot HEARTBEAT so the Ranger knows the real vehicle
// armed state (the handset's CH5 is usually a flight-mode switch on ArduPilot).
static uint16_t starboundRangerDlRemaining = 0;
static uint8_t starboundRangerDlHeader[17];
static uint8_t starboundRangerDlHeaderLen = 0;
static uint8_t starboundRangerDlHeaderNeeded = 0;
static uint8_t starboundRangerVehicleSysId = 1;
static volatile bool starboundRangerVehicleArmed = false;
static volatile uint32_t starboundRangerLastHeartbeatMs = 0;
static const char *volatile starboundRangerPendingNotice = nullptr;
static mavlink_message_t starboundHeartbeatRx{};
static mavlink_status_t starboundHeartbeatStatus{};

static bool starboundRangerVehicleIsArmed()
{
  // A known armed vehicle remains guarded if its telemetry disappears.
  // Otherwise use fresh autopilot state, with the handset as startup fallback.
  return starboundRangerLastHeartbeatMs != 0 &&
      (starboundRangerVehicleArmed || uint32_t(millis() - starboundRangerLastHeartbeatMs) < 3000)
      ? starboundRangerVehicleArmed : isArmed;
}

static void starboundRangerTrackDownlink(const uint8_t *data, uint8_t count)
{
  constexpr uint8_t HEARTBEAT_BASE_MODE_OFFSET = 6;
  constexpr uint8_t MAV_MODE_FLAG_ARMED = 0x80;
  for (uint8_t i = 0; i < count; ++i)
  {
    const uint8_t c = data[i];
    mavlink_message_t message;
    mavlink_status_t status;
    if (mavlink_frame_char_buffer(&starboundHeartbeatRx, &starboundHeartbeatStatus,
            c, &message, &status) == MAVLINK_FRAMING_OK &&
        message.msgid == MAVLINK_MSG_ID_HEARTBEAT &&
        message.compid == MAV_COMP_ID_AUTOPILOT1 && message.sysid != 0 && message.sysid != 255)
    {
      mavlink_heartbeat_t heartbeat{};
      mavlink_msg_heartbeat_decode(&message, &heartbeat);
      starboundRangerVehicleArmed = (heartbeat.base_mode & MAV_MODE_FLAG_ARMED) != 0;
      starboundRangerLastHeartbeatMs = millis();
      starboundRangerVehicleSysId = message.sysid;
    }
    if (starboundRangerDlRemaining > 0)
    {
      --starboundRangerDlRemaining;
      continue;
    }
    if (starboundRangerDlHeaderLen == 0)
    {
      if (c == 0xFE)
        starboundRangerDlHeaderNeeded = 6;
      else if (c == 0xFD)
        starboundRangerDlHeaderNeeded = 10;
      else
        continue;
    }
    starboundRangerDlHeader[starboundRangerDlHeaderLen++] = c;
    if (starboundRangerDlHeaderLen < starboundRangerDlHeaderNeeded)
    {
      continue;
    }

    const uint8_t *h = starboundRangerDlHeader;
    const bool v2 = h[0] == 0xFD;
    const uint8_t headerLen = v2 ? 10 : 6;
    const uint16_t frameLen = headerLen + h[1] + 2U + ((v2 && (h[2] & 0x01)) ? 13U : 0U);
    if (starboundRangerDlHeaderLen == headerLen)
    {
      // Capture up to base_mode so HEARTBEAT armed state can be read, but
      // never beyond the end of a short frame.
      const uint16_t wanted = headerLen + HEARTBEAT_BASE_MODE_OFFSET + 1U;
      starboundRangerDlHeaderNeeded = wanted < frameLen ? wanted : frameLen;
      if (starboundRangerDlHeaderLen < starboundRangerDlHeaderNeeded)
      {
        continue;
      }
    }

    starboundRangerDlRemaining = frameLen - starboundRangerDlHeaderLen;
    starboundRangerDlHeaderLen = 0;


  }
}

static void starboundRangerSendStatusText(const char *text, uint8_t severity, uint8_t sourceSystem = 0)
{
  // MAVLink copies exactly 50 bytes, even when the caller supplies a short
  // C string. Pad locally so ACKs/notices never read beyond that string.
  char padded[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN]{};
  strncpy(padded, text, sizeof(padded));
  mavlink_message_t msg;
  mavlink_msg_statustext_pack(sourceSystem ? sourceSystem : starboundRangerVehicleSysId, MAV_COMP_ID_TELEMETRY_RADIO, &msg,
                              severity, padded, 0, 0);
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  TxUSB->write(buffer, length);
}

// Queue occupancy is a pacing signal, not a delivery acknowledgement. Report
// post-conversion workload so host USB byte counts never accumulate compression
// debt. Keep the entire active frame reserved until its final block completes.
static void starboundRangerReportFlow()
{
  static bool reported = false;
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (reported && uint32_t(now - lastMs) < 250) return;
  uint32_t pending = starboundRangerMavlinkFrameLen;
  if (starboundRangerRtcmNextFragment >= 0 &&
      uint32_t(now - starboundRangerRtcmLastFragmentMs) <= 2000)
    pending += starboundRangerRtcmBufLen;
#if defined(PLATFORM_ESP32)
  portENTER_CRITICAL(&starboundRangerQueueMux);
#else
  noInterrupts();
#endif
  pending += starboundRangerActiveFrameSize;
  for (uint8_t i = 0; i < starboundRangerQueueCount; ++i)
    pending += starboundRangerQueue[(starboundRangerQueueRead + i) % STARBOUND_RANGER_QUEUE_DEPTH].size;
#if defined(PLATFORM_ESP32)
  portEXIT_CRITICAL(&starboundRangerQueueMux);
#else
  interrupts();
#endif
  char text[40];
  snprintf(text, sizeof(text), "ELRSFLOW:pending=%lu", (unsigned long)pending);
  starboundRangerSendStatusText(text, MAV_SEVERITY_INFO, 255);
  reported = true;
  lastMs = now;
}

// MobileRTK consumes cumulative confirmed uplink bytes, including the two-byte
// MAVLink transport header per block. Never imply delivery in receive-only
// broadcast mode. Silence on stalled counters lets the app use its fallback.
static void starboundRangerReportUplinkAck()
{
  static bool haveBaseline = false;
  static uint32_t lastReportMs = 0;
  static uint32_t lastReportedBytes = 0;
  if (!starboundRangerPilot || connectionState != connected ||
      starboundRangerDlRemaining != 0 || starboundRangerDlHeaderLen != 0)
    return;

  const uint32_t now = millis();
  starboundRangerReportFlow();
  const uint32_t confirmed = DataUlSender.GetConfirmedBytes();
  if (haveBaseline && (uint32_t(now - lastReportMs) < 1000 || confirmed == lastReportedBytes))
    return;

  char text[40];
  snprintf(text, sizeof(text), "ELRSACK:bytes=%lu", (unsigned long)confirmed);
  // MobileRTK accepts ELRSACK only from the radio/GCS system ID 255.
  starboundRangerSendStatusText(text, MAV_SEVERITY_INFO, 255);
  haveBaseline = true;
  lastReportMs = now;
  lastReportedBytes = confirmed;
}

// A frame boundary may occur inside an ELRS downlink block. Flush the vehicle
// bytes up to that boundary before inserting an ACK, then resume the stream.
// Waiting only for block boundaries can starve reports under continuous telemetry.
static void starboundRangerWriteDownlink(const uint8_t *data, uint8_t count)
{
  uint8_t start = 0;
  for (uint8_t i = 0; i < count; ++i)
  {
    starboundRangerTrackDownlink(data + i, 1);
    if (starboundRangerDlRemaining == 0 && starboundRangerDlHeaderLen == 0)
    {
      TxUSB->write(data + start, i + 1 - start);
      start = i + 1;
      starboundRangerReportUplinkAck();
    }
  }
  if (start < count) TxUSB->write(data + start, count - start);
}

static void starboundRangerReportRtcm()
{
  static uint32_t lastReportMs = 0;
  static uint32_t lastBytes = 0;
  const uint32_t now = millis();
  if (starboundRangerDlRemaining != 0 || starboundRangerDlHeaderLen != 0)
  {
    return;
  }
  const char *notice = starboundRangerPendingNotice;
  if (notice != nullptr)
  {
    starboundRangerPendingNotice = nullptr;
    starboundRangerSendStatusText(notice, MAV_SEVERITY_NOTICE);
    return;
  }
  if (now - lastReportMs < 5000 || starboundRangerRtcmIn == 0)
  {
    return;
  }
  const uint32_t bytes = starboundRangerRtcmBytesSent;
  const uint32_t rate = lastReportMs == 0 ? 0 : (bytes - lastBytes) * 1000U / (now - lastReportMs);
  lastReportMs = now;
  lastBytes = bytes;

  char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1]{};
  snprintf(text, sizeof(text), "SBTX in%lu m4 %lu sk%lu qd%lu ep%lu/%lu q%u %luB/s",
    (unsigned long)starboundRangerRtcmIn,
    (unsigned long)starboundRangerRtcmConvertedCount,
    (unsigned long)starboundRangerRtcmThinned,
    (unsigned long)starboundRangerRtcmQueueDrops,
    (unsigned long)starboundRangerEpochsSent,
    (unsigned long)starboundRangerEpochsSkipped,
    (unsigned)starboundRangerQueueCount,
    (unsigned long)rate);
  starboundRangerSendStatusText(text, MAV_SEVERITY_INFO);
}

static void starboundRangerSendDiagnostics()
{
  extern volatile bool busyTransmitting;
  static uint32_t lastReportMs = 0;
  static uint32_t lastFrameCount = 0;
  const uint32_t now = millis();
  const uint32_t frameCount = starboundRangerMavlinkFrames;
  if (frameCount == lastFrameCount && (uint32_t)(now - lastReportMs) < 1000U)
  {
    return;
  }

  lastFrameCount = frameCount;
  lastReportMs = now;
  TxUSB->printf(
    "SBDBG ms=%lu usb=%lu frames=%lu queue=%u drops=%lu resets=%lu rf=%lu done=%lu busy=%u partial=%u color=%06lX rate=%u switch=%u freq=%lu iq=%u power=%u uid=%u,%u,%u,%u,%u,%u wakefw=4\r\n",
    (unsigned long)now,
    (unsigned long)starboundRangerUsbBytes,
    (unsigned long)frameCount,
    (unsigned)starboundRangerQueueCount,
    (unsigned long)starboundRangerQueueDrops,
    (unsigned long)starboundRangerParserResets,
    (unsigned long)starboundRangerRfPackets,
    (unsigned long)starboundRangerTxDone,
    busyTransmitting ? 1U : 0U,
    (unsigned)starboundRangerMavlinkFrameLen,
    (unsigned long)(starboundRangerTransmitColor & 0xFFFFFF),
    (unsigned)config.GetRate(),
    (unsigned)config.GetSwitchMode(),
    (unsigned long)Radio.currFreq,
    Radio.IQinverted ? 1U : 0U,
    (unsigned)config.GetPower(),
    (unsigned)UID[0],
    (unsigned)UID[1],
    (unsigned)UID[2],
    (unsigned)UID[3],
    (unsigned)UID[4],
    (unsigned)UID[5]);
}
#endif

LQCALC<100> LqTQly;

volatile bool busyTransmitting;
static volatile bool ModelUpdatePending;

uint8_t MSPDataPackage[5];
#define BindingSpamAmount 25
static uint8_t BindingSendCount;
bool RxWiFiReadyToSend = false;

static TxTlmRcvPhase_e TelemetryRcvPhase = ttrpTransmitting;
StubbornReceiver DataDlReceiver;
StubbornSender DataUlSender;
uint8_t CRSFinBuffer[CRSF_MAX_PACKET_LEN+1];

CRSFRouter crsfRouter;
TXModuleEndpoint crsfTransmitter;
TXOTAConnector otaConnector;
TXUSBConnector usbConnector;
CRSFParser crsfParser;

device_affinity_t ui_devices[] = {
  {&Handset_device, 1},
  {&LED_device, 0},
  {&RGB_device, 0},
  {&TXLUA_device, 1},
  {&ADC_device, 1},
  {&WIFI_device, 0},
  {&Button_device, 0},
#if defined(PLATFORM_ESP32)
  {&Backpack_device, 0},
  {&BLE_device, 0},
#if !defined(PLATFORM_ESP32_C3)
  {&Screen_device, 0},
  {&Gsensor_device, 0},
  {&Thermal_device, 0},
  {&PDET_device, 0},
#endif
#endif
  {&VTX_device, 0}
};

static bool diversityAntennaState = LOW;

static bool inGeminiMode()
{
    return isDualRadio() && config.GetAntennaMode() == TX_RADIO_MODE_GEMINI;
}

void switchDiversityAntennas()
{
  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    diversityAntennaState = !diversityAntennaState;
    digitalWrite(GPIO_PIN_ANT_CTRL, diversityAntennaState);
  }
}

void ICACHE_RAM_ATTR LinkStatsFromOta(OTA_LinkStats_s * const ls)
{
  int8_t snrScaled = ls->SNR;
  DynamicPower_TelemetryUpdate(snrScaled);

  // Antenna is the high bit in the RSSI_1 value
  // RSSI received is signed, inverted polarity (positive value = -dBm)
  // OpenTX's value is signed and will display +dBm and -dBm properly
  linkStats.uplink_RSSI_1 = -(ls->uplink_RSSI_1);
  linkStats.uplink_RSSI_2 = -(ls->uplink_RSSI_2);
  linkStats.uplink_Link_quality = ls->lq;
#if defined(DEBUG_FREQ_CORRECTION)
  // Don't descale the FreqCorrection value being send in SNR
  linkStats.uplink_SNR = snrScaled;
#else
  linkStats.uplink_SNR = SNR_DESCALE(snrScaled);
#endif
  linkStats.active_antenna = ls->antenna;
  connectionHasModelMatch = ls->modelMatch;
  // -- downlink_SNR / downlink_RSSI is updated for any packet received, not just Linkstats
  // -- uplink_TX_Power is updated when sending to the handset, so it updates when missing telemetry
  // -- rf_mode is updated when we change rates
  // -- downlink_Link_quality is updated before the LQ period is incremented

  // The Rx only has a single radio.  Force the Tx out of Gemini mode.
  if (inGeminiMode() && !ls->trueDiversityAvailable)
  {
      config.SetAntennaMode(TX_RADIO_MODE_SWITCH);
  }
}

/***
 * @brief Receive downlink data from payload buffers in OTA_Packet_s structures and merge Gemini payload buffers
 * @param pi1 packageIndex from Radio.RXdataBuffer
 * @param pi2 packageIndex from Radio.RXdataBufferSecond (not used if not Gemini)
 * @param data1 pointer to payload from Radio.RXdataBuffer
 * @param data2 pointer to payload from Radio.RXdataBufferSecond (not used if not Gemini)
 * @param dataLen sizeof payload data in both data1 and data2
 * @param stubbornAck StubbornSender ack bit from either buffer (should be same)
 */
void ICACHE_RAM_ATTR ProcessOtaDataDl(uint8_t pi1, uint8_t pi2, uint8_t *data1, uint8_t *data2, size_t dataLen, bool stubbornAck)
{
  static uint8_t packageIndexRadio1 = 0xFF;
  static uint8_t packageIndexRadio2 = 0xFF;
  constexpr size_t geminiSpanBufferSize = 2 * ELRS8_DATA_DL_BYTES_PER_CALL; // 2 * whatever the largest payload will be
  static uint8_t geminiSpanBuffer[geminiSpanBufferSize] = {0};

  // Gemini downlink data transfer uses both radios to double to downlink data instead of being redundant copies
  // Build the "span" buffer from the two downlink packet buffers as the two halves come in
  if (inGeminiMode())
  {
      if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1)
      {
          packageIndexRadio1 = pi1;
          memcpy(geminiSpanBuffer, data1, dataLen);
      }
      else
      {
          packageIndexRadio2 = pi1;
          memcpy(&geminiSpanBuffer[dataLen], data1, dataLen);
      }

      if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1 && Radio.hasSecondRadioGotData)
      {
          packageIndexRadio2 = pi2;
          memcpy(&geminiSpanBuffer[dataLen], data2, dataLen);
      }
      else if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_2 && Radio.hasSecondRadioGotData)
      {
          packageIndexRadio1 = pi2;
          memcpy(geminiSpanBuffer, data2, dataLen);
      }

      if (packageIndexRadio1 == packageIndexRadio2 && packageIndexRadio1 != 0xFF)
      {
          DataUlSender.ConfirmCurrentPayload(stubbornAck);
          DataDlReceiver.ReceiveData(packageIndexRadio1, geminiSpanBuffer, 2 * dataLen);
          packageIndexRadio1 = 0xFF;
          packageIndexRadio2 = 0xFF;
      }
  }
  else
  {
      DataUlSender.ConfirmCurrentPayload(stubbornAck);
      DataDlReceiver.ReceiveData(pi1, data1, dataLen);
  }
}

static bool ICACHE_RAM_ATTR ProcessDownlinkPacket(SX12xxDriverCommon::rx_status const status)
{
  if (status != SX12xxDriverCommon::SX12XX_RX_OK)
  {
    DBGLN("TLM HW CRC error");
    return false;
  }

  OTA_Packet_s * const otaPktPtr = (OTA_Packet_s * const)Radio.RXdataBuffer;
  OTA_Packet_s * const otaPktPtrSecond = (OTA_Packet_s * const)Radio.RXdataBufferSecond;

  if (!OtaValidatePacketCrc(otaPktPtr))
  {
    DBGLN("TLM crc error");
    return false;
  }

  LastTLMpacketRecv_Ms = millis();
  LqTQly.add();

  Radio.CheckForSecondPacket();
  if (Radio.hasSecondRadioGotData)
  {
    if (!OtaValidatePacketCrc(otaPktPtrSecond))
    {
      Radio.hasSecondRadioGotData = false;
    }
  }

  Radio.GetLastPacketStats();
  linkStats.downlink_SNR = SNR_DESCALE(Radio.LastPacketSNRRaw);
  linkStats.downlink_RSSI_1 = Radio.LastPacketRSSI;
  linkStats.downlink_RSSI_2 = Radio.LastPacketRSSI2;

  // Full res mode
  if (OtaIsFullRes)
  {
    OTA_Packet8_s * const ota8 = (OTA_Packet8_s * const)otaPktPtr;
    OTA_Packet8_s * const ota8Second = (OTA_Packet8_s * const)otaPktPtrSecond;

    switch (otaPktPtr->std.type)
    {
      case PACKET_TYPE_LINKSTATS:
        LinkStatsFromOta(&ota8->data_dl.ul_link_stats.stats);

        ProcessOtaDataDl(
          ota8->data_dl.packageIndex, ota8Second->data_dl.packageIndex,
          ota8->data_dl.ul_link_stats.payload,
          ota8Second->data_dl.ul_link_stats.payload,
          sizeof(ota8->data_dl.ul_link_stats.payload),
          ota8->data_dl.stubbornAck
        );
        break;

      case PACKET_TYPE_DATA:
        if (firmwareOptions.is_airport)
        {
          OtaUnpackAirportData(otaPktPtr, &apOutputBuffer);
        }
        else
        {
          ProcessOtaDataDl(
            ota8->data_dl.packageIndex, ota8Second->data_dl.packageIndex,
            ota8->data_dl.payload,
            ota8Second->data_dl.payload,
            sizeof(ota8->data_dl.payload),
            ota8->data_dl.stubbornAck
          );
        }
        break;
    }
  }
  // Std res mode
  else
  {
    switch (otaPktPtr->std.type)
    {
      case PACKET_TYPE_LINKSTATS:
        LinkStatsFromOta(&otaPktPtr->std.data_dl.ul_link_stats.stats);

        ProcessOtaDataDl(
          otaPktPtr->std.data_dl.packageIndex, otaPktPtrSecond->std.data_dl.packageIndex,
          otaPktPtr->std.data_dl.ul_link_stats.payload,
          otaPktPtrSecond->std.data_dl.ul_link_stats.payload,
          sizeof(otaPktPtr->std.data_dl.ul_link_stats.payload),
          otaPktPtr->std.data_dl.stubbornAck
        );
        break;

      case PACKET_TYPE_DATA:
        if (firmwareOptions.is_airport)
        {
          OtaUnpackAirportData(otaPktPtr, &apOutputBuffer);
        }
        else
        {
          ProcessOtaDataDl(
            otaPktPtr->std.data_dl.packageIndex, otaPktPtrSecond->std.data_dl.packageIndex,
            otaPktPtr->std.data_dl.payload,
            otaPktPtrSecond->std.data_dl.payload,
            sizeof(otaPktPtr->std.data_dl.payload),
            otaPktPtr->std.data_dl.stubbornAck
          );
        }
        break;
    }
  }

  return true;
}

expresslrs_tlm_ratio_e ICACHE_RAM_ATTR UpdateTlmRatioEffective()
{
  expresslrs_tlm_ratio_e ratioConfigured = (expresslrs_tlm_ratio_e)config.GetTlm();
  // default is suggested rate for TLM_RATIO_STD/TLM_RATIO_DISARMED
  expresslrs_tlm_ratio_e retVal = ExpressLRS_currAirRate_Modparams->TLMinterval;
  bool updateTelemDenom = true;

  // TLM ratio is boosted until there is one complete sync cycle with no BoostRequest
  if (syncTelemBoostState == stbBoosting)
  {
    syncTelemBoostState = stbIdle;
  }

  if (syncTelemBoostState == stbRequested)
  {
    syncTelemBoostState = stbBoosting;
    retVal = TLM_RATIO_1_2;
  }
  // If Armed, telemetry is disabled, otherwise use STD
  else if (ratioConfigured == TLM_RATIO_DISARMED)
  {
    if (isArmed)
    {
      retVal = TLM_RATIO_NO_TLM;
      // Avoid updating ExpressLRS_currTlmDenom until connectionState == disconnected
      if (connectionState == connected)
        updateTelemDenom = false;
    }
  }
  else if (ratioConfigured != TLM_RATIO_STD)
  {
    retVal = ratioConfigured;
  }

  if (updateTelemDenom)
  {
    uint8_t newTlmDenom = TLMratioEnumToValue(retVal);
    // Delay going into disconnected state when the TLM ratio increases
    if (connectionState == connected && ExpressLRS_currTlmDenom > newTlmDenom)
      LastTLMpacketRecv_Ms = SyncPacketLastSent;
    ExpressLRS_currTlmDenom = newTlmDenom;
  }

  return retVal;
}

void ICACHE_RAM_ATTR GenerateSyncPacketData(OTA_Sync_s * const syncPtr)
{
  const uint8_t SwitchEncMode = config.GetSwitchMode();
  const uint8_t Index = (syncSpamCounter) ? config.GetRate() : ExpressLRS_currAirRate_Modparams->index;

  if (syncSpamCounter)
    --syncSpamCounter;

  if (syncSpamCounterAfterRateChange && Index == ExpressLRS_currAirRate_Modparams->index)
  {
    --syncSpamCounterAfterRateChange;
    if (connectionState == connected) // We are connected again after a rate change.  No need to keep spaming sync.
      syncSpamCounterAfterRateChange = 0;
  }

  SyncPacketLastSent = millis();

  expresslrs_tlm_ratio_e newTlmRatio = UpdateTlmRatioEffective();

  syncPtr->fhssIndex = FHSSgetCurrIndex();
  syncPtr->nonce = OtaNonce;
  syncPtr->rfRateEnum = get_elrs_airRateConfig(Index)->enum_rate;
  syncPtr->switchEncMode = SwitchEncMode;
  syncPtr->newTlmRatio = newTlmRatio - TLM_RATIO_NO_TLM;
  syncPtr->geminiMode = inGeminiMode();
  syncPtr->otaProtocol = config.GetLinkMode();
  syncPtr->UID4 = UID[4];
  syncPtr->UID5 = UID[5];

  // For model match, the last byte of the binding ID is XORed with the inverse of the modelId
  if (!InBindingMode && config.GetModelMatch())
  {
    syncPtr->UID5 ^= (~crsfTransmitter.modelId) & MODELMATCH_MASK;
  }
}

uint8_t adjustPacketRateForBaud(const uint8_t rateIndex)
{
  return get_elrs_HandsetRate_max(rateIndex, handset->getMinPacketInterval());
}

uint8_t adjustSwitchModeForAirRate(OtaSwitchMode_e eSwitchMode, uint8_t packetSize)
{
    // Only the fullres modes have 3 switch modes, so reset the switch mode if outside the
    // range for 4ch mode
    if (packetSize == OTA4_PACKET_SIZE && eSwitchMode > smHybridOr16ch)
        return smWideOr8ch;
    return eSwitchMode;
}

void SetRFLinkRate(uint8_t index, bool force = false) // Set speed of RF link
{
  expresslrs_mod_settings_s *const ModParams = get_elrs_airRateConfig(index);
  expresslrs_rf_pref_params_s *const RFperf = get_elrs_RFperfParams(index);
  // Binding always uses invertIQ
  bool invertIQ = InBindingMode || (UID[5] & 0x01);
  OtaSwitchMode_e newSwitchMode = (OtaSwitchMode_e)config.GetSwitchMode();

  bool subGHz = FHSSconfig->freq_center < 1000000000;
#if defined(RADIO_LR1121)
  if (FHSSuseDualBand && subGHz)
  {
      subGHz = FHSSconfigDualBand->freq_center < 1000000000;
  }
#endif

  if (!force && (ModParams == ExpressLRS_currAirRate_Modparams)
    && (RFperf == ExpressLRS_currAirRate_RFperfParams)
    && (subGHz || invertIQ == Radio.IQinverted)
    && (OtaSwitchModeCurrent == newSwitchMode)
    && (!InBindingMode))  // binding mode must always execute code below to set frequency
    return;

  DBGLN("set rate %u", index);
  uint32_t interval = ModParams->interval;
#if defined(DEBUG_FREQ_CORRECTION) && defined(RADIO_SX128X)
  interval = interval * 12 / 10; // increase the packet interval by 20% to allow adding packet header
#endif
  hwTimer::updateInterval(interval);

#if defined(RADIO_LR1121)
  FHSSusePrimaryFreqBand = !RadioBandMod::isB2G4(ModParams->radio_type);
  FHSSuseDualBand = RadioBandMod::isBDUAL(ModParams->radio_type);
#endif

  Radio.Config(ModParams->bw, ModParams->sf, ModParams->cr, FHSSgetInitialFreq(),
               ModParams->PreambleLen, invertIQ, ModParams->PayloadLength
#if defined(RADIO_SX128X)
               , OtaGetUidSeed(), OtaCrcInitializer, ModParams->radio_type
#endif
#if defined(RADIO_LR1121)
               , ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4]
#endif
               );

#if defined(RADIO_LR1121)
  if (FHSSuseDualBand)
  {
    Radio.Config(ModParams->bw2, ModParams->sf2, ModParams->cr2, FHSSgetInitialGeminiFreq(),
                ModParams->PreambleLen2, invertIQ, ModParams->PayloadLength,
                ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4], SX12XX_Radio_2);
  }
#endif

  Radio.FuzzySNRThreshold = (RFperf->DynpowerSnrThreshUp == DYNPOWER_SNR_THRESH_NONE) ? 0 : (RFperf->DynpowerSnrThreshUp - RFperf->DynpowerSnrThreshDn);

  if (inGeminiMode() || FHSSuseDualBand)
  {
    Radio.SetFrequencyReg(FHSSgetInitialGeminiFreq(), SX12XX_Radio_2, false);
  }

  // InitialFreq has been set, so lets also reset the FHSS Idx and Nonce.
  FHSSsetCurrIndex(0);
  OtaNonce = 0;

  OtaUpdateSerializers(newSwitchMode, ModParams->PayloadLength);
  DataUlSender.setMaxPackageIndex(ELRS_MSP_MAX_PACKAGES);
  DataDlReceiver.setMaxPackageIndex(OtaIsFullRes ? ELRS8_DATA_DL_MAX_PACKAGES : ELRS4_DATA_DL_MAX_PACKAGES);

  ExpressLRS_currAirRate_Modparams = ModParams;
  ExpressLRS_currAirRate_RFperfParams = RFperf;
  linkStats.rf_Mode = ModParams->enum_rate;

  handset->setPacketInterval(interval * ExpressLRS_currAirRate_Modparams->numOfSends);
  setConnectionState(disconnected);
  rfModeLastChangedMS = millis();
}

void ICACHE_RAM_ATTR SendRCdataToRF()
{
  // Do not send a stale channels packet to the RX if one has not been received from the handset
  // *Do* send data if a packet has never been received from handset and the timer is running
  // this is the case when bench testing and TXing without a handset
  bool dontSendChannelData = false;
#if defined(STARBOUND_RANGER)
  dontSendChannelData = !starboundRangerPilot;
#endif
  uint32_t lastRcData = handset->GetRCdataLastRecv();
#if defined(STARBOUND_RANGER)
  if (starboundRangerPilot && (!lastRcData || uint32_t(micros() - lastRcData) > 1000000U)) return;
#endif
  if (lastRcData && (micros() - lastRcData > 1000000))
  {
    // The tx is in Mavlink mode and without a valid crsf or RC input.  Do not send stale or fake zero packet RC!
    // Only send SYNC and DATA packets.
    if (config.GetLinkMode() == TX_MAVLINK_MODE
#if defined(STARBOUND_RANGER)
      && starboundRangerHasSeenMavlink
#endif
      )
    {
      dontSendChannelData = true;
    }
    else
    {
      return;
    }
  }

  busyTransmitting = true;

  // ESP requires word aligned buffer
  WORD_ALIGNED_ATTR OTA_Packet_s otaPkt = {0};
  uint32_t const now = millis();
  static uint8_t syncSlot;

  const bool isTlmDisarmed = config.GetTlm() == TLM_RATIO_DISARMED;
  uint32_t SyncInterval = (connectionState == connected && !isTlmDisarmed) ? ExpressLRS_currAirRate_RFperfParams->SyncPktIntervalConnected : ExpressLRS_currAirRate_RFperfParams->SyncPktIntervalDisconnected;
  bool skipSync = InBindingMode ||
    // TLM_RATIO_DISARMED keeps sending sync packets even when armed until the RX stops sending telemetry and the TLM=Off has taken effect
    (isTlmDisarmed && isArmed && (ExpressLRS_currTlmDenom == 1));

  uint8_t NonceFHSSresult = OtaNonce % ExpressLRS_currAirRate_Modparams->FHSShopInterval;

  // Sync spam only happens on slot 1 and 2 and can't be disabled
  if (
#if defined(STARBOUND_RANGER)
      starboundRangerPilot &&
#endif
      (syncSpamCounter || (syncSpamCounterAfterRateChange && FHSSonSyncChannel())) && (NonceFHSSresult == 1 || NonceFHSSresult == 2))
  {
    otaPkt.std.type = PACKET_TYPE_SYNC;
    GenerateSyncPacketData(OtaIsFullRes ? &otaPkt.full.sync.sync : &otaPkt.std.sync);
    syncSlot = 0; // reset the sync slot in case the new rate (after the syncspam) has a lower FHSShopInterval
  }
  // Regular sync rotates through 4x slots, twice on each slot, and telemetry pushes it to the next slot up
  // But only on the sync FHSS channel and with a timed delay between them
  else if (
#if defined(STARBOUND_RANGER)
      starboundRangerPilot &&
#endif
      (!skipSync) && ((syncSlot / 2) <= NonceFHSSresult) && (now - SyncPacketLastSent > SyncInterval) && FHSSonSyncChannel())
  {
    otaPkt.std.type = PACKET_TYPE_SYNC;
    GenerateSyncPacketData(OtaIsFullRes ? &otaPkt.full.sync.sync : &otaPkt.std.sync);
    syncSlot = (syncSlot + 1) % (ExpressLRS_currAirRate_Modparams->FHSShopInterval * 2);
  }
  else
  {
    if (firmwareOptions.is_airport)
    {
      OtaPackAirportData(&otaPkt, &apInputBuffer);
    }
    else if (
#if defined(STARBOUND_RANGER)
      !starboundRangerPilot || (NextPacketIsDataUl && (DataUlSender.IsActive() || starboundRangerActiveFrameSize || starboundRangerQueueCount || starboundRangerRxWifiPending))
#else
      (NextPacketIsDataUl && DataUlSender.IsActive()) || dontSendChannelData
#endif
      )
    {
#if defined(STARBOUND_RANGER)
      if (!starboundRangerPackDataUl(&otaPkt))
      {
        busyTransmitting = false;
        return;
      }
#else
      otaPkt.std.type = PACKET_TYPE_DATA;
      if (OtaIsFullRes)
      {
        otaPkt.full.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
          otaPkt.full.data_ul.payload,
          sizeof(otaPkt.full.data_ul.payload));
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
          otaPkt.full.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
      }
      else
      {
        otaPkt.std.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
          otaPkt.std.data_ul.payload,
          sizeof(otaPkt.std.data_ul.payload));
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
          otaPkt.std.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
      }
#endif

      // send channel data next so the channel messages also get sent during data uplink transmissions
      NextPacketIsDataUl = false;
      // counter can be increased even for normal DataUl messages since it's reset if a real bind message should be sent
      BindingSendCount++;
      // If not in TlmBurst, request a sync packet soon to trigger higher download bandwidth for reply
      if (syncTelemBoostState == stbIdle)
        syncSpamCounter = 1;
      syncTelemBoostState = stbRequested;
    }
    else
    {
      // always enable DataUl after a channel package since the slot is only used if DataUlSender has data to send
      NextPacketIsDataUl = true;

      OtaPackChannelData(&otaPkt, ChannelData, DataDlReceiver.GetCurrentConfirm());
    }
  }

  ///// Next, Calculate the CRC and put it into the buffer /////
  OtaGeneratePacketCrc(&otaPkt);

  SX12XX_Radio_Number_t transmittingRadio = SX12XX_Radio_All;

  if (isDualRadio())
  {
    // Single antenna modes: tx on one antenna, and true diversity rx for tlm reception.
    switch (config.GetAntennaMode())
    {
    case TX_RADIO_MODE_ANT_1:
      transmittingRadio = SX12XX_Radio_1;
      break;
    case TX_RADIO_MODE_ANT_2:
      transmittingRadio = SX12XX_Radio_2;
      break;
    case TX_RADIO_MODE_SWITCH:
      transmittingRadio = OtaNonce%2 == 0 ? SX12XX_Radio_1 : SX12XX_Radio_2;
      break;
    default:
      break;
    }
  }

#if defined(Regulatory_Domain_EU_CE_2400)
  transmittingRadio = LbtChannelIsClear(transmittingRadio);   // weed out the radio(s) if channel in use

  if (transmittingRadio == SX12XX_Radio_NONE)
  {
    // No packet will be sent due to LBT.
    // Defer TXdoneCallback() to prepare for TLM when the IRQ is normally triggered.
    deferExecutionMicros(ExpressLRS_currAirRate_RFperfParams->TOA, Radio.TXdoneCallback);
  }
  else
#endif
  {
#if defined(STARBOUND_RANGER)
    ++starboundRangerRfPackets;
#endif
    Radio.TXnb((uint8_t*)&otaPkt, false, (uint8_t*)&otaPkt, transmittingRadio);
  }
}

void ICACHE_RAM_ATTR nonceAdvance()
{
  OtaNonce++;
#if defined(STARBOUND_RANGER)
  if (!starboundRangerPilot) return;
#endif
  if ((OtaNonce + 1) % ExpressLRS_currAirRate_Modparams->FHSShopInterval == 0)
  {
    ++FHSSptr;
  }
}

/*
 * Called as the TOCK timer ISR when there is a CRSF connection from the handset
 */
void ICACHE_RAM_ATTR timerCallback()
{
#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
  if (remoteWakeActive) return;
#endif
  /* If we are busy writing to EEPROM (committing config changes) then we just advance the nonces, i.e. no SPI traffic */
  if (commitInProgress)
  {
    nonceAdvance();
    return;
  }

  // Sync OpenTX to this point
  if (!(OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends))
  {
    handset->JustSentRFpacket();
  }

  // Do not transmit or advance FHSS/Nonce until in disconnected/connected state
  if (connectionState == awaitingModelId)
    return;

  // Tx Antenna Diversity
  if ((OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends == 0 || // Swicth with new packet data
      OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends == ExpressLRS_currAirRate_Modparams->numOfSends / 2) && // Swicth in the middle of DVDA sends
      TelemetryRcvPhase == ttrpTransmitting) // Only switch when transmitting.  A diversity rx will send tlm back on the best antenna.  So don't switch away from it.
  {
    switchDiversityAntennas();
  }

  // Nonce advances on every timer tick
  if (!InBindingMode)
    OtaNonce++;

  // If HandleTLM has started Receive mode, TLM packet reception should begin shortly
  // Skip transmitting on this slot
  if (TelemetryRcvPhase == ttrpPreReceiveGap)
  {
    TelemetryRcvPhase = ttrpExpectingTelem;
#if defined(Regulatory_Domain_EU_CE_2400)
    // Use downlink LQ for LBT success ratio instead for EU/CE reg domain
    linkStats.downlink_Link_quality = LBTSuccessCalc.getLQ();
#else
    linkStats.downlink_Link_quality = LqTQly.getLQ();
#endif
    LqTQly.inc();
    return;
  }
  else if (TelemetryRcvPhase == ttrpExpectingTelem && !LqTQly.currentIsSet())
  {
    // Indicate no telemetry packet received to the DP system
    DynamicPower_TelemetryUpdate(DYNPOWER_UPDATE_MISSED);
  }

  TelemetryRcvPhase = ttrpTransmitting;

  SendRCdataToRF();
}

static void UARTdisconnected()
{
  hwTimer::stop();
  setConnectionState(noCrossfire);
  // Since not going from connected -> disconnected, set LQ=0 to make sure the handset knows we stopped TXing when it comes back
  linkStats.uplink_Link_quality = 0;
}

static void UARTconnected()
{
  webserverPreventAutoStart = true;
  rfModeLastChangedMS = millis(); // force syncspam on first packets

#if defined(STARBOUND_RANGER)
  config.SetRate(enumRatetoIndexSafe(starboundRangerPilot ? RATE_LORA_2G4_333HZ_8CH : RATE_LORA_2G4_250HZ));
  config.SetLinkMode(TX_MAVLINK_MODE);
  config.SetTlm(starboundRangerPilot ? TLM_RATIO_1_2 : TLM_RATIO_NO_TLM);
  config.SetSwitchMode(smWideOr8ch);
  config.SetModelMatch(false);
  setConnectionState(disconnected);
#else
  auto index = adjustPacketRateForBaud(config.GetRate());
  config.SetRate(index);
  if (connectionState == noCrossfire || connectionState < MODE_STATES)
  {
    // When CRSF first connects, always go into a brief delay before
    // starting to transmit, to make sure a ModelID update isn't coming
    // right behind it
    setConnectionState(awaitingModelId);
  }
#endif
  // But start the timer to get OpenTX sync going and a ModelID update sent
  hwTimer::resume();
}

void ResetPower()
{
  // Dynamic Power starts at MinPower unless armed
  // (user may be turning up the power while flying and dropping the power may compromise the link)
  if (config.GetDynamicPower())
  {
    if (!isArmed)
    {
      // if dynamic power enabled and not armed then set to MinPower
      POWERMGNT::setPower(MinPower);
    }
    else if (POWERMGNT::currPower() < config.GetPower())
    {
      // if the new config is a higher power then set it, otherwise leave it alone
      POWERMGNT::setPower((PowerLevels_e)config.GetPower());
    }
  }
  else
  {
    POWERMGNT::setPower((PowerLevels_e)config.GetPower());
  }
  // TLM interval is set on the next SYNC packet
}

static void ChangeRadioParams()
{
  ModelUpdatePending = false;
  ResetPower(); // Call before SetRFLinkRate(). The LR1121 Radio lib can now set the correct output power in Config().
  SetRFLinkRate(config.GetRate());
  LbtEnableIfRequired();
}

void ModelUpdateReq()
{
  // Force synspam with the current rate parameters in case already have a connection established
  if (config.SetModelId(crsfTransmitter.modelId))
  {
    syncSpamCounter = syncSpamAmount;
    syncSpamCounterAfterRateChange = syncSpamAmountAfterRateChange;
    ModelUpdatePending = true;
  }

  devicesTriggerEvent(EVENT_MODEL_SELECTED);

  // Jump from awaitingModelId to transmitting to break the startup delay now
  // that the ModelID has been confirmed by the handset
  if (connectionState == awaitingModelId)
  {
    setConnectionState(disconnected);
  }
}

static void ConfigChangeCommit()
{
  // Write the uncommitted eeprom values (may block for a while)
  uint32_t changes = config.Commit();
  // Change params after the blocking finishes as a rate change will change the radio freq
  ChangeRadioParams();
  // Clear the commitInProgress flag so normal processing resumes
  commitInProgress = false;
  devicesTriggerEvent(changes);
}

static void CheckConfigChangePending()
{
  if (config.IsModified() || ModelUpdatePending)
  {
    // Keep transmitting sync packets until the spam counter runs out
    if (syncSpamCounter > 0)
      return;

    // wait until no longer transmitting
    while (busyTransmitting);
    // Set the commitInProgress flag to prevent any other RF SPI traffic during the commit from RX or scheduled TX
    commitInProgress = true;
    // If telemetry expected in the next interval, the radio was in RX mode
    // and will skip sending the next packet when the timer resumes.
    // Return to normal send mode because if the skipped packet happened
    // to be on the last slot of the FHSS the skip will prevent FHSS
    if (TelemetryRcvPhase != ttrpTransmitting)
    {
      Radio.SetTxIdleMode();
      TelemetryRcvPhase = ttrpTransmitting;
    }
    ConfigChangeCommit();
  }
}

bool ICACHE_RAM_ATTR RXdoneISR(SX12xxDriverCommon::rx_status const status)
{
  // busyTransmitting is required here to prevent accidental rxdone IRQs due to interference triggering RXdoneISR.
  if (LqTQly.currentIsSet() || busyTransmitting)
  {
    return false; // Already received tlm, do not run ProcessDownlinkPacket() again.
  }

  LbtCcaTimerStart();
  const bool packetSuccessful = ProcessDownlinkPacket(status);
  return packetSuccessful;
}

void ICACHE_RAM_ATTR TXdoneISR()
{
  if (!busyTransmitting)
  {
    return; // Already finished transmission and do not call HandleFHSS() a second time, which may hop the frequency!
  }

#if defined(STARBOUND_RANGER)
  ++starboundRangerTxDone;
  if (!starboundRangerPilot) { busyTransmitting = false; return; }
#endif

  if (connectionState != awaitingModelId)
  {
    const uint8_t modResult = (OtaNonce + 1) % ExpressLRS_currAirRate_Modparams->FHSShopInterval;

    // If TLM enabled and next packet is going to be telemetry, or in LBT mode, start listening to have a large receive window (time-wise)
    const bool nextIsTLM = ExpressLRS_currTlmDenom != 1 && ((OtaNonce + 1) % ExpressLRS_currTlmDenom) == 0;
    const bool doRx = nextIsTLM || LbtIsEnabled;

    // If the next packet should be on the next FHSS frequency, do the hop
    if (!InBindingMode && modResult == 0)
    {
      // Gemini mode
      // If using DualBand always set the correct frequency band to the radios.  The HighFreq/LowFreq Tx amp is set during config.
      if (inGeminiMode() || FHSSuseDualBand)
      {
        // Optimises the SPI traffic order.
        if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1)
        {
          const uint32_t freqRadio = FHSSgetNextFreq();
          Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_2, doRx);
          Radio.SetFrequencyReg(freqRadio, SX12XX_Radio_1, doRx);
        }
        else
        {
          Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_1, doRx);
          Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_2, doRx);
        }
      }
      else
      {
        Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_All, doRx);
      }
    }
    else if (doRx)
    {
      Radio.RXnb();
    }

    // If TLM enabled and next packet is going to be telemetry
    if (nextIsTLM)
    {
      TelemetryRcvPhase = ttrpPreReceiveGap;
    }
    else if (doRx)
    {
      LbtCcaTimerStart();
    }
  }
  busyTransmitting = false;
}

static void UpdateConnectDisconnectStatus()
{
  // Number of telemetry packets which can be lost in a row before going to disconnected state
  constexpr unsigned RX_LOSS_CNT = 5;
  // Must be at least 512ms and +2 to account for any rounding down and partial millis()
  const uint32_t msConnectionLostTimeout = std::max((uint32_t)512U,
    (uint32_t)ExpressLRS_currTlmDenom * ExpressLRS_currAirRate_Modparams->interval / (1000U / RX_LOSS_CNT)
    ) + 2U;
  // Capture the last before now so it will always be <= now
  const uint32_t lastTlmMillis = LastTLMpacketRecv_Ms;
  const uint32_t now = millis();
  if (lastTlmMillis && ((now - lastTlmMillis) <= msConnectionLostTimeout))
  {
    if (connectionState != connected)
    {
      DBGLN("got downlink conn");
      RxDisconnected_Ms = 0;
      setConnectionState(connected);

      apInputBuffer.flush();
      apOutputBuffer.flush();
      uartInputBuffer.flush();
    }
  }
  // If past RX_LOSS_CNT, or in awaitingModelId state for longer than DisconnectTimeoutMs, go to disconnected
  else if (connectionState == connected ||
    (connectionState == awaitingModelId && (now - rfModeLastChangedMS) > ExpressLRS_currAirRate_RFperfParams->DisconnectTimeoutMs))
  {
    setConnectionState(disconnected);
    RxDisconnected_Ms = now;
    connectionHasModelMatch = true;
  }
}

void clearOTAQueue()
{
    otaConnector.resetOutputQueue();
}

void SetSyncSpam()
{
  // Send sync spam if a UI device has requested to and the config has changed
  if (config.IsModified())
  {
    syncSpamCounter = syncSpamAmount;
    syncSpamCounterAfterRateChange = syncSpamAmountAfterRateChange;
  }
}

static void SendRxWiFiOverMSP()
{
#if defined(STARBOUND_RANGER)
  if (starboundRangerPilot) starboundRangerRxWifiPending = true;
  return;
#endif
  MSPDataPackage[0] = MSP_ELRS_SET_RX_WIFI_MODE;
  DataUlSender.SetDataToTransmit(MSPDataPackage, 1);
}

static void CheckReadyToSend()
{
  if (RxWiFiReadyToSend)
  {
    RxWiFiReadyToSend = false;
    if (
#if defined(STARBOUND_RANGER)
        starboundRangerPilot && connectionState == connected && !starboundRangerVehicleIsArmed()
#else
        !isArmed
#endif
        )
    {
      SendRxWiFiOverMSP();
    }
  }
}

void OnPowerGetCalibration(mspPacket_t *packet)
{
  uint8_t index = packet->readByte();
  UNUSED(index);
  int8_t values[PWR_COUNT] = {0};
  POWERMGNT::GetPowerCaliValues(values, PWR_COUNT);
  DBGLN("power get calibration value %d",  values[index]);
}

void OnPowerSetCalibration(mspPacket_t *packet)
{
  RemotePowerRadioGuard ownership;
  if (!ownership) return;
  uint8_t index = packet->readByte();
  int8_t value = packet->readByte();

  if((index < 0) || (index >= PWR_COUNT))
  {
    DBGLN("calibration error index %d out of range", index);
    return;
  }
  hwTimer::stop();
  delay(20);

  int8_t values[PWR_COUNT] = {0};
  POWERMGNT::GetPowerCaliValues(values, PWR_COUNT);
  values[index] = value;
  POWERMGNT::SetPowerCaliValues(values, PWR_COUNT);
  DBGLN("power calibration done %d, %d", index, value);
  hwTimer::resume();
}

void SendUIDOverMSP()
{
  MSPDataPackage[0] = MSP_ELRS_BIND;
  memcpy(&MSPDataPackage[1], &UID[2], 4);
  BindingSendCount = 0;
  DataUlSender.ResetState();
  DataUlSender.SetDataToTransmit(MSPDataPackage, 5);
}

static void EnterBindingMode()
{
  RemotePowerRadioGuard ownership;
  if (!ownership) return;
#if defined(STARBOUND_RANGER)
  return;
#endif

  if (InBindingMode)
      return;

  // Disable the TX timer and wait for any TX to complete
  hwTimer::stop();
  while (busyTransmitting);

  // Queue up sending the Master UID as MSP packets
  SendUIDOverMSP();

  // Binding uses 50Hz, and InvertIQ
  OtaCrcInitializer = OTA_VERSION_ID;
  OtaNonce = 0; // Lock the OtaNonce to prevent syncspam packets
  InBindingMode = true; // Set binding mode before SetRFLinkRate() for correct IQ

  // Start attempting to bind
  // Lock the RF rate and freq while binding
  SetRFLinkRate(enumRatetoIndexSafe(RATE_BINDING));

  // Start transmitting again
  hwTimer::resume();

  DBGLN("Entered binding mode at freq = %d", Radio.currFreq);
}

static void ExitBindingMode()
{
  if (!InBindingMode)
    return;

  DataUlSender.ResetState();

  // Reset CRCInit to UID-defined value
  OtaUpdateCrcInitFromUid();
  InBindingMode = false; // Clear binding mode before SetRFLinkRate() for correct IQ

  UARTconnected();

  SetRFLinkRate(config.GetRate()); //return to original rate

  DBGLN("Exiting binding mode");
}

void EnterBindingModeSafely()
{
  // TX can always enter binding mode safely as the function handles stopping the transmitter
  EnterBindingMode();
}

void ProcessMSPPacket(uint32_t now, mspPacket_t *packet)
{
#if defined(PLATFORM_ESP32)
  // Inspect packet for ELRS specific opcodes
  if (packet->function == MSP_ELRS_FUNC)
  {
    uint8_t opcode = packet->readByte();

    CHECK_PACKET_PARSING();

    switch (opcode)
    {
    case MSP_ELRS_POWER_CALI_GET:
      OnPowerGetCalibration(packet);
      break;
    case MSP_ELRS_POWER_CALI_SET:
      OnPowerSetCalibration(packet);
      break;
    default:
      break;
    }
  }
  else if (packet->function == MSP_SET_VTX_CONFIG)
  {
    if (packet->payload[0] < 48) // Standard 48 channel VTx table size e.g. A, B, E, F, R, L
    {
      config.SetVtxBand(packet->payload[0] / 8 + 1);
      config.SetVtxChannel(packet->payload[0] % 8);
    } else
    {
      return; // Packets containing frequency in MHz are not yet supported.
    }

    VtxTriggerSend();
  }
  else if (packet->function == MSP_ELRS_BACKPACK_SET_PTR)
  {
    processPanTiltRollPacket(now, packet);
  }
  if (packet->function == MSP_ELRS_GET_BACKPACK_VERSION)
  {
    memset(backpackVersion, 0, sizeof(backpackVersion));
    memcpy(backpackVersion, packet->payload, min((size_t)packet->payloadSize, sizeof(backpackVersion)-1));
  }
#endif
}

void ParseMSPData(uint8_t *buf, uint8_t size)
{
  for (uint8_t i = 0; i < size; ++i)
  {
    if (msp.processReceivedByte(buf[i]))
    {
      ProcessMSPPacket(millis(), msp.getReceivedPacket());
      msp.markPacketReceived();
    }
  }
}

static void HandleUARTout()
{
  if (firmwareOptions.is_airport)
  {
    auto size = apOutputBuffer.size();
    if (size)
    {
      uint8_t buf[size];
      apOutputBuffer.lock();
      apOutputBuffer.popBytes(buf, size);
      apOutputBuffer.unlock();
      TxUSB->write(buf, size);
    }
  }
}

#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
static RemotePower::WakeCommandParser remoteWakeParser[2];
static void reportRemoteWake(const char *state, uint32_t sent = 0, uint32_t failed = 0)
{
#if defined(STARBOUND_RANGER)
  TxUSB->printf("SBWAKE state=%s command=246 param1=127 target=%u sent=%lu failed=%lu\r\n",
                state, (unsigned)remoteWakeSystem, (unsigned long)sent, (unsigned long)failed);
#endif
}
static void queueRemoteWake(uint8_t system)
{
  if (remoteWakePending && remoteWakeSystem == system) return;
  remoteWakeSystem = system;
  remoteWakePending = true;
  reportRemoteWake("received");
}
static void observeRemoteWake(const uint8_t *bytes, size_t size, bool backpack)
{
  // Independent state for USB and backpack, and independent of telemetry's
  // MAVLINK_COMM_0 parser. Commands may span any number of serial reads.
  const unsigned port = backpack ? 1 : 0;
  for (size_t i = 0; i < size; ++i) {
    uint8_t system;
    if (remoteWakeParser[port].feed(bytes[i], system)) {
      queueRemoteWake(system);
    }
  }
}

static void discardWakeSerialInput()
{
  // Wake owns the radio, so incoming normal-link traffic cannot be delivered.
  // Drain bounded chunks instead of replaying queued OFF/RC frames after boot.
  // The host must resend commands issued during this dedicated wake interval.
  Stream *ports[] = {TxUSB, BackpackOrLogStrm};
  for (unsigned port = 0; port < 2; ++port) {
    if (port == 1 && ports[1] == ports[0]) continue;
    for (unsigned budget = 256; budget && ports[port]->available() > 0; --budget)
      ports[port]->read();
  }
}

static void sendRemoteWakeBurst()
{
  if (!remoteWakePending) return;
  const bool vehicleArmed =
#if defined(STARBOUND_RANGER)
      starboundRangerVehicleIsArmed();
#else
      isArmed;
#endif
  if (vehicleArmed || InBindingMode ||
      (connectionState >= MODE_STATES && connectionState != noCrossfire) || GPIO_PIN_SCK == UNDEF_PIN) {
    reportRemoteWake(vehicleArmed ? "blocked_armed" : InBindingMode ? "blocked_binding" :
                     GPIO_PIN_SCK == UNDEF_PIN ? "blocked_hardware" : "blocked_mode");
    remoteWakePending = false;
    return;
  }
  RemotePowerRadioGuard ownership;
  if (!ownership) return; // Retry next loop after a short PA-calibration operation.
  remoteWakePending = false;
  // Another core may have entered Wi-Fi/BLE while we were acquiring ownership.
  if (connectionState >= MODE_STATES && connectionState != noCrossfire) {
    reportRemoteWake("blocked_mode");
    return;
  }
  if (connectionState == noCrossfire) {
    // This parser has already validated a complete ON command. Do not depend
    // on the unrelated telemetry/autodetect parser to start a standalone TX.
    config.SetLinkMode(TX_MAVLINK_MODE);
    UARTconnected();
  }
  remoteWakeActive = true;
  devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
  const bool resumeTimer = hwTimer::running;
  hwTimer::stop();
  // Finish any in-flight ELRS packet before taking ownership of SPI and IRQs.
  delay(20);
  Radio.WakeAttach();
  // The receiver rebooted during deep sleep. No partial transfer or pending
  // shutdown command from the old link may survive into the restored link.
  DataUlSender.ResetState();
  DataDlReceiver.ResetState();
  otaConnector.resetOutputQueue();
  uartInputBuffer.lock();
  uartInputBuffer.flush();
  uartInputBuffer.unlock();
#if defined(STARBOUND_RANGER)
  // Broadcast has its own queue and partial packet outside StubbornSender.
  // Never replay an old OFF or a partial frame after the drone wakes.
  portENTER_CRITICAL(&starboundRangerQueueMux);
  starboundRangerQueueRead = 0;
  starboundRangerQueueWrite = 0;
  starboundRangerQueueCount = 0;
  starboundRangerActiveFrameSize = 0;
  starboundRangerActiveFrameOffset = 0;
  starboundBroadcastHeaderSent = false;
  starboundRangerRtcmNextFragment = -1;
  starboundRangerRtcmBufLen = 0;
  starboundRangerRxWifiPending = false;
  portEXIT_CRITICAL(&starboundRangerQueueMux);
  starboundRangerMavlinkFrameLen = 0;
  starboundRangerDlRemaining = 0;
  starboundRangerDlHeaderLen = 0;
  starboundRangerDlHeaderNeeded = 0;
  starboundHeartbeatRx = {};
  starboundHeartbeatStatus = {};
#endif
  discardWakeSerialInput();
  const bool configured = Radio.WakeConfigure();
  reportRemoteWake(configured ? "started" : "radio_setup_failed");
  RemotePower::Identity identity = {};
  memcpy(identity.uid, UID, sizeof(identity.uid));
  identity.model = remoteWakeSystem == 0 ? 255 : crsfTransmitter.modelId;
  identity.system = remoteWakeSystem;
  uint8_t packet[RemotePower::PacketSize];
  RemotePower::encode(packet, identity, RemotePower::Wake);
  const uint32_t started = millis();
  uint32_t lastProgress = started;
  uint32_t sent = 0;
  uint32_t failed = 0;
  bool acknowledged = false;
  while (configured && connectionState < MODE_STATES && millis() - started < RemotePower::BurstMs) {
#if defined(PLATFORM_ESP32)
    extern bool loopTaskWDTEnabled;
    if (loopTaskWDTEnabled) esp_task_wdt_reset();
#endif
    Radio.WakeListen();
    LbtCcaTimerStart();
    delay(2);
    if (LbtChannelIsClear(SX12XX_Radio_1) != SX12XX_Radio_NONE) {
#if defined(STARBOUND_RANGER)
      ++starboundRangerRfPackets;
#endif
      if (Radio.WakeTransmit(packet, sizeof(packet))) {
        ++sent;
#if defined(STARBOUND_RANGER)
        ++starboundRangerTxDone;
#endif
      } else {
        ++failed;
      }
    }
    Radio.WakeListen();
    const uint32_t listenStarted = millis();
    while (millis() - listenStarted < 50) {
      discardWakeSerialInput();
      uint8_t reply[RemotePower::PacketSize];
      if (Radio.WakeRead(reply, sizeof(reply)) &&
          RemotePower::valid(reply, sizeof(reply), identity, RemotePower::Ack))
        acknowledged = true;
      delay(1);
    }
    // Broadcast always runs the full burst: one awake drone says nothing
    // about the other drones' independent ten-second sleep phases.
    if (remoteWakeSystem != 0 && acknowledged) break;
    if (millis() - lastProgress >= 1000U) {
      lastProgress = millis();
      reportRemoteWake("sending", sent, failed);
#if defined(STARBOUND_RANGER)
      starboundRangerSendDiagnostics();
#endif
    }
  }
  discardWakeSerialInput();
  remoteWakeParser[0].reset();
  remoteWakeParser[1].reset();
  Radio.WakeRestore();
  busyTransmitting = false;
  TelemetryRcvPhase = ttrpTransmitting;
  const bool restoreLink = connectionState < MODE_STATES;
  if (restoreLink) {
    SetRFLinkRate(config.GetRate(), true);
    syncSpamCounter = syncSpamAmount;
    LbtCcaTimerStart();
  }
  remoteWakeActive = false;
  devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
  if (restoreLink && resumeTimer) hwTimer::resume();
  reportRemoteWake(!configured ? "radio_setup_failed" : !restoreLink ? "cancelled" :
                   sent == 0 ? "no_packets_sent" : acknowledged ? "acknowledged" : "burst_complete", sent, failed);
}
#endif

static void HandleUARTin()
{
  if (firmwareOptions.is_airport)
  {
    auto size = std::min(apInputBuffer.free(), (uint16_t)TxUSB->available());
    if (size > 0)
    {
      uint8_t buf[size];
      TxUSB->readBytes(buf, size);
      apInputBuffer.lock();
      apInputBuffer.pushBytes(buf, size);
      apInputBuffer.unlock();
    }
    return;
  }

  // USB serial input
  // If a mavlink packet is received on the USB input, automatically switch the link mode to and process as mavlink
  // Otherwise, USB serial data is processed as CRSF
#if defined(STARBOUND_RANGER)
  constexpr uint16_t STARBOUND_USB_READ_SIZE = 128;
  const uint16_t size = std::min(STARBOUND_USB_READ_SIZE, (uint16_t)TxUSB->available());
  if (size > 0)
  {
    uint8_t buf[STARBOUND_USB_READ_SIZE];
    const uint16_t bytesRead = TxUSB->readBytes(buf, size);
#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
    observeRemoteWake(buf, bytesRead, false);
#endif
    starboundRangerObserveMavlink(buf, bytesRead);
  }
#else
  auto size = std::min(uartInputBuffer.free(), (uint16_t)TxUSB->available());
  if (size > 0)
  {
    uint8_t buf[size];
    TxUSB->readBytes(buf, size);

    // If the data is MAVLink, then auto change LinkMode and start the radio link
    // since the user might be operating the module as a standalone unit without a handset.
    if (connectionState == noCrossfire)
    {
      if (isThisAMavPacket(buf, size))
      {
        config.SetLinkMode(TX_MAVLINK_MODE);
        UARTconnected();
      }
    }
    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
      uartInputBuffer.lock();
      uartInputBuffer.pushBytes(buf, size);
      uartInputBuffer.unlock();
    }
    else
    {
      crsfParser.processBytes(&usbConnector, buf, size);
    }
  }
#endif

  // Backpack serial input
  // Backpack will not switch modes, but will process data as mavlink if the link mode is already set to mavlink
  // Backpack serial data is ALSO always processed as backpack MSP
#if !defined(STARBOUND_RANGER)
  if (BackpackOrLogStrm != TxUSB && BackpackOrLogStrm->available())
  {
    auto size = std::min(uartInputBuffer.free(), (uint16_t)BackpackOrLogStrm->available());
    if (size > 0)
    {
      uint8_t buf[size];
      BackpackOrLogStrm->readBytes(buf, size);

      // If the TX is in Mavlink mode, push the bytes into the fifo buffer
      if (config.GetLinkMode() == TX_MAVLINK_MODE)
      {
        uartInputBuffer.lock();
        uartInputBuffer.pushBytes(buf, size);
        uartInputBuffer.unlock();

        // The TX is in MAVLink mode and receiving data from the Backpack,
        // start the radio since the user might be operating the module as a standalone unit without a handset.
        if (connectionState == noCrossfire)
        {
          if (isThisAMavPacket(buf, size))
          {
            UARTconnected();
          }
        }
      }

      // Try to parse any MSP packets from the Backpack
      ParseMSPData(buf, size);
    }
  }
#endif

  if (config.GetLinkMode() == TX_MAVLINK_MODE)
  {
    // Use DataUlSender for MAVLINK uplink data
#if !defined(STARBOUND_RANGER)
    uint8_t *nextPayload = 0;
    uint8_t nextPlayloadSize = 0;
    uint16_t count = uartInputBuffer.size();
    if (count > 0 && !DataUlSender.IsActive())
    {
      count = std::min(count, (uint16_t)CRSF_PAYLOAD_SIZE_MAX);
      mavlinkSSBuffer[0] = MSP_ELRS_MAVLINK_TLM; // Used on RX to differentiate between std msp opcodes and mavlink
      mavlinkSSBuffer[1] = count;
      // Following n bytes are just raw mavlink
      uartInputBuffer.lock();
      uartInputBuffer.popBytes(mavlinkSSBuffer + CRSF_FRAME_NOT_COUNTED_BYTES, count);
      uartInputBuffer.unlock();
      nextPayload = mavlinkSSBuffer;
      nextPlayloadSize = count + CRSF_FRAME_NOT_COUNTED_BYTES;
      DataUlSender.SetDataToTransmit(nextPayload, nextPlayloadSize);
    }
#endif
  }
}

static void setupSerial()
{  /*
   * Setup the logging/backpack serial port, and the USB serial port.
   * This is always done because we need a place to send data even if there is no backpack!
   */

// Setup BackpackOrLogStrm
#if defined(PLATFORM_ESP32)
  Stream *serialPort;

  if(firmwareOptions.is_airport)
  {
    serialPort = new HardwareSerial(1);
    ((HardwareSerial *)serialPort)->begin(firmwareOptions.uart_baud, SERIAL_8N1, U0RXD_GPIO_NUM, U0TXD_GPIO_NUM);
  }
  else if (GPIO_PIN_DEBUG_RX != UNDEF_PIN && GPIO_PIN_DEBUG_TX != UNDEF_PIN)
  {
    serialPort = new HardwareSerial(2);
    ((HardwareSerial *)serialPort)->begin(BACKPACK_LOGGING_BAUD, SERIAL_8N1, GPIO_PIN_DEBUG_RX, GPIO_PIN_DEBUG_TX);
  }
  else
  {
    serialPort = new NullStream();
  }
#elif defined(PLATFORM_ESP8266)
  Stream *serialPort;
  if (GPIO_PIN_DEBUG_TX != UNDEF_PIN)
  {
    serialPort = new HardwareSerial(1);
    ((HardwareSerial*)serialPort)->begin(BACKPACK_LOGGING_BAUD, SERIAL_8N1, SERIAL_TX_ONLY, GPIO_PIN_DEBUG_TX);
  }
  else
  {
    serialPort = new NullStream();
  }
#endif
  BackpackOrLogStrm = serialPort;

// Setup TxUSB
#if defined(PLATFORM_ESP32_S3)
  // Because we have ARDUINO_USB_MODE enabled, we use USBSerial as the USB device.
  USBSerial.begin(firmwareOptions.uart_baud);
  TxUSB = &USBSerial;
#elif defined(PLATFORM_ESP32) && !defined(PLATFORM_ESP32_C3)
  if (GPIO_PIN_DEBUG_RX == U0RXD_GPIO_NUM && GPIO_PIN_DEBUG_TX == U0TXD_GPIO_NUM)
  {
    // The backpack or Airpoirt is already assigned on UART0 (pins 3, 1)
    // This is also USB on modules that use DIPs
    // Set TxUSB to BackpackOrLogStrm so that data goes to the same place
    TxUSB = BackpackOrLogStrm;
  }
  else if (GPIO_PIN_RCSIGNAL_RX == U0RXD_GPIO_NUM && GPIO_PIN_RCSIGNAL_TX == U0TXD_GPIO_NUM)
  {
    // This is an internal module, or an external module configured with a relay.  Do not setup TxUSB.
    TxUSB = new NullStream();
  }
  else
  {
    // The backpack is on a separate UART to UART0
    // Set TxUSB to UART0 default pins so that we can access TxUSB and BackpackOrLogStrm independantly
    TxUSB = new HardwareSerial(1);
    ((HardwareSerial *)TxUSB)->begin(firmwareOptions.uart_baud, SERIAL_8N1, U0RXD_GPIO_NUM, U0TXD_GPIO_NUM);
  }
#else
  TxUSB = new NullStream();
#endif
}

/**
 * Target-specific initialization code called early in setup()
 * Setup GPIOs or other hardware, config not yet loaded
 ***/
static void setupTarget()
{
#if defined(PLATFORM_ESP32)
  // arduino-espressif32 HardwareSerial's constructor for UART0 saves and attaches to GPIO 1 and 3, which
  // will reset any other use of them when begin() is actually called for UART0 by CRSFHandset/SerialIO.
  // Calling end() here, will call _uartDetachPins() on the underlying UART implementation so they won't
  // be saved later (fixed upstream, coming someday)
  Serial.end();
#endif

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    pinMode(GPIO_PIN_ANT_CTRL, OUTPUT);
    digitalWrite(GPIO_PIN_ANT_CTRL, diversityAntennaState);
  }

  setupSerial();
  setupTargetCommon();
}

bool setupHardwareFromOptions()
{
  if (!options_init())
  {
    // Register the WiFi with the framework
    static device_affinity_t wifi_device[] = {
        {&WIFI_device, 1}
    };
    devicesRegister(wifi_device, ARRAY_SIZE(wifi_device));
    devicesInit();

    setConnectionState(hardwareUndefined);
    return false;
  }
#if defined(STARBOUND_RANGER)
  firmwareOptions.uart_baud = 460800;
#endif
  return true;
}

static void setupBindingFromConfig()
{
  if (firmwareOptions.hasUID)
  {
    memcpy(UID, firmwareOptions.uid, UID_LEN);
  }
  else
  {
#if defined(PLATFORM_ESP32)
    esp_read_mac(UID, ESP_MAC_WIFI_STA);
#else
    wifi_get_macaddr(STATION_IF, UID);
#endif
  }

  DBGLN("UID=(%u, %u, %u, %u, %u, %u)",
    UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);

  OtaUpdateCrcInitFromUid();
}


static void cyclePower()
{
  RemotePowerRadioGuard ownership;
  if (!ownership) return;
  // Only change power if we are running normally
  if (connectionState < MODE_STATES)
  {
    PowerLevels_e curr = POWERMGNT::currPower();
    if (curr == POWERMGNT::getMaxPower())
    {
      POWERMGNT::setPower(POWERMGNT::getMinPower());
    }
    else
    {
      POWERMGNT::incPower();
    }
  }
}

static void checkSendLinkStatsToHandset(uint32_t now)
{
  if ((now - LinkStatsLastReported_Ms) > firmwareOptions.tlm_report_interval)
  {
    // If we have gone to disconnected state, keep sending the ghost linkstats for some time
    if (RxDisconnected_Ms)
    {
      constexpr uint32_t LOST_NOTIFICATION_MAX_DELAY_MS = 3000U;
      // Delay a variable amount based on the LQ. Lower LQ, lower time before we tell the handset what's up
      uint32_t TelemetryLostCalloutDelay_Ms = map(constrain(linkStats.uplink_Link_quality, 50, 100), 50, 100, 0, LOST_NOTIFICATION_MAX_DELAY_MS);
      if (now - RxDisconnected_Ms > TelemetryLostCalloutDelay_Ms)
      {
        RxDisconnected_Ms = 0;
        linkStats.uplink_Link_quality = 0;
      }
    }

    CRSF_MK_FRAME_T(crsfLinkStatistics_t) linkStatisticsFrame;
    crsfRouter.makeLinkStatisticsPacket(&linkStatisticsFrame.h);
    // the linkStats originates from the OTA connector so we don't send it back there.
    crsfRouter.deliverMessage(&otaConnector, &linkStatisticsFrame.h);
    sendCRSFTelemetryToBackpack((uint8_t *)&linkStatisticsFrame);
    LinkStatsLastReported_Ms = now;
  }
}

void setup()
{
  if (setupHardwareFromOptions())
  {
    setupTarget();
    // Register the devices with the framework
    devicesRegister(ui_devices, ARRAY_SIZE(ui_devices));
    // Initialise the devices
    devicesInit();
    DBGLN("Initialised devices");

    setupBindingFromConfig();
    FHSSrandomiseFHSSsequence(OtaGetUidSeed());

    Radio.RXdoneCallback = &RXdoneISR;
    Radio.TXdoneCallback = &TXdoneISR;

    crsfTransmitter.begin();
    crsfRouter.addConnector(&otaConnector);
    crsfRouter.addEndpoint(&crsfTransmitter);
    crsfRouter.addConnector(&usbConnector);
    // When a CRSF handset is detected, it will add itself to the router

    handset->registerCallbacks(UARTconnected, firmwareOptions.is_airport ? nullptr : UARTdisconnected);

    eeprom.Begin(); // Init the eeprom
    config.SetStorageProvider(&eeprom); // Pass pointer to the Config class for access to storage
    config.Load(); // Load the stored values from eeprom
#if defined(STARBOUND_RANGER)
    // Broadcast receivers listen continuously on this fixed profile. Ignore a
    // previously saved packet rate so both ends always agree after power-up.
    config.SetRate(enumRatetoIndexSafe(starboundRangerPilot ? RATE_LORA_2G4_333HZ_8CH : RATE_LORA_2G4_250HZ));
    config.SetLinkMode(TX_MAVLINK_MODE);
    config.SetTlm(starboundRangerPilot ? TLM_RATIO_1_2 : TLM_RATIO_NO_TLM);
    config.SetSwitchMode(smWideOr8ch);
    config.SetModelMatch(false);
    if (config.GetPower() < POWERMGNT::getMinPower() ||
        config.GetPower() > POWERMGNT::getMaxPower())
    {
      config.SetPower(POWERMGNT::getDefaultPower());
    }
    config.SetDynamicPower(0);
    config.SetAntennaMode(TX_RADIO_MODE_ANT_1);
#endif

    Radio.currFreq = FHSSgetInitialFreq(); //set frequency first or an error will occur!!!
    #if defined(RADIO_SX127X)
    //Radio.currSyncWord = UID[3];
    #endif
    bool init_success;
    #if defined(USE_BLE_JOYSTICK)
    init_success = true; // No radio is attached with a joystick only module.  So we are going to fake success so that crsf, hwTimer etc are initiated below.
    #else
    if (GPIO_PIN_SCK != UNDEF_PIN)
    {
      init_success = Radio.Begin(FHSSgetMinimumFreq(), FHSSgetMaximumFreq());
    }
    else
    {
      // Assume BLE Joystick mode if no radio SCK pin
      init_success = true;
    }
    #endif

    if (!init_success)
    {
      setConnectionState(radioFailed);
    }
    else
    {
      DataDlReceiver.SetDataToReceive(CRSFinBuffer, sizeof(CRSFinBuffer));

      POWERMGNT::init();
      DynamicPower_Init();

      // Set the pkt rate, TLM ratio, and power from the stored eeprom values
      ChangeRadioParams();

      LbtCcaTimerStart();
      hwTimer::init(nullptr, timerCallback);
#if defined(STARBOUND_RANGER)
      UARTconnected();
#else
      setConnectionState(noCrossfire);
#endif
    }
  }
  else
  {
    // In the failure case we set the logging to the null logger so nothing crashes
    // if it decides to log something
    BackpackOrLogStrm = new NullStream();
    TxUSB = BackpackOrLogStrm;
  }

  registerButtonFunction(ACTION_BIND, EnterBindingMode);
  registerButtonFunction(ACTION_INCREASE_POWER, cyclePower);

  devicesStart();

  if (firmwareOptions.is_airport)
  {
    config.SetTlm(TLM_RATIO_1_2); // Force TLM ratio of 1:2 for balanced bi-dir link
    config.SetMotionMode(0); // Ensure motion detection is off
    UARTconnected();
  }
}

#if defined(STARBOUND_RANGER)
static void starboundRangerCheckPilot()
{
  const uint32_t lastRc = handset->GetRCdataLastRecv();
  if (starboundRangerPilot || !lastRc || uint32_t(micros() - lastRc) > 100000U ||
      connectionState >= MODE_STATES) return;
  RemotePowerRadioGuard ownership;
  if (!ownership) return;
  hwTimer::stop();
  delay(20); // finish the last broadcast TX before changing radio configuration
  starboundRangerPilot = true;
  portENTER_CRITICAL(&starboundRangerQueueMux);
  starboundRangerQueueRead = starboundRangerQueueWrite = starboundRangerQueueCount = 0;
  starboundRangerActiveFrameSize = starboundRangerActiveFrameOffset = 0;
  starboundBroadcastHeaderSent = false;
  starboundRangerRtcmNextFragment = -1;
  starboundRangerRtcmBufLen = 0;
  portEXIT_CRITICAL(&starboundRangerQueueMux);
  DataUlSender.ResetState();
  DataDlReceiver.ResetState();
  config.SetRate(enumRatetoIndexSafe(RATE_LORA_2G4_333HZ_8CH));
  config.SetTlm(TLM_RATIO_1_2);
  SetRFLinkRate(config.GetRate(), true);
  syncSpamCounter = syncSpamAmount;
  TelemetryRcvPhase = ttrpTransmitting;
  hwTimer::resume();
}
#endif

void loop()
{
  uint32_t now = millis();

  HandleUARTout(); // Only used for non-CRSF output

  #if defined(USE_BLE_JOYSTICK)
  if (connectionState != bleJoystick && connectionState != noCrossfire) // Wait until the correct crsf baud has been found
  {
      connectionState = bleJoystick;
  }
  #endif

  if (connectionState < MODE_STATES)
  {
#if defined(STARBOUND_RANGER)
    if (starboundRangerPilot)
#endif
    UpdateConnectDisconnectStatus();
  }

  // Update UI devices
  devicesUpdate(now);

  // Not a device because it must be run on the loop core
  checkBackpackUpdate();
  checkRebootTime(now);

  executeDeferredFunction(micros());

#if defined(STARBOUND_RANGER)
  starboundRangerCheckPilot();
#endif
  HandleUARTin();
#if defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
  sendRemoteWakeBurst();
#endif

#if defined(STARBOUND_RANGER) && defined(DEBUG_STARBOUND_RANGER)
  starboundRangerSendDiagnostics();
#endif

  if (connectionState > MODE_STATES)
  {
    return;
  }

#if defined(STARBOUND_RANGER)
  starboundRangerReportUplinkAck();
  starboundRangerReportRtcm();
  if (starboundRangerPilot) checkSendLinkStatsToHandset(now);
#endif
  CheckReadyToSend();
  CheckConfigChangePending();
#if !defined(STARBOUND_RANGER)
  DynamicPower_Update(now);
  VtxPitmodeSwitchUpdate();
  checkSendLinkStatsToHandset(now);
#endif

  if (DataDlReceiver.HasFinishedData())
  {
      if (CRSFinBuffer[0] == CRSF_ADDRESS_USB)
      {
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
        {
          const uint8_t count = CRSFinBuffer[CRSF_TELEMETRY_LENGTH_INDEX];
          // Convert to CRSF telemetry where we can and send to handset
          convert_mavlink_to_crsf_telem(CRSF_ADDRESS_RADIO_TRANSMITTER, CRSFinBuffer, count);
          // forward raw mavlink data to USB
#if defined(STARBOUND_RANGER)
          starboundRangerWriteDownlink(CRSFinBuffer + CRSF_FRAME_NOT_COUNTED_BYTES, count);
#else
          TxUSB->write(CRSFinBuffer + CRSF_FRAME_NOT_COUNTED_BYTES, count);
#endif
          // And to the backpack if we have one
          if (TxUSB != BackpackOrLogStrm)
          {
            sendMAVLinkTelemetryToBackpack(CRSFinBuffer);
          }
        }
      }
      else
      {
        // Send all other tlm to CRSF router
        crsfRouter.processMessage(&otaConnector, (crsf_header_t *)CRSFinBuffer);
        sendCRSFTelemetryToBackpack(CRSFinBuffer);
      }
      DataDlReceiver.Unlock();
  }

  // only send Uplink data when binding is not active
  if (InBindingMode)
  {
#if defined(RADIO_LR1121)
    // Send half of the bind packets on the 2.4GHz domain
    if (BindingSendCount == BindingSpamAmount / 2) {
      SetRFLinkRate(enumRatetoIndexSafe(RATE_DUALBAND_BINDING));
      // Increment BindingSendCount so that SetRFLinkRate is only called once.
      BindingSendCount++;
    }
#endif
    // exit bind mode if package after some repeats
    if (BindingSendCount > BindingSpamAmount) {
      ExitBindingMode();
    }
  }
#if !defined(STARBOUND_RANGER)
  else if (!DataUlSender.IsActive())
  {
    otaConnector.pumpSender();
  }
#endif
}
