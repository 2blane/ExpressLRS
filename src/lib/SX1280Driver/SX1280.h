#pragma once

#include "targets.h"
#include "SX1280_Regs.h"
#include "SX1280_hal.h"
#include "SX12xxDriverCommon.h"

#ifdef PLATFORM_ESP8266
#include <cstdint>
#endif

#define RADIO_SNR_SCALE 4 // Units for LastPacketSNRRaw

class SX1280Driver: public SX12xxDriverCommon
{
public:
    static SX1280Driver *instance;

    ////////////////Configuration Functions/////////////
    SX1280Driver();
    bool Begin(uint32_t minimumFrequency, uint32_t maximumFrequency);
    void End();
    void SetTxIdleMode() { SetMode(SX1280_MODE_FS, SX12XX_Radio_All); }; // set Idle mode used when switching from RX to TX
    void Config(uint8_t bw, uint8_t sf, uint8_t cr, uint32_t freq,
                uint8_t PreambleLength, bool InvertIQ, uint8_t PayloadLength,
                uint32_t flrcSyncWord, uint16_t flrcCrcSeed, RadioBandMod::Combined modulation);
    void SetFrequencyReg(uint32_t freq, SX12XX_Radio_Number_t radioNumber, bool doRx = false);
    void SetOutputPower(int8_t power);
    void startCWTest(uint32_t freq, SX12XX_Radio_Number_t radioNumber);


    bool GetFrequencyErrorbool(SX12XX_Radio_Number_t radioNumber);
    bool FrequencyErrorAvailable() const { return modeSupportsFei && (LastPacketSNRRaw > 0); }

    void TXnb(uint8_t * data, bool sendGeminiBuffer, uint8_t * dataGemini, SX12XX_Radio_Number_t radioNumber);
    void RXnb();

    // Dedicated fixed-frequency wake transport; normal ISR/timer must be stopped.
    void WakeAttach(); // SPI only: preserve the packet and IRQ across MCU sleep
    bool WakeConfigure();
    bool WakeListenDutyCycle();
    bool WakeRead(uint8_t *packet, uint8_t length);
    bool WakeTransmit(const uint8_t *packet, uint8_t length);
    void WakeListen();
    void WakeDetach();
    void WakeRestore();

    uint16_t GetIrqStatus(SX12XX_Radio_Number_t radioNumber);
    void ClearIrqStatus(uint16_t irqMask, SX12XX_Radio_Number_t radioNumber);

    bool GetRxBufferAddr(SX12XX_Radio_Number_t radioNumber, uint8_t *rxBufferAddr);
    int8_t GetRssiInst(SX12XX_Radio_Number_t radioNumber);
    void GetLastPacketStats();
    void CheckForSecondPacket();
#if defined(STARBOUND_RECEIVER)
    void ResetStarboundRxDiagnostics();
    uint32_t GetStarboundPreambleCount() const { return starboundPreambleCount; }
    uint32_t GetStarboundSyncValidCount() const { return starboundSyncValidCount; }
    uint32_t GetStarboundSyncErrorCount() const { return starboundSyncErrorCount; }
    uint32_t GetStarboundHeaderValidCount() const { return starboundHeaderValidCount; }
    uint32_t GetStarboundHeaderErrorCount() const { return starboundHeaderErrorCount; }
    uint32_t GetStarboundRxDoneCount() const { return starboundRxDoneCount; }
    uint16_t GetStarboundLastIrqStatus() const { return starboundLastIrqStatus; }
#endif

private:
    // constant used for no power change pending
    // must not be a valid power register value
    static constexpr uint8_t PWRPENDING_NONE = 0x7f;
    static constexpr uint8_t SX1280_TX_BUFFER_BASE = 0x00;
    static constexpr uint8_t SX1280_RX_BUFFER_BASE = 0x80;

    SX1280_RadioOperatingModes_t currOpmode;
    uint8_t packet_mode;
    bool modeSupportsFei;
    uint8_t pwrCurrent;
    uint8_t pwrPending;
    SX1280_RadioOperatingModes_t fallBackMode;
#if defined(STARBOUND_RECEIVER)
    volatile uint32_t starboundPreambleCount = 0;
    volatile uint32_t starboundSyncValidCount = 0;
    volatile uint32_t starboundSyncErrorCount = 0;
    volatile uint32_t starboundHeaderValidCount = 0;
    volatile uint32_t starboundHeaderErrorCount = 0;
    volatile uint32_t starboundRxDoneCount = 0;
    volatile uint16_t starboundLastIrqStatus = 0;
#endif

    void SetMode(SX1280_RadioOperatingModes_t OPmode, SX12XX_Radio_Number_t radioNumber);
    void SetFIFOaddr(uint8_t txBaseAddr, uint8_t rxBaseAddr);

    // LoRa functions
    void ConfigModParamsLoRa(uint8_t bw, uint8_t sf, uint8_t cr);
    void SetPacketParamsLoRa(uint8_t PreambleLength, SX1280_RadioLoRaPacketLengthsModes_t HeaderType,
                             uint8_t InvertIQ);
    // FLRC functions
    void ConfigModParamsFLRC(uint8_t bw, uint8_t cr, uint8_t bt=SX1280_FLRC_BT_0_5);
    void SetPacketParamsFLRC(uint8_t HeaderType,
                             uint8_t PreambleLength,
                             uint32_t syncWord,
                             uint16_t crcSeed,
                             uint8_t cr);

    void SetDioIrqParams(uint16_t irqMask,
                         uint16_t dio1Mask=SX1280_IRQ_RADIO_NONE,
                         uint16_t dio2Mask=SX1280_IRQ_RADIO_NONE,
                         uint16_t dio3Mask=SX1280_IRQ_RADIO_NONE);

    static void IsrCallback_1();
    static void IsrCallback_2();
    static void IsrCallback(SX12XX_Radio_Number_t radioNumber);
    bool RXnbISR(uint16_t irqStatus, SX12XX_Radio_Number_t radioNumber); // ISR for non-blocking RX routine
    void TXnbISR(); // ISR for non-blocking TX routine
    void CommitOutputPower();
};
