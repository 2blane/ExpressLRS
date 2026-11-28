#pragma once
#include "targets.h"
#include <stdint.h>

// Keep direct `pio run -DSTARBOUND_RANGER` builds wake-capable as well as build.sh.
#if defined(STARBOUND_RANGER) && defined(PLATFORM_ESP32) && defined(RADIO_SX128X)
#ifndef STARBOUND_WAKE_TX
#define STARBOUND_WAKE_TX
#endif
#endif

#if defined(STARBOUND_RECEIVER) && defined(PLATFORM_ESP32_C3) && defined(RADIO_SX128X)
// First setup operation, before any normal boot code can touch the radio.
void remotePowerEarlyInit();
// Called immediately after options_init(), before radio reset/configuration.
void remotePowerResume(bool hardwareReady);
bool remotePowerRequestOff(uint8_t system);
void remotePowerUpdate();
#endif

#if defined(TARGET_TX) && defined(STARBOUND_WAKE_TX) && defined(RADIO_SX128X)
bool remotePowerTryRadioLock();
void remotePowerUnlockRadio();
bool remotePowerWakeInProgress();
#else
inline bool remotePowerTryRadioLock() { return true; }
inline void remotePowerUnlockRadio() {}
inline bool remotePowerWakeInProgress() { return false; }
#endif

// Serializes wake SPI ownership with other-core mode changes and PA calibration.
// Ordinary builds compile this down to a no-op.
class RemotePowerRadioGuard {
    bool locked;
public:
    RemotePowerRadioGuard() : locked(remotePowerTryRadioLock()) {}
    ~RemotePowerRadioGuard() { if (locked) remotePowerUnlockRadio(); }
    explicit operator bool() const { return locked; }
    RemotePowerRadioGuard(const RemotePowerRadioGuard &) = delete;
    RemotePowerRadioGuard &operator=(const RemotePowerRadioGuard &) = delete;
};
