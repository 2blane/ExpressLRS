#include "remote_power.h"

#if defined(STARBOUND_RECEIVER) && defined(PLATFORM_ESP32_C3) && defined(RADIO_SX128X)
#include "remote_power_state.h"
#include "rxtx_common.h"
#include "device.h"
#include <Preferences.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <driver/gpio.h>

namespace {
constexpr gpio_num_t PowerPin = GPIO_NUM_0;
constexpr gpio_num_t WakePin = GPIO_NUM_1;
RTC_DATA_ATTR RemotePower::Record retained = {};
bool off = false;
bool requested = false;
uint8_t requestedSystem = 0;

bool writeRecord(const RemotePower::Record &record)
{
    Preferences prefs;
    if (!prefs.begin("remote-power", false)) return false;
    const bool ok = prefs.putBytes("state", &record, sizeof(record)) == sizeof(record);
    prefs.end();
    return ok;
}

void holdPower(bool high)
{
    // Preload output state before releasing a hold: no pulse on deep-sleep boot.
    gpio_set_level(PowerPin, high);
    gpio_config_t output = {};
    output.pin_bit_mask = 1ULL << PowerPin;
    output.mode = GPIO_MODE_OUTPUT;
    output.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&output);
    gpio_hold_dis(PowerPin);
    gpio_hold_en(PowerPin);
    gpio_deep_sleep_hold_en();
}

void releaseRadioPins()
{
    // Reset and chip-select must never float low while the radio owns sleep.
    gpio_set_level((gpio_num_t)GPIO_PIN_RST, 1);
    gpio_set_direction((gpio_num_t)GPIO_PIN_RST, GPIO_MODE_OUTPUT);
    gpio_hold_dis((gpio_num_t)GPIO_PIN_RST);
    gpio_set_level((gpio_num_t)GPIO_PIN_NSS, 1);
    gpio_set_direction((gpio_num_t)GPIO_PIN_NSS, GPIO_MODE_OUTPUT);
    gpio_hold_dis((gpio_num_t)GPIO_PIN_NSS);
}

[[noreturn]] void sleepOff(bool radioReady)
{
    holdPower(false);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    if (radioReady) {
        gpio_hold_en((gpio_num_t)GPIO_PIN_RST);
        gpio_hold_en((gpio_num_t)GPIO_PIN_NSS);
        gpio_pullup_dis((gpio_num_t)GPIO_PIN_MISO);
        // External 100k pulldown holds DIO1 inactive. Use level wake, so a
        // packet arriving just before sleep cannot be lost as a missed edge.
        gpio_set_direction(WakePin, GPIO_MODE_INPUT);
        gpio_pullup_dis(WakePin);
        gpio_pulldown_dis(WakePin);
        if (esp_deep_sleep_enable_gpio_wakeup(1ULL << WakePin, ESP_GPIO_WAKEUP_GPIO_HIGH) != ESP_OK)
            esp_sleep_enable_timer_wakeup(10000000ULL);
    } else {
        // Hardware/config failure is fail-closed; retry without powering STM32.
        esp_sleep_enable_timer_wakeup(10000000ULL);
    }
    gpio_deep_sleep_hold_en();
    esp_deep_sleep_start();
    for (;;) {}
}

bool boardMatches()
{
    // This implementation is deliberately restricted to the Spectra wiring.
    return GPIO_PIN_DIO1 == 1 && GPIO_PIN_RST == 2 && GPIO_PIN_BUSY == 3 &&
        GPIO_PIN_MOSI == 4 && GPIO_PIN_MISO == 5 && GPIO_PIN_SCK == 6 &&
        GPIO_PIN_NSS == 7 && GPIO_PIN_NSS_2 == UNDEF_PIN &&
        GPIO_PIN_RCSIGNAL_RX == 20 && GPIO_PIN_RCSIGNAL_TX == 21 &&
        GPIO_PIN_PA_ENABLE == UNDEF_PIN && GPIO_PIN_RX_ENABLE == UNDEF_PIN &&
        GPIO_PIN_TX_ENABLE == UNDEF_PIN;
}

void prepareSleep()
{
    const bool configured = Radio.WakeConfigure();
    // UART0 was stopped before attaching SPI; its pins must not back-power STM32.
    gpio_set_direction(GPIO_NUM_20, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_20, GPIO_FLOATING);
    gpio_set_direction(GPIO_NUM_21, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_21, GPIO_FLOATING);
    if (!configured || !Radio.WakeListenDutyCycle()) sleepOff(false);
    sleepOff(true);
}
}

void remotePowerEarlyInit()
{
    // A true battery insertion starts ON; software/watchdog resets while OFF
    // must remain OFF. NVS backs up RTC memory if a reset loses its contents.
    const bool coldStart = esp_reset_reason() == ESP_RST_POWERON;
    const bool sleepReset = esp_reset_reason() == ESP_RST_DEEPSLEEP;
    if (coldStart) {
        holdPower(true);
        retained = RemotePower::makeRecord(false);
        writeRecord(retained);
    } else if (!RemotePower::validRecord(retained)) {
        RemotePower::Record stored = {};
        Preferences prefs;
        if (prefs.begin("remote-power", true)) {
            if (prefs.getBytesLength("state") == sizeof(stored) &&
                prefs.getBytes("state", &stored, sizeof(stored)) == sizeof(stored) &&
                RemotePower::validRecord(stored))
                retained = stored;
            prefs.end();
        }
    }
    const auto state = RemotePower::bootState(coldStart, sleepReset, retained);
    if (state == RemotePower::BootState::UnknownOff) sleepOff(false);
    off = state == RemotePower::BootState::Off;
    holdPower(!off);
}

void remotePowerResume(bool hardwareReady)
{
    if (!off) return;
    // Early recovery runs before setupSerial initializes the logger. Never
    // open the flight-controller UART just to emit radio-driver debug output.
    static NullStream silent;
    BackpackOrLogStrm = &silent;
    if (!hardwareReady || !boardMatches()) sleepOff(false);
    // On C3 the unstarted UART0 object can still remember GPIO1/GPIO3.
    // Detach it before HAL configures DIO1/BUSY, not between SPI commands.
    Serial.end();
    releaseRadioPins();
    Radio.WakeAttach(); // Does not reset the SX1281 or clear its received FIFO.
    uint8_t packet[RemotePower::PacketSize];
    if (Radio.WakeRead(packet, sizeof(packet)) &&
        RemotePower::valid(packet, sizeof(packet), retained.identity, RemotePower::Wake)) {
        auto identity = retained.identity;
        // Echo the accepted requested model in a directed ACK, even when the
        // receiver has model matching disabled (stored model 255).
        identity.model = packet[12];
        const auto onRecord = RemotePower::makeRecord(false);
        if (!writeRecord(onRecord)) prepareSleep();
        retained = onRecord;
        off = false;
        holdPower(true);
        // Reply in the dedicated wake mode before restoring ordinary ELRS.
        const bool ackReady = Radio.WakeConfigure();
        Radio.SetOutputPower(0);
        const bool broadcast = packet[13] == 0;
        RemotePower::encode(packet, identity, RemotePower::Ack);
        for (unsigned i = 0; ackReady && !broadcast && i < 3; ++i) {
            Radio.WakeTransmit(packet, sizeof(packet));
            delay(20);
        }
        Radio.WakeDetach();
        return;
    }
    prepareSleep();
}

bool remotePowerRequestOff(uint8_t system)
{
    if (off || requested || InBindingMode || (!config.GetIsBound() && !firmwareOptions.hasUID) || !boardMatches() ||
        connectionState > MODE_STATES || system == 0) return false;
    requestedSystem = system;
    requested = true;
    return true;
}

void remotePowerUpdate()
{
    if (!requested) return;
    requested = false;
    RemotePower::Identity identity = {};
    // Wake uses the fleet UID even if shutdown occurred in individually bound
    // Pilot mode. This allows the broadcast transmitter to wake the fleet.
    memcpy(identity.uid, firmwareOptions.hasUID ? firmwareOptions.uid : UID, sizeof(identity.uid));
    identity.model = config.GetModelId();
    identity.system = requestedSystem;
    const auto record = RemotePower::makeRecord(true, identity);
    // Persist once per transition, never once per listening interval.
    if (!writeRecord(record)) return;
    retained = record;
    off = true;
    hwTimer::stop();
    devicesStop();
    WiFi.mode(WIFI_OFF);
    Serial.end();
    Radio.WakeAttach();
    prepareSleep();
}
#endif
