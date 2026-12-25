#pragma once

#include <cstdint>
#include <array>

#if defined(WMEXTENSION)

struct MultiSwitch {
    MultiSwitch();
    using switches_t = std::array<uint8_t, 8>;
    using ledColor_t = std::array<uint32_t, 64>;

    void decode(const uint8_t* data, uint8_t len, bool validCommandCrc = false, uint32_t *channels = nullptr);

    const switches_t& switches() const;
    bool state(uint8_t) const;
    bool ledState(uint8_t) const;
    uint32_t ledColor(uint8_t) const;
    bool hasSwitchData() const;
    bool hasLedData() const;
    uint8_t channelFlags() const;

    void registerCallback(void (*cb)(const MultiSwitch*));
    static constexpr uint8_t minAddress = 240;
    static constexpr uint8_t minLedAddress = 248;
#if defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH)
    static constexpr bool reservesAddress(uint8_t address) {
#if defined(WMSUMDV3_SWITCH) && defined(WMRGBLED_SWITCH)
        return address >= minAddress;
#elif defined(WMSUMDV3_SWITCH)
        return address >= minAddress && address < minLedAddress;
#else
        return address >= minLedAddress;
#endif
    }
#endif

private:
    void (*mCb)(const MultiSwitch*) = nullptr;
    bool mHasSwitchData = false;
    bool mHasLedData = false;
    switches_t mSwitches{};
    switches_t mLeds{};
    ledColor_t mLedColors{};
    uint8_t mFlags{};
};

#endif
