#if defined(WMEXTENSION)

#include "rx_wmextension.h"

#include "common.h"
#include "crsf_protocol.h"
#include "logging.h"
#if defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

MultiSwitch::MultiSwitch() {
    mLedColors.fill(32 << 8);
}
uint8_t MultiSwitch::channelFlags() const {
    return mFlags;
}
bool MultiSwitch::hasSwitchData() const {
    return mHasSwitchData;
}
bool MultiSwitch::hasLedData() const {
    return mHasLedData;
}
const MultiSwitch::switches_t& MultiSwitch::switches() const {
    return mSwitches;
}
bool MultiSwitch::state(const uint8_t sw) const {
    return sw < mSwitches.size() * 8 && (mSwitches[sw / 8] & (1 << (sw % 8)));
}
bool MultiSwitch::ledState(const uint8_t led) const {
    return led < mLedColors.size() && (mLeds[led / 8] & (1 << (led % 8)));
}
uint32_t MultiSwitch::ledColor(const uint8_t led) const {
    return led < mLedColors.size() ? mLedColors[led] : 0;
}
void MultiSwitch::registerCallback(void (*cb)(const MultiSwitch*)) {
    DBGLN("MSW reg cb");
    mCb = cb;
}
void MultiSwitch::decode(const uint8_t* const data, const uint8_t len, const bool validCommandCrc, uint32_t *channels) {
    if (len < 2) {
        return;
    }
    const uint8_t realm = data[0];
    const uint8_t cmd = data[1];
#if defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH) || !defined(HAS_WM_MULTISWITCH)
    if (realm == CRSF_COMMAND_SWITCH) {
        bool gotData = false;
        const auto matchesLength = [&](unsigned expected) {
            return len == expected || (len == expected + 1 && validCommandCrc);
        };
        const auto setGroup = [&](uint8_t address, uint8_t bits) {
#if defined(WMSUMDV3_SWITCH) || !defined(HAS_WM_MULTISWITCH)
            if (address >= minAddress && address < minLedAddress) {
                mSwitches[address - minAddress] = bits;
                mHasSwitchData = gotData = true;
                return;
            }
#endif
#ifdef WMRGBLED_SWITCH
            if (address >= minLedAddress) {
                mLeds[address - minLedAddress] = bits;
                mHasLedData = gotData = true;
            }
#endif
        };
        const auto unpack = [](const uint8_t *p) {
            const uint16_t value = (p[0] << 8) | p[1];
            uint8_t bits = 0;
            for (uint8_t i = 0; i < 8; ++i) {
                if ((value >> (2 * i)) & 0x03) bits |= 1 << i;
            }
            return bits;
        };
        if (cmd == CRSF_SUBCMD_SWITCH_SET && matchesLength(4)) {
            setGroup(data[2], data[3]);
        }
        else if (cmd == CRSF_SUBCMD_SWITCH_SET4 && matchesLength(5)) {
            setGroup(data[2], unpack(data + 3));
        }
        else if (cmd == CRSF_SUBCMD_SWITCH_SET4M && len >= 3 && matchesLength(3 + 3U * data[2])) {
            for (uint8_t i = 0; i < data[2]; ++i) {
                const uint8_t *group = data + 3 + 3 * i;
                setGroup(group[0], unpack(group + 1));
            }
        }
#if defined(WMSUMDV3_SWITCH) || !defined(HAS_WM_MULTISWITCH)
        else if (cmd == CRSF_SUBCMD_SWITCH_SET64 && matchesLength(6) && data[2] == minAddress) {
            setGroup(minAddress + (data[3] & 0x07), unpack(data + 4));
        }
#endif
#ifdef WMRGBLED_SWITCH
        else if (cmd == CRSF_SUBCMD_SWITCH_SETRGB && len >= 4 && data[2] >= minLedAddress &&
                 data[3] <= 8 && matchesLength(4 + 2U * data[3])) {
            const uint8_t group = data[2] - minLedAddress;
            for (uint8_t i = 0; i < data[3]; ++i) {
                const uint8_t *color = data + 4 + 2 * i;
                const uint8_t out = (color[0] >> 4) & 0x07;
                mLedColors[group * 8 + out] = (uint32_t(color[0] & 0x0f) << 20) |
                                               (uint32_t(color[1] & 0xf0) << 8) |
                                               (uint32_t(color[1] & 0x0f) << 4);
            }
            mHasLedData = gotData = true;
        }
#endif
        if (gotData && mCb) mCb(this);
    }
#else
    (void)validCommandCrc;
#endif
    if (realm == CRSF_COMMAND_CC) { // cruise controller
        if (!channels)
            channels = ChannelData;
        DBGLN("SUMDV3 Realm CC: cmd: %d", cmd);
        if ((cmd == CRSF_SUBCMD_CC_SETCHANNEL) && (len >= 2 + CRSF_EXTRA_CHANNELS)) { // 16 channels as 8-bit
            mFlags = 0;
            for(uint8_t i = 0; i < CRSF_EXTRA_CHANNELS; ++i) {
                const int8_t ch8bit = data[2 + i];
                channels[i + CRSF_NUM_CHANNELS] = (int32_t(ch8bit) * ((CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / 2)) / 127 + CRSF_CHANNEL_VALUE_MID;
            }
        }
        else if ((cmd == CRSF_SUBCMD_CC_SETCHANNEL_EXT) && (len >= 3 + CRSF_EXTRA_CHANNELS)) { // flags, 16 channels as 8-bit
            mFlags = data[2];
            for(uint8_t i = 0; i < CRSF_EXTRA_CHANNELS; ++i) {
                const int8_t ch8bit = data[3 + i];
                channels[i + CRSF_NUM_CHANNELS] = (int32_t(ch8bit) * ((CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / 2)) / 127 + CRSF_CHANNEL_VALUE_MID;
            }
        }
    }
}
#endif
